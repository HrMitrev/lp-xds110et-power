//! XDS110 Bulk Command Protocol (`0x2A` framing) and opcode dispatcher.
//!
//! Wire format on Interface 2 (`Bulk OUT 0x02` / `Bulk IN 0x83`):
//!   - Request:  `'*'` (`0x2A`) | `u16le payload_len` | `u8 opcode` | `args[payload_len - 1]`
//!   - Response: `'*'` (`0x2A`) | `u16le payload_len` | `i32le error` | `data[payload_len - 4]`
//!
//! Also serves Interface 6 (`Bulk OUT 0x06` / `IN 0x87`) idle byte-reversal loopback.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, Ordering};

use crate::bmp::mode as bmp_mode;
use crate::board;
use crate::dfu_jump;
use crate::energytrace::et_hdr;
use crate::gpio::aux_gpio;
use crate::usb::device as usb_dev;

pub const FRAME_MAGIC: u8 = 0x2A;
pub const REQ_HEADER_SIZE: usize = 3;
pub const RESP_HEADER_SIZE: usize = 7;
pub const MAX_FRAME_SIZE: usize = 0x1100;
pub const MAX_RESP_DATA_LEN: usize = MAX_FRAME_SIZE - RESP_HEADER_SIZE;

// XDS110 command opcodes
pub const CMD_ECHO: u8 = 0x00;
pub const CMD_CONNECT: u8 = 0x01;
pub const CMD_DISCONNECT: u8 = 0x02;
pub const CMD_VERSION: u8 = 0x03;
pub const CMD_SET_TRST: u8 = 0x05;
pub const CMD_GET_TRST: u8 = 0x06;
pub const CMD_GET_POWER: u8 = 0x08;
pub const CMD_JTAG_GOTO_STATE: u8 = 0x09;
pub const CMD_SET_SRST: u8 = 0x0E;
pub const CMD_SWO_ROUTE_ENABLE: u8 = 0x19;
pub const CMD_SWO_ROUTE_DISABLE: u8 = 0x1A;
pub const CMD_ET_SETUP: u8 = 0x1D;
pub const CMD_ET_CAL: u8 = 0x1E;
pub const CMD_ET_START: u8 = 0x1F;
pub const CMD_ET_STOP: u8 = 0x20;
pub const CMD_ET_CLEANUP: u8 = 0x21;
pub const CMD_ENTER_DFU: u8 = 0x26;
pub const CMD_CONNECT_ET: u8 = 0x28;
pub const CMD_GPIO_GET: u8 = 0x29;
pub const CMD_GPIO_SET: u8 = 0x2A;
pub const CMD_CJTAG_CONNECT: u8 = 0x2B;
pub const CMD_CJTAG_DISCONNECT: u8 = 0x2C;
pub const CMD_ET_RANGE: u8 = 0x30;
pub const CMD_ET_DIG: u8 = 0x31;
pub const CMD_SET_SUPPLY: u8 = 0x32;
pub const CMD_JTAG_SET_MODE_EX: u8 = 0x39;
pub const CMD_ET_DIG_ARGS: u8 = 0x44;
pub const CMD_JTAG_SET_FREQ_EX: u8 = 0x45;
pub const CMD_ET_HWINFO: u8 = 0x46;
pub const CMD_SET_OPTION: u8 = 0x49;
pub const CMD_PING: u8 = 0x4A;
pub const CMD_PROBE_MODE: u8 = 0x63;

// Standard signed error codes
pub const ERR_OK: i32 = 0;
pub const ERR_GENERIC: i32 = -1;
pub const ERR_INVALID_PARAM: i32 = -122;
pub const ERR_UNSUPPORTED: i32 = -122;
pub const ERR_ET_UNSUPPORTED: i32 = -640;
pub const ERR_ET_NOT_INIT: i32 = -644;

struct XdsCmdState {
    fw_version: [u8; 4],
    req_buf: [u8; MAX_FRAME_SIZE],
    resp_buf: [u8; MAX_FRAME_SIZE],
    loopback_buf: [u8; 512],
}

impl XdsCmdState {
    const fn new() -> Self {
        Self {
            fw_version: [0; 4],
            req_buf: [0; MAX_FRAME_SIZE],
            resp_buf: [0; MAX_FRAME_SIZE],
            loopback_buf: [0; 512],
        }
    }
}

struct XdsCmdCell(UnsafeCell<XdsCmdState>);

// SAFETY: Accessed exclusively from the main super-loop (single-threaded).
unsafe impl Sync for XdsCmdCell {}

static STATE: XdsCmdCell = XdsCmdCell(UnsafeCell::new(XdsCmdState::new()));
static SESSION_CONNECTED: AtomicBool = AtomicBool::new(false);

#[inline]
fn read_u32le(src: &[u8]) -> u32 {
    u32::from_le_bytes([src[0], src[1], src[2], src[3]])
}

#[inline]
fn read_u16le(src: &[u8]) -> u16 {
    u16::from_le_bytes([src[0], src[1]])
}

#[inline]
fn write_u16le(dst: &mut [u8], val: u16) {
    dst[..2].copy_from_slice(&val.to_le_bytes());
}

#[inline]
fn write_u32le(dst: &mut [u8], val: u32) {
    dst[..4].copy_from_slice(&val.to_le_bytes());
}

#[inline]
fn write_i32le(dst: &mut [u8], val: i32) {
    dst[..4].copy_from_slice(&val.to_le_bytes());
}

fn send_response(st: &mut XdsCmdState, err_code: i32, data_len: usize) {
    let payload_len = (4 + data_len) as u16;
    st.resp_buf[0] = FRAME_MAGIC;
    write_u16le(&mut st.resp_buf[1..3], payload_len);
    write_i32le(&mut st.resp_buf[3..7], err_code);
    let _ = usb_dev::cmd_tx_write(&st.resp_buf[..REQ_HEADER_SIZE + (payload_len as usize)]);
}

fn dispatch_frame(st: &mut XdsCmdState, payload_len: usize) {
    let opcode = st.req_buf[3];
    let args_len = payload_len - 1;
    let mut err = ERR_OK;
    let mut resp_len = 0usize;

    match opcode {
        CMD_ECHO => {
            if args_len < 4 {
                err = ERR_INVALID_PARAM;
            } else {
                let echo_len = read_u32le(&st.req_buf[4..8]) as usize;
                if echo_len > args_len - 4 || echo_len > MAX_RESP_DATA_LEN {
                    err = ERR_INVALID_PARAM;
                } else {
                    st.resp_buf[RESP_HEADER_SIZE..RESP_HEADER_SIZE + echo_len]
                        .copy_from_slice(&st.req_buf[8..8 + echo_len]);
                    resp_len = echo_len;
                }
            }
        }

        CMD_CONNECT | CMD_CONNECT_ET => {
            SESSION_CONNECTED.store(true, Ordering::Relaxed);
        }

        CMD_DISCONNECT => {
            if et_hdr::is_running() {
                let _ = et_hdr::cleanup();
            }
            SESSION_CONNECTED.store(false, Ordering::Relaxed);
        }

        CMD_VERSION => {
            st.resp_buf[RESP_HEADER_SIZE..RESP_HEADER_SIZE + 4].copy_from_slice(&st.fw_version);
            write_u16le(
                &mut st.resp_buf[RESP_HEADER_SIZE + 4..RESP_HEADER_SIZE + 6],
                board::get_hw_version(),
            );
            resp_len = 6;
        }

        CMD_SET_TRST => {
            if args_len < 1 || st.req_buf[4] > 1 {
                err = ERR_INVALID_PARAM;
            }
        }

        CMD_GET_TRST => {
            st.resp_buf[RESP_HEADER_SIZE] = 1;
            resp_len = 1;
        }

        CMD_GET_POWER => {
            write_u32le(
                &mut st.resp_buf[RESP_HEADER_SIZE..RESP_HEADER_SIZE + 4],
                u32::from(board::TARGET_VCC_MV),
            );
            resp_len = 4;
        }

        CMD_JTAG_GOTO_STATE => {
            if args_len < 8 {
                err = ERR_INVALID_PARAM;
            }
        }

        CMD_SET_SRST => {
            if args_len < 1 || st.req_buf[4] > 1 {
                err = ERR_INVALID_PARAM;
            } else {
                board::srst_set(st.req_buf[4] == 0);
            }
        }

        CMD_SWO_ROUTE_ENABLE | CMD_SWO_ROUTE_DISABLE | CMD_CJTAG_DISCONNECT | CMD_PING => {}

        CMD_ET_HWINFO => {
            let (e, hw_type, caps) = et_hdr::get_hw_info();
            err = e;
            write_u32le(
                &mut st.resp_buf[RESP_HEADER_SIZE..RESP_HEADER_SIZE + 4],
                hw_type,
            );
            st.resp_buf[RESP_HEADER_SIZE + 4] = caps;
            resp_len = 5;
        }

        CMD_ET_RANGE => {
            if args_len < 1 {
                err = ERR_INVALID_PARAM;
            } else {
                err = et_hdr::set_range(st.req_buf[4]);
            }
        }

        CMD_ET_DIG => {
            if args_len < 1 {
                err = ERR_INVALID_PARAM;
            } else {
                err = et_hdr::set_dig(st.req_buf[4]);
            }
        }

        CMD_ET_SETUP => {
            if args_len < 7 {
                err = ERR_INVALID_PARAM;
            } else {
                err = et_hdr::setup(
                    st.req_buf[4],
                    st.req_buf[5],
                    read_u32le(&st.req_buf[6..10]),
                    st.req_buf[10],
                );
            }
        }

        CMD_ET_CAL => {
            if args_len < 2 {
                err = ERR_INVALID_PARAM;
            } else {
                let (e, cal_sum, cal_cnt) = et_hdr::get_calibration(read_u16le(&st.req_buf[4..6]));
                err = e;
                write_i32le(
                    &mut st.resp_buf[RESP_HEADER_SIZE..RESP_HEADER_SIZE + 4],
                    cal_sum,
                );
                write_u32le(
                    &mut st.resp_buf[RESP_HEADER_SIZE + 4..RESP_HEADER_SIZE + 8],
                    cal_cnt,
                );
                resp_len = 8;
            }
        }

        CMD_ET_START => {
            err = et_hdr::start();
        }

        CMD_ET_STOP => {
            err = et_hdr::stop();
        }

        CMD_ET_CLEANUP => {
            err = et_hdr::cleanup();
        }

        CMD_ET_DIG_ARGS | CMD_JTAG_SET_MODE_EX => {
            if args_len < 1 {
                err = ERR_INVALID_PARAM;
            }
        }

        CMD_ENTER_DFU => {
            let _ = et_hdr::cleanup();
            dfu_jump::enter();
        }

        CMD_GPIO_GET => {
            if args_len < 4 {
                err = ERR_INVALID_PARAM;
            } else {
                let (e, gpio_val) = aux_gpio::get(read_u32le(&st.req_buf[4..8]));
                err = e;
                write_u16le(
                    &mut st.resp_buf[RESP_HEADER_SIZE..RESP_HEADER_SIZE + 2],
                    gpio_val,
                );
                resp_len = 2;
            }
        }

        CMD_GPIO_SET => {
            if args_len < 6 {
                err = ERR_INVALID_PARAM;
            } else {
                err = aux_gpio::set(
                    read_u32le(&st.req_buf[4..8]),
                    read_u16le(&st.req_buf[8..10]),
                );
            }
        }

        CMD_CJTAG_CONNECT | CMD_JTAG_SET_FREQ_EX => {
            if args_len < 4 {
                err = ERR_INVALID_PARAM;
            }
        }

        CMD_SET_SUPPLY => {
            if args_len < 5 {
                err = ERR_INVALID_PARAM;
            }
        }

        CMD_SET_OPTION => {
            if args_len < 8 || st.req_buf[4] > 5 {
                err = ERR_INVALID_PARAM;
            }
        }

        CMD_PROBE_MODE => {
            if args_len >= 1 && st.req_buf[4] != bmp_mode::PROBE_MODE_QUERY {
                err = bmp_mode::set(st.req_buf[4]);
            }
            if err == ERR_OK {
                st.resp_buf[RESP_HEADER_SIZE] = bmp_mode::get();
                st.resp_buf[RESP_HEADER_SIZE + 1] = bmp_mode::get_caps();
                resp_len = 2;
            }
        }

        _ => {
            err = ERR_UNSUPPORTED;
        }
    }

    send_response(st, err, resp_len);
}

fn poll_cmd_channel(st: &mut XdsCmdState) -> bool {
    let avail = usb_dev::cmd_rx_available();
    if avail == 0 {
        return false;
    }

    let mut hdr = [0u8; REQ_HEADER_SIZE];
    usb_dev::cmd_rx_peek(&mut hdr[..1]);
    if hdr[0] != FRAME_MAGIC {
        let mut discard = [0u8; 1];
        usb_dev::cmd_rx_read(&mut discard);
        return true;
    }

    if avail < REQ_HEADER_SIZE {
        return false;
    }

    usb_dev::cmd_rx_peek(&mut hdr);
    let payload_len = read_u16le(&hdr[1..3]) as usize;
    let frame_len = REQ_HEADER_SIZE + payload_len;

    if payload_len < 1 || frame_len > MAX_FRAME_SIZE {
        let mut discard = [0u8; 1];
        usb_dev::cmd_rx_read(&mut discard);
        return true;
    }

    if avail < frame_len {
        return false;
    }

    usb_dev::cmd_rx_read(&mut st.req_buf[..frame_len]);

    board::led_red_set(true);
    dispatch_frame(st, payload_len);
    board::led_red_set(false);
    true
}

fn poll_data_loopback(st: &mut XdsCmdState) -> bool {
    if et_hdr::is_running() {
        return false;
    }

    let avail = usb_dev::data_rx_available();
    if avail == 0 {
        return false;
    }

    let chunk = avail.min(st.loopback_buf.len());
    if chunk > usb_dev::data_tx_space() {
        return false;
    }

    let got = usb_dev::data_rx_read(&mut st.loopback_buf[..chunk]);
    if got == 0 {
        return false;
    }

    st.loopback_buf[..got].reverse();
    let _ = usb_dev::data_tx_write(&st.loopback_buf[..got]);
    true
}

/// Initializes the XDS110 command processor.
pub fn init(fw_version: &[u8; 4]) {
    unsafe {
        let st = &mut *STATE.0.get();
        st.fw_version = *fw_version;
    }
    SESSION_CONNECTED.store(false, Ordering::Relaxed);
}

/// Non-blocking super-loop poll for `0x2A` commands and idle Bulk 1 loopback.
pub fn poll() -> bool {
    let st = unsafe { &mut *STATE.0.get() };
    let mut did_work = false;
    if poll_cmd_channel(st) {
        did_work = true;
    }
    if poll_data_loopback(st) {
        did_work = true;
    }
    did_work
}

#[inline]
pub fn is_connected() -> bool {
    SESSION_CONNECTED.load(Ordering::Relaxed)
}
