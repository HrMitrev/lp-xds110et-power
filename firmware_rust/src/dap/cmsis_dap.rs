//! ARM CMSIS-DAP v2.0.0 WinUSB Bulk command processor for LP-XDS110ET.
//!
//! Runs over USB Interface 5 (`Bulk OUT 0x05` / `IN 0x86`, up to 512 B HS / 64 B FS)
//! with SWD and Atomic Commands (`0x7E` / `0x7F`).

use core::cell::UnsafeCell;

use crate::bmp::mode as bmp_mode;
use crate::board;
use crate::dap::swd;
use crate::usb::device as usb_dev;

// CMSIS-DAP command IDs
const CMD_INFO: u8 = 0x00;
const CMD_HOST_STATUS: u8 = 0x01;
const CMD_CONNECT: u8 = 0x02;
const CMD_DISCONNECT: u8 = 0x03;
const CMD_TRANSFER_CONFIGURE: u8 = 0x04;
const CMD_TRANSFER: u8 = 0x05;
const CMD_TRANSFER_BLOCK: u8 = 0x06;
const CMD_TRANSFER_ABORT: u8 = 0x07;
const CMD_WRITE_ABORT: u8 = 0x08;
const CMD_DELAY: u8 = 0x09;
const CMD_RESET_TARGET: u8 = 0x0A;
const CMD_SWJ_PINS: u8 = 0x10;
const CMD_SWJ_CLOCK: u8 = 0x11;
const CMD_SWJ_SEQUENCE: u8 = 0x12;
const CMD_SWD_CONFIGURE: u8 = 0x13;
const CMD_QUEUE_COMMANDS: u8 = 0x7E;
const CMD_EXECUTE_COMMANDS: u8 = 0x7F;
const CMD_INVALID: u8 = 0xFF;

// CMSIS-DAP status & port constants
const STATUS_OK: u8 = 0x00;
const STATUS_ERROR: u8 = 0xFF;

const PORT_AUTODETECT: u8 = 0;
const PORT_DISABLED: u8 = 0;
const PORT_SWD: u8 = 1;

// DAP_Info IDs
const INFO_VENDOR: u8 = 0x01;
const INFO_PRODUCT: u8 = 0x02;
const INFO_SER_NUM: u8 = 0x03;
const INFO_FW_VER: u8 = 0x04;
const INFO_DEVICE_VENDOR: u8 = 0x05;
const INFO_DEVICE_NAME: u8 = 0x06;
const INFO_BOARD_VENDOR: u8 = 0x07;
const INFO_BOARD_NAME: u8 = 0x08;
const INFO_PRODUCT_FW_VER: u8 = 0x09;
const INFO_CAPABILITIES: u8 = 0xF0;
const INFO_TEST_DOMAIN_TIMER: u8 = 0xF1;
const INFO_PACKET_COUNT: u8 = 0xFE;
const INFO_PACKET_SIZE: u8 = 0xFF;

const CAP_SWD: u8 = 1 << 0;
const CAP_ATOMIC_COMMANDS: u8 = 1 << 4;

// DAP_Transfer flags
const XFER_AP_NDP: u8 = 1 << 0;
const XFER_RNW: u8 = 1 << 1;
const XFER_A2: u8 = 1 << 2;
const XFER_A3: u8 = 1 << 3;
const XFER_MATCH_VAL: u8 = 1 << 4;
const XFER_MATCH_MASK: u8 = 1 << 5;
const XFER_MISMATCH: u8 = 1 << 4;

const DP_ABORT_WRITE: u8 = 0x00;
const DP_RDBUFF_READ: u8 = XFER_RNW | XFER_A2 | XFER_A3;

const HOST_STATUS_CONNECT: u8 = 0;
const HOST_STATUS_RUNNING: u8 = 1;

const SWJ_PIN_WAIT_MAX_US: u32 = 3_000_000;
const PROTOCOL_VERSION: &[u8] = b"2.0.0";

struct CmsisDapState {
    serial: [u8; board::SERIAL_LEN],
    product_fw_ver: [u8; 11], // "XX.XX.XX.XX"
    req_buf: [u8; usb_dev::DAP_MAX_PKT_SIZE],
    resp_buf: [u8; usb_dev::DAP_MAX_PKT_SIZE],
    port: u8,
    host_connected: bool,
    idle_cycles: u8,
    wait_retry: u16,
    match_retry: u16,
    match_mask: u32,
    swd_turnaround: u8,
    swd_data_phase: bool,
}

impl CmsisDapState {
    const fn new() -> Self {
        Self {
            serial: *b"NOserial",
            product_fw_ver: *b"00.00.00.00",
            req_buf: [0; usb_dev::DAP_MAX_PKT_SIZE],
            resp_buf: [0; usb_dev::DAP_MAX_PKT_SIZE],
            port: PORT_DISABLED,
            host_connected: false,
            idle_cycles: 0,
            wait_retry: 100,
            match_retry: 0,
            match_mask: 0xFFFF_FFFF,
            swd_turnaround: 1,
            swd_data_phase: false,
        }
    }
}

struct DapCell(UnsafeCell<CmsisDapState>);

// SAFETY: Accessed exclusively from the single-threaded main super-loop.
unsafe impl Sync for DapCell {}

static DAP: DapCell = DapCell(UnsafeCell::new(CmsisDapState::new()));

#[inline]
const fn hex_nibble_lower(n: u8) -> u8 {
    match n & 0x0F {
        0..=9 => b'0' + (n & 0x0F),
        v => b'a' + (v - 10),
    }
}

#[inline]
fn read_u16le(src: &[u8]) -> u16 {
    u16::from_le_bytes([src[0], src[1]])
}

#[inline]
fn read_u32le(src: &[u8]) -> u32 {
    u32::from_le_bytes([src[0], src[1], src[2], src[3]])
}

#[inline]
fn write_u16le(dst: &mut [u8], val: u16) {
    dst[..2].copy_from_slice(&val.to_le_bytes());
}

#[inline]
fn write_u32le(dst: &mut [u8], val: u32) {
    dst[..4].copy_from_slice(&val.to_le_bytes());
}

fn swd_xfer_retry(st: &CmsisDapState, req: u8, mut data: Option<&mut u32>) -> u8 {
    let mut retry = u32::from(st.wait_retry);
    loop {
        let ack = swd::transfer(req, data.as_deref_mut());
        if ack != swd::ACK_WAIT || retry == 0 {
            return ack;
        }
        retry -= 1;
    }
}

fn flush_trailing_write(st: &CmsisDapState) {
    if st.idle_cycles < 8 {
        swd::idle_cycles(u32::from(8 - st.idle_cycles));
    }
}

fn write_info_string(resp: &mut [u8], s: &[u8]) -> usize {
    if resp.len() < 2 {
        return 0;
    }
    let len = (s.len() + 1).min(resp.len() - 2);
    resp[1] = len as u8;
    if len > 0 {
        let copy_len = len - 1;
        resp[2..2 + copy_len].copy_from_slice(&s[..copy_len]);
        resp[2 + copy_len] = 0;
    }
    2 + len
}

fn handle_info(st: &CmsisDapState, req: &[u8], resp: &mut [u8]) -> usize {
    resp[0] = CMD_INFO;
    resp[1] = 0;

    match req[1] {
        INFO_VENDOR => write_info_string(resp, b"Texas Instruments"),
        INFO_PRODUCT => write_info_string(resp, b"XDS110 OpenFW CMSIS-DAP"),
        INFO_SER_NUM => write_info_string(resp, &st.serial),
        INFO_FW_VER => write_info_string(resp, PROTOCOL_VERSION),
        INFO_BOARD_VENDOR => write_info_string(resp, b"Texas Instruments"),
        INFO_BOARD_NAME => write_info_string(resp, b"LP-XDS110ET"),
        INFO_PRODUCT_FW_VER => write_info_string(resp, &st.product_fw_ver),
        INFO_CAPABILITIES => {
            if resp.len() >= 3 {
                resp[1] = 1;
                resp[2] = CAP_SWD | CAP_ATOMIC_COMMANDS;
                3
            } else {
                2
            }
        }
        INFO_PACKET_COUNT => {
            if resp.len() >= 3 {
                resp[1] = 1;
                resp[2] = usb_dev::DAP_QUEUE_DEPTH as u8;
                3
            } else {
                2
            }
        }
        INFO_PACKET_SIZE => {
            if resp.len() >= 4 {
                resp[1] = 2;
                write_u16le(&mut resp[2..4], usb_dev::dap_packet_size());
                4
            } else {
                2
            }
        }
        INFO_DEVICE_VENDOR | INFO_DEVICE_NAME | INFO_TEST_DOMAIN_TIMER => {
            resp[1] = 0;
            2
        }
        _ => {
            resp[1] = 0;
            2
        }
    }
}

fn handle_host_status(st: &mut CmsisDapState, req: &[u8], resp: &mut [u8]) {
    let active = (req[2] & 0x01) != 0;
    resp[0] = CMD_HOST_STATUS;
    match req[1] {
        HOST_STATUS_CONNECT => {
            st.host_connected = active;
            resp[1] = STATUS_OK;
        }
        HOST_STATUS_RUNNING => {
            board::led_red_set(active);
            resp[1] = STATUS_OK;
        }
        _ => resp[1] = STATUS_ERROR,
    }
}

fn handle_connect(st: &mut CmsisDapState, req: &[u8], resp: &mut [u8]) {
    resp[0] = CMD_CONNECT;
    if bmp_mode::is_active() {
        st.port = PORT_DISABLED;
        resp[1] = PORT_DISABLED;
        return;
    }

    if req[1] == PORT_AUTODETECT || req[1] == PORT_SWD {
        swd::connect();
        st.port = PORT_SWD;
        resp[1] = PORT_SWD;
    } else {
        st.port = PORT_DISABLED;
        resp[1] = PORT_DISABLED;
    }
}

fn handle_disconnect(st: &mut CmsisDapState, resp: &mut [u8]) {
    swd::disconnect();
    st.port = PORT_DISABLED;
    resp[0] = CMD_DISCONNECT;
    resp[1] = STATUS_OK;
}

fn handle_transfer_configure(st: &mut CmsisDapState, req: &[u8], resp: &mut [u8]) {
    st.idle_cycles = req[1];
    st.wait_retry = read_u16le(&req[2..4]);
    st.match_retry = read_u16le(&req[4..6]);

    swd::configure(st.swd_turnaround, st.swd_data_phase, st.idle_cycles);
    resp[0] = CMD_TRANSFER_CONFIGURE;
    resp[1] = STATUS_OK;
}

fn handle_transfer(st: &mut CmsisDapState, req: &[u8], resp: &mut [u8]) -> (usize, usize) {
    let xfer_count = req[2];
    let mut req_off = 3usize;
    let mut resp_off = 3usize;
    let mut resp_count = 0u8;
    let mut resp_val = 0u8;
    let mut post_read = false;
    let mut last_was_write = false;
    let mut executed = 0u8;

    resp[0] = CMD_TRANSFER;

    if st.port == PORT_SWD {
        while executed < xfer_count {
            if req_off >= req.len() {
                break;
            }
            let xfer_req = req[req_off];
            req_off += 1;

            if (xfer_req & XFER_RNW) != 0 {
                last_was_write = false;

                if post_read {
                    if (xfer_req & XFER_AP_NDP) != 0 && (xfer_req & XFER_MATCH_VAL) == 0 {
                        let mut val = 0u32;
                        resp_val = swd_xfer_retry(st, xfer_req, Some(&mut val));
                        if resp_val != swd::ACK_OK {
                            post_read = false;
                            executed += 1;
                            break;
                        }
                        if resp_off + 4 <= resp.len() {
                            write_u32le(&mut resp[resp_off..resp_off + 4], val);
                            resp_off += 4;
                        }
                        resp_count += 1;
                        executed += 1;
                        continue;
                    }

                    let mut prev_val = 0u32;
                    resp_val = swd_xfer_retry(st, DP_RDBUFF_READ, Some(&mut prev_val));
                    post_read = false;
                    if resp_val != swd::ACK_OK {
                        if (xfer_req & XFER_MATCH_VAL) != 0 {
                            req_off = (req_off + 4).min(req.len());
                        }
                        executed += 1;
                        break;
                    }
                    if resp_off + 4 <= resp.len() {
                        write_u32le(&mut resp[resp_off..resp_off + 4], prev_val);
                        resp_off += 4;
                    }
                    resp_count += 1;
                }

                if (xfer_req & XFER_MATCH_VAL) != 0 {
                    if req_off + 4 > req.len() {
                        executed += 1;
                        break;
                    }
                    let match_val = read_u32le(&req[req_off..req_off + 4]);
                    req_off += 4;

                    if (xfer_req & XFER_AP_NDP) != 0 {
                        resp_val = swd_xfer_retry(st, xfer_req, None);
                        if resp_val != swd::ACK_OK {
                            executed += 1;
                            break;
                        }
                    }

                    let mut val = 0u32;
                    let mut retry = u32::from(st.match_retry);
                    loop {
                        resp_val = swd_xfer_retry(st, xfer_req, Some(&mut val));
                        if resp_val != swd::ACK_OK
                            || (val & st.match_mask) == match_val
                            || retry == 0
                        {
                            break;
                        }
                        retry -= 1;
                    }

                    if resp_val != swd::ACK_OK {
                        executed += 1;
                        break;
                    }
                    if (val & st.match_mask) != match_val {
                        resp_val |= XFER_MISMATCH;
                        executed += 1;
                        break;
                    }
                } else if (xfer_req & XFER_AP_NDP) != 0 {
                    resp_val = swd_xfer_retry(st, xfer_req, None);
                    if resp_val != swd::ACK_OK {
                        executed += 1;
                        break;
                    }
                    post_read = true;
                    executed += 1;
                    continue;
                } else {
                    let mut val = 0u32;
                    resp_val = swd_xfer_retry(st, xfer_req, Some(&mut val));
                    if resp_val != swd::ACK_OK {
                        executed += 1;
                        break;
                    }
                    if resp_off + 4 <= resp.len() {
                        write_u32le(&mut resp[resp_off..resp_off + 4], val);
                        resp_off += 4;
                    }
                }
            } else {
                if post_read {
                    let mut prev_val = 0u32;
                    resp_val = swd_xfer_retry(st, DP_RDBUFF_READ, Some(&mut prev_val));
                    post_read = false;
                    if resp_val != swd::ACK_OK {
                        req_off = (req_off + 4).min(req.len());
                        executed += 1;
                        break;
                    }
                    if resp_off + 4 <= resp.len() {
                        write_u32le(&mut resp[resp_off..resp_off + 4], prev_val);
                        resp_off += 4;
                    }
                    resp_count += 1;
                }

                if req_off + 4 > req.len() {
                    executed += 1;
                    break;
                }
                let mut wdata = read_u32le(&req[req_off..req_off + 4]);
                req_off += 4;

                if (xfer_req & XFER_MATCH_MASK) != 0 {
                    st.match_mask = wdata;
                    resp_val = swd::ACK_OK;
                } else {
                    resp_val = swd_xfer_retry(st, xfer_req, Some(&mut wdata));
                    if resp_val != swd::ACK_OK {
                        last_was_write = false;
                        executed += 1;
                        break;
                    }
                    last_was_write = true;
                }
            }

            resp_count += 1;
            executed += 1;
        }

        if post_read && resp_val == swd::ACK_OK {
            let mut final_val = 0u32;
            resp_val = swd_xfer_retry(st, DP_RDBUFF_READ, Some(&mut final_val));
            if resp_val == swd::ACK_OK {
                if resp_off + 4 <= resp.len() {
                    write_u32le(&mut resp[resp_off..resp_off + 4], final_val);
                    resp_off += 4;
                }
                resp_count += 1;
            }
        } else if last_was_write && resp_val == swd::ACK_OK {
            flush_trailing_write(st);
        }
    }

    // Skip any unexecuted entries so DAP_ExecuteCommands stays aligned
    while executed < xfer_count && req_off < req.len() {
        let skipped = req[req_off];
        req_off += 1;
        if (skipped & XFER_RNW) == 0 || (skipped & XFER_MATCH_VAL) != 0 {
            req_off = (req_off + 4).min(req.len());
        }
        executed += 1;
    }

    resp[1] = resp_count;
    resp[2] = resp_val;
    (req_off, resp_off)
}

fn handle_transfer_block(st: &CmsisDapState, req: &[u8], resp: &mut [u8]) -> (usize, usize) {
    let xfer_count = read_u16le(&req[2..4]);
    let xfer_req = req[4];
    let mut resp_count = 0u16;
    let mut resp_val = 0u8;
    let mut req_off = 5usize;
    let mut resp_off = 4usize;

    resp[0] = CMD_TRANSFER_BLOCK;

    if st.port == PORT_SWD && xfer_count > 0 {
        if (xfer_req & XFER_RNW) != 0 {
            if (xfer_req & XFER_AP_NDP) != 0 {
                resp_val = swd_xfer_retry(st, xfer_req, None);
                if resp_val == swd::ACK_OK {
                    for i in 0..xfer_count {
                        if resp_off + 4 > resp.len() {
                            break;
                        }
                        let wire_req = if i + 1 < xfer_count {
                            xfer_req
                        } else {
                            DP_RDBUFF_READ
                        };
                        let mut val = 0u32;
                        resp_val = swd_xfer_retry(st, wire_req, Some(&mut val));
                        if resp_val != swd::ACK_OK {
                            break;
                        }
                        write_u32le(&mut resp[resp_off..resp_off + 4], val);
                        resp_off += 4;
                        resp_count += 1;
                    }
                }
            } else {
                for _ in 0..xfer_count {
                    if resp_off + 4 > resp.len() {
                        break;
                    }
                    let mut val = 0u32;
                    resp_val = swd_xfer_retry(st, xfer_req, Some(&mut val));
                    if resp_val != swd::ACK_OK {
                        break;
                    }
                    write_u32le(&mut resp[resp_off..resp_off + 4], val);
                    resp_off += 4;
                    resp_count += 1;
                }
            }
        } else {
            for _ in 0..xfer_count {
                if req_off + 4 > req.len() {
                    break;
                }
                let mut wdata = read_u32le(&req[req_off..req_off + 4]);
                req_off += 4;
                resp_val = swd_xfer_retry(st, xfer_req, Some(&mut wdata));
                if resp_val != swd::ACK_OK {
                    break;
                }
                resp_count += 1;
            }
            if resp_count > 0 && resp_val == swd::ACK_OK {
                flush_trailing_write(st);
            }
        }
    }

    if (xfer_req & XFER_RNW) == 0 {
        let full_req = 5 + (xfer_count as usize) * 4;
        req_off = full_req.min(req.len());
    }

    write_u16le(&mut resp[1..3], resp_count);
    resp[3] = resp_val;
    (req_off, resp_off)
}

fn handle_write_abort(st: &CmsisDapState, req: &[u8], resp: &mut [u8]) {
    resp[0] = CMD_WRITE_ABORT;
    if st.port != PORT_SWD {
        resp[1] = STATUS_ERROR;
        return;
    }
    let mut abort_val = read_u32le(&req[2..6]);
    let _ = swd::transfer(DP_ABORT_WRITE, Some(&mut abort_val));
    flush_trailing_write(st);
    resp[1] = STATUS_OK;
}

fn handle_swj_pins(req: &[u8], resp: &mut [u8]) {
    let pin_out = req[1];
    let pin_sel = req[2];
    let mut pin_wait_us = read_u32le(&req[3..7]);

    swd::pins_write(pin_out, pin_sel);

    let check_mask = pin_sel & swd::PIN_READ_MASK;
    if pin_wait_us > 0 && check_mask != 0 {
        pin_wait_us = pin_wait_us.min(SWJ_PIN_WAIT_MAX_US);
        let start_ms = board::get_uptime_ms();
        let wait_ms = pin_wait_us.div_ceil(1000);
        while ((swd::pins_read() ^ pin_out) & check_mask) != 0 {
            if board::get_uptime_ms().wrapping_sub(start_ms) >= wait_ms {
                break;
            }
            board::delay_us(10);
        }
    }

    resp[0] = CMD_SWJ_PINS;
    resp[1] = swd::pins_read();
}

fn handle_swj_clock(req: &[u8], resp: &mut [u8]) {
    let clock_hz = read_u32le(&req[1..5]);
    resp[0] = CMD_SWJ_CLOCK;
    if clock_hz == 0 {
        resp[1] = STATUS_ERROR;
        return;
    }
    swd::set_clock_hz(clock_hz);
    resp[1] = STATUS_OK;
}

fn handle_swj_sequence(req: &[u8], resp: &mut [u8]) -> usize {
    let bit_count = if req[1] == 0 { 256 } else { u32::from(req[1]) };
    let byte_count = bit_count.div_ceil(8) as usize;
    resp[0] = CMD_SWJ_SEQUENCE;

    if 2 + byte_count > req.len() {
        resp[1] = STATUS_ERROR;
        return req.len();
    }

    swd::sequence(bit_count, &req[2..2 + byte_count]);
    resp[1] = STATUS_OK;
    2 + byte_count
}

fn handle_swd_configure(st: &mut CmsisDapState, req: &[u8], resp: &mut [u8]) {
    let cfg = req[1];
    st.swd_turnaround = (cfg & 0x03) + 1;
    st.swd_data_phase = (cfg & 0x04) != 0;
    swd::configure(st.swd_turnaround, st.swd_data_phase, st.idle_cycles);
    resp[0] = CMD_SWD_CONFIGURE;
    resp[1] = STATUS_OK;
}

fn process_single(st: &mut CmsisDapState, req: &[u8], resp: &mut [u8]) -> (bool, usize, usize) {
    if req.is_empty() || resp.is_empty() {
        return (false, req.len(), 0);
    }

    match req[0] {
        CMD_INFO if req.len() >= 2 && resp.len() >= 2 => {
            let n = handle_info(st, req, resp);
            (true, 2, n)
        }
        CMD_HOST_STATUS if req.len() >= 3 && resp.len() >= 2 => {
            handle_host_status(st, req, resp);
            (true, 3, 2)
        }
        CMD_CONNECT if req.len() >= 2 && resp.len() >= 2 => {
            handle_connect(st, req, resp);
            (true, 2, 2)
        }
        CMD_DISCONNECT if resp.len() >= 2 => {
            handle_disconnect(st, resp);
            (true, 1, 2)
        }
        CMD_TRANSFER_CONFIGURE if req.len() >= 6 && resp.len() >= 2 => {
            handle_transfer_configure(st, req, resp);
            (true, 6, 2)
        }
        CMD_TRANSFER if req.len() >= 3 && resp.len() >= 3 => {
            let (rq, rs) = handle_transfer(st, req, resp);
            (true, rq, rs)
        }
        CMD_TRANSFER_BLOCK if req.len() >= 5 && resp.len() >= 4 => {
            let (rq, rs) = handle_transfer_block(st, req, resp);
            (true, rq, rs)
        }
        CMD_TRANSFER_ABORT => (true, 1, 0),
        CMD_WRITE_ABORT if req.len() >= 6 && resp.len() >= 2 => {
            handle_write_abort(st, req, resp);
            (true, 6, 2)
        }
        CMD_DELAY if req.len() >= 3 && resp.len() >= 2 => {
            board::delay_us(u32::from(read_u16le(&req[1..3])));
            resp[0] = CMD_DELAY;
            resp[1] = STATUS_OK;
            (true, 3, 2)
        }
        CMD_RESET_TARGET if resp.len() >= 3 => {
            resp[0] = CMD_RESET_TARGET;
            resp[1] = STATUS_OK;
            resp[2] = 0;
            (true, 1, 3)
        }
        CMD_SWJ_PINS if req.len() >= 7 && resp.len() >= 2 => {
            handle_swj_pins(req, resp);
            (true, 7, 2)
        }
        CMD_SWJ_CLOCK if req.len() >= 5 && resp.len() >= 2 => {
            handle_swj_clock(req, resp);
            (true, 5, 2)
        }
        CMD_SWJ_SEQUENCE if req.len() >= 2 && resp.len() >= 2 => {
            let rq = handle_swj_sequence(req, resp);
            (true, rq, 2)
        }
        CMD_SWD_CONFIGURE if req.len() >= 2 && resp.len() >= 2 => {
            handle_swd_configure(st, req, resp);
            (true, 2, 2)
        }
        _ => {
            resp[0] = CMD_INVALID;
            (false, 1, 1)
        }
    }
}

fn process_packet(st: &mut CmsisDapState, req_len: usize, resp_max: usize) -> usize {
    if req_len == 0 || resp_max == 0 {
        return 0;
    }

    let mut req_copy = [0u8; usb_dev::DAP_MAX_PKT_SIZE];
    req_copy[..req_len].copy_from_slice(&st.req_buf[..req_len]);
    let req = &req_copy[..req_len];

    let mut resp_buf = [0u8; usb_dev::DAP_MAX_PKT_SIZE];
    let resp = &mut resp_buf[..resp_max];

    let out_len = if req[0] == CMD_EXECUTE_COMMANDS || req[0] == CMD_QUEUE_COMMANDS {
        if req_len < 2 || resp_max < 2 {
            resp[0] = CMD_INVALID;
            1
        } else {
            let num_cmds = req[1];
            let mut req_off = 2usize;
            let mut resp_off = 2usize;
            let mut executed = 0u8;
            resp[0] = req[0];

            while executed < num_cmds && req_off < req_len && resp_off < resp_max {
                let (ok, sub_req, sub_resp) =
                    process_single(st, &req[req_off..], &mut resp[resp_off..]);
                req_off += sub_req;
                resp_off += sub_resp;
                executed += 1;
                if !ok {
                    break;
                }
            }
            resp[1] = executed;
            resp_off
        }
    } else {
        let (_, _, resp_used) = process_single(st, req, resp);
        resp_used
    };

    st.resp_buf[..out_len].copy_from_slice(&resp_buf[..out_len]);
    out_len
}

// ---- Public API -----------------------------------------------------------

/// Initializes CMSIS-DAP v2 state and places JTAG/SWD lines into safe high-Z idle.
pub fn init(fw_version: &[u8; 4]) {
    let mut ver_str = *b"00.00.00.00";
    let ver = [fw_version[3], fw_version[2], fw_version[1], fw_version[0]];
    for (idx, &b) in ver.iter().enumerate() {
        let pos = idx * 3;
        ver_str[pos] = hex_nibble_lower(b >> 4);
        ver_str[pos + 1] = hex_nibble_lower(b);
    }

    unsafe {
        let st = &mut *DAP.0.get();
        st.serial = board::read_serial();
        st.product_fw_ver = ver_str;
        st.port = PORT_DISABLED;
        st.host_connected = false;
        st.idle_cycles = 0;
        st.wait_retry = 100;
        st.match_retry = 0;
        st.match_mask = 0xFFFF_FFFF;
        st.swd_turnaround = 1;
        st.swd_data_phase = false;
    }

    swd::init();
}

/// Force-disconnects any active CMSIS-DAP SWD session (e.g. on mode switch to BMP).
pub fn force_disconnect() {
    unsafe {
        let st = &mut *DAP.0.get();
        if st.port != PORT_DISABLED {
            swd::disconnect();
            st.port = PORT_DISABLED;
        }
    }
}

/// Non-blocking super-loop poll for CMSIS-DAP v2 Bulk OUT/IN packets.
pub fn poll() -> bool {
    if !usb_dev::dap_rx_available() || !usb_dev::dap_tx_space() {
        return false;
    }

    let max_pkt = usb_dev::dap_packet_size() as usize;
    let st = unsafe { &mut *DAP.0.get() };
    let req_len = usb_dev::dap_rx_pop(&mut st.req_buf[..max_pkt]);
    if req_len == 0 {
        return false;
    }

    let resp_len = process_packet(st, req_len, max_pkt);
    if resp_len > 0 {
        let _ = usb_dev::dap_tx_push(&st.resp_buf[..resp_len]);
    }
    true
}
