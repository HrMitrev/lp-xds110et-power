//! Native XDS110 Interface 2 SWD, CMAPI, SACI & OpenOCD DAP handlers.
//!
//! Serves OpenOCD's `interface/xds110.cfg` (`0x3A`) and TI UniFlash `DSLite`
//! (`0x0F..0x18`, `0x3D..0x3E`, `0x50..0x51`, `0x5A`) over USB Interface 2.

use core::cell::UnsafeCell;

use crate::bmp::mode as bmp_mode;
use crate::dap::swd;
use crate::protocol::xds_cmd::{ERR_INVALID_PARAM, ERR_OK};

// XDS110 SWD API error codes
pub const ERR_SWD_WAIT: i32 = -613;
pub const ERR_SWD_FAULT: i32 = -614;
pub const ERR_SWD_PROTOCOL: i32 = -615;
pub const ERR_SWD_PARITY: i32 = -616;
pub const ERR_SACI_TIMEOUT: i32 = -1141;

// XDS110 Fast-TCK special delay values (firmware >= 3.0.0.00)
const FAST_TCK_DELAY_14000_KHZ: u32 = 0;
const FAST_TCK_DELAY_12000_KHZ: u32 = 0xFFFF_FFFE;
const FAST_TCK_DELAY_10000_KHZ: u32 = 0xFFFF_FFFD;
const FAST_TCK_DELAY_8500_KHZ: u32 = 1;
const FAST_TCK_DELAY_5500_KHZ: u32 = 2;
const FAST_TCK_SLOPE_HZ: u32 = 17_100_000;
const MIN_SWD_CLOCK_HZ: u32 = 10_000;

// CMAPI register types & DP/AP addresses
const DAP_AP: u8 = 0;
const DAP_DP: u8 = 1;
const DP_ABORT_REQ: u8 = 0x00;
const DP_IDCODE_REQ: u8 = swd::REQ_RNW;
const DP_SELECT_REQ: u8 = swd::REQ_A3;
const DP_RDBUFF_REQ: u8 = swd::REQ_RNW | swd::REQ_A2 | swd::REQ_A3;
const AP_CSW_ADDR: u8 = 0x00;
const AP_TAR_ADDR: u8 = 0x04;
const AP_DRW_ADDR: u8 = 0x0C;
const AP_CSW_CACHE_MAX: usize = 8;

const SWD_CMD_RNW: u8 = 1 << 2;

const SWD_WAIT_RETRIES: u32 = 1000;
const SACI_POLL_RETRIES: u32 = 50_000;
const CYCLE_TCK_MAX: u32 = 200_000;
const SWD_TRAILING_CLKS: u32 = 8;
const DP_ABORT_CLEAR_ALL: u32 = 0x0000_001E;
const DP_ABORT_DAP_AND_CL: u32 = 0x0000_001F;
const AP_CSW_SPROT_BIT: u32 = 0x4000_0000;

// TI SEC-AP (SACI) mailbox register offsets (all in AP bank 0x00)
const SACI_REG_TXD: u8 = 0x00;
const SACI_REG_TXCTL: u8 = 0x04;
const SACI_REG_RXD: u8 = 0x08;
const SACI_REG_RXCTL: u8 = 0x0C;

struct XdsSwdState {
    swd_active: bool,
    cmapi_connected: bool,
    select_valid: bool,
    select_cache: u32,
    csw_cache: [u32; AP_CSW_CACHE_MAX],
    csw_valid: [bool; AP_CSW_CACHE_MAX],
}

impl XdsSwdState {
    const fn new() -> Self {
        Self {
            swd_active: false,
            cmapi_connected: false,
            select_valid: false,
            select_cache: 0,
            csw_cache: [0; AP_CSW_CACHE_MAX],
            csw_valid: [false; AP_CSW_CACHE_MAX],
        }
    }

    fn clear_caches(&mut self) {
        self.select_valid = false;
        self.select_cache = 0;
        self.csw_valid = [false; AP_CSW_CACHE_MAX];
        self.csw_cache = [0; AP_CSW_CACHE_MAX];
    }
}

struct XdsSwdCell(UnsafeCell<XdsSwdState>);

// SAFETY: Accessed exclusively from the single-threaded main super-loop.
unsafe impl Sync for XdsSwdCell {}

static STATE: XdsSwdCell = XdsSwdCell(UnsafeCell::new(XdsSwdState::new()));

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

#[inline]
const fn ack_to_err(ack: u8) -> i32 {
    match ack {
        swd::ACK_OK => ERR_OK,
        swd::ACK_WAIT => ERR_SWD_WAIT,
        swd::ACK_FAULT => ERR_SWD_FAULT,
        swd::ACK_ERROR => ERR_SWD_PARITY,
        _ => ERR_SWD_PROTOCOL,
    }
}

fn xfer_retry(swd_req: u8, mut data: Option<&mut u32>) -> u8 {
    let mut retry = SWD_WAIT_RETRIES;
    loop {
        let ack = swd::transfer(swd_req, data.as_deref_mut());
        if ack != swd::ACK_WAIT || retry == 0 {
            return ack;
        }
        retry -= 1;
    }
}

#[cold]
fn cmapi_xfer_slow(swd_req: u8, mut data: Option<&mut u32>, mut ack: u8) -> u8 {
    if ack == swd::ACK_WAIT {
        ack = xfer_retry(swd_req, data.as_deref_mut());
    }
    if ack == swd::ACK_OK {
        return swd::ACK_OK;
    }

    let is_dp_idcode_or_abort = (swd_req & swd::REQ_AP_NDP) == 0 && (swd_req & 0x0C) == 0;
    let is_dp_ctrlstat_read = swd_req == (swd::REQ_RNW | swd::REQ_A2);

    if ack != swd::ACK_WAIT && ack != swd::ACK_FAULT && !is_dp_idcode_or_abort {
        let mut idcode = 0u32;
        let _ = swd::transfer(DP_IDCODE_REQ, Some(&mut idcode));
        ack = xfer_retry(swd_req, data);
    }

    if ack == swd::ACK_FAULT && !is_dp_idcode_or_abort && !is_dp_ctrlstat_read {
        let mut stat = 0u32;
        let mut abort_val = DP_ABORT_CLEAR_ALL;
        let _ = swd::transfer(swd::REQ_RNW | swd::REQ_A2, Some(&mut stat));
        let _ = swd::transfer(DP_ABORT_REQ, Some(&mut abort_val));
        swd::idle_cycles(SWD_TRAILING_CLKS);
    } else if ack == swd::ACK_WAIT && !is_dp_idcode_or_abort && !is_dp_ctrlstat_read {
        let mut abort_val = DP_ABORT_DAP_AND_CL;
        let _ = swd::transfer(DP_ABORT_REQ, Some(&mut abort_val));
        swd::idle_cycles(SWD_TRAILING_CLKS);
    }

    ack
}

#[inline(always)]
fn cmapi_xfer(swd_req: u8, mut data: Option<&mut u32>) -> u8 {
    let ack = swd::transfer(swd_req, data.as_deref_mut());
    if ack == swd::ACK_OK {
        return swd::ACK_OK;
    }
    cmapi_xfer_slow(swd_req, data, ack)
}

fn send_jtag_to_swd() {
    const SEQ: [u8; 17] = [
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, // 56 high bits
        0x9E, 0xE7, // 0xE79E LSB first
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, // 56 high bits (line reset)
        0x00, // 8 idle low bits
    ];
    swd::sequence((SEQ.len() * 8) as u32, &SEQ);
}

fn send_line_reset() {
    const SEQ: [u8; 8] = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00];
    swd::sequence((SEQ.len() * 8) as u32, &SEQ);
}

fn send_swd_to_jtag() {
    const SEQ: [u8; 10] = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x3C, 0xE7, 0xFF];
    swd::sequence((SEQ.len() * 8) as u32, &SEQ);
}

fn send_dormant_to_swd() {
    const SEQ: [u8; 27] = [
        0xFF, 0x92, 0xF3, 0x09, 0x62, 0x95, 0x2D, 0x85, 0x86, 0xE9, 0xAF, 0xDD, 0xE3, 0xA2, 0x0E,
        0xBC, 0x19, 0xA0, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00,
    ];
    swd::sequence((SEQ.len() * 8) as u32, &SEQ);
}

fn select_ap_bank(st: &mut XdsSwdState, ap_num: u8, addr: u8) -> i32 {
    let sel = (u32::from(ap_num) << 24) | u32::from(addr & 0xF0);
    if st.select_valid && st.select_cache == sel {
        return ERR_OK;
    }
    let mut wval = sel;
    let ack = cmapi_xfer(DP_SELECT_REQ, Some(&mut wval));
    if ack != swd::ACK_OK {
        st.select_valid = false;
        return ack_to_err(ack);
    }
    st.select_cache = sel;
    st.select_valid = true;
    ERR_OK
}

fn prepare_mem_csw(
    st: &mut XdsSwdState,
    ap_num: u8,
    access_size: u8,
    flags: u8,
    csw_override: Option<u32>,
) -> i32 {
    let ap_idx = ap_num as usize;
    let had_cached = ap_idx < AP_CSW_CACHE_MAX && st.csw_valid[ap_idx];
    let base_csw = if had_cached {
        st.csw_cache[ap_idx]
    } else if let Some(csw_ov) = csw_override {
        if ap_idx < AP_CSW_CACHE_MAX {
            st.csw_cache[ap_idx] = csw_ov;
            st.csw_valid[ap_idx] = true;
        }
        csw_ov
    } else {
        let (r_err, val) = cmapi_read_reg_inner(st, DAP_AP, ap_num, AP_CSW_ADDR);
        if r_err != ERR_OK {
            return r_err;
        }
        if ap_idx < AP_CSW_CACHE_MAX {
            st.csw_cache[ap_idx] = val;
            st.csw_valid[ap_idx] = true;
        }
        val
    };

    let addr_inc = (flags & 0x01) != 0;
    let secure_prot = (flags & 0x02) != 0;
    let size_bits = match access_size {
        4 => 2u32,
        2 => 1u32,
        _ => 0u32,
    };
    let mut csw =
        (base_csw & !0x3F) | AP_CSW_SPROT_BIT | size_bits | if addr_inc { 0x10 } else { 0 };
    if secure_prot {
        csw &= !AP_CSW_SPROT_BIT;
    }

    let sel_err = select_ap_bank(st, ap_num, AP_CSW_ADDR);
    if sel_err != ERR_OK {
        return sel_err;
    }

    if had_cached && csw == st.csw_cache[ap_idx] {
        return ERR_OK;
    }

    let mut wval = csw;
    let ack = cmapi_xfer(swd::REQ_AP_NDP | AP_CSW_ADDR, Some(&mut wval));
    if ack != swd::ACK_OK {
        if ap_idx < AP_CSW_CACHE_MAX {
            st.csw_valid[ap_idx] = false;
        }
        return ack_to_err(ack);
    }

    if ap_idx < AP_CSW_CACHE_MAX {
        st.csw_cache[ap_idx] = csw;
        st.csw_valid[ap_idx] = true;
    }
    ERR_OK
}

fn cmapi_read_reg_inner(st: &mut XdsSwdState, reg_type: u8, ap_num: u8, addr: u8) -> (i32, u32) {
    if !st.swd_active {
        return (ERR_SWD_PROTOCOL, 0);
    }
    let reg_bits = addr & 0x0C;
    if reg_type == DAP_AP {
        let sel_err = select_ap_bank(st, ap_num, addr);
        if sel_err != ERR_OK {
            return (sel_err, 0);
        }
        let ack = cmapi_xfer(swd::REQ_AP_NDP | swd::REQ_RNW | reg_bits, None);
        if ack != swd::ACK_OK {
            return (ack_to_err(ack), 0);
        }
        let mut val = 0u32;
        let ack = cmapi_xfer(DP_RDBUFF_REQ, Some(&mut val));
        if ack != swd::ACK_OK {
            return (ack_to_err(ack), 0);
        }
        (ERR_OK, val)
    } else if reg_type == DAP_DP {
        let mut val = 0u32;
        let ack = cmapi_xfer(swd::REQ_RNW | reg_bits, Some(&mut val));
        if ack != swd::ACK_OK {
            return (ack_to_err(ack), 0);
        }
        (ERR_OK, val)
    } else {
        (ERR_INVALID_PARAM, 0)
    }
}

fn saci_poll_ctl(ctl_reg: u8, expect_bit0_set: bool) -> i32 {
    let req = swd::REQ_AP_NDP | swd::REQ_RNW | (ctl_reg & 0x0C);
    for _ in 0..SACI_POLL_RETRIES {
        let ack = cmapi_xfer(req, None);
        if ack != swd::ACK_OK {
            return ack_to_err(ack);
        }
        let mut ctl = 0u32;
        let ack = cmapi_xfer(DP_RDBUFF_REQ, Some(&mut ctl));
        if ack != swd::ACK_OK {
            return ack_to_err(ack);
        }
        if ((ctl & 1) != 0) == expect_bit0_set {
            return ERR_OK;
        }
    }
    ERR_SACI_TIMEOUT
}

// ---- Public API -----------------------------------------------------------

pub fn init() {
    let st = unsafe { &mut *STATE.0.get() };
    st.swd_active = false;
    st.cmapi_connected = false;
    st.clear_caches();
}

pub fn set_tck_delay(delay_count: u32) -> i32 {
    let freq_hz = match delay_count {
        FAST_TCK_DELAY_14000_KHZ => 14_000_000,
        FAST_TCK_DELAY_12000_KHZ => 12_000_000,
        FAST_TCK_DELAY_10000_KHZ => 10_000_000,
        FAST_TCK_DELAY_8500_KHZ => 8_500_000,
        FAST_TCK_DELAY_5500_KHZ => 5_500_000,
        d => (FAST_TCK_SLOPE_HZ / d.saturating_add(1)).max(MIN_SWD_CLOCK_HZ),
    };
    swd::set_clock_hz(freq_hz);
    ERR_OK
}

pub fn cycle_tck(count: u32) -> i32 {
    let st = unsafe { &*STATE.0.get() };
    let clamped = count.min(CYCLE_TCK_MAX);
    if st.swd_active && clamped > 0 {
        swd::idle_cycles(clamped);
    }
    ERR_OK
}

pub fn connect() -> i32 {
    if bmp_mode::is_active() {
        return ERR_SWD_PROTOCOL;
    }
    swd::connect();
    swd::configure(1, false, 0);
    send_jtag_to_swd();

    let mut idcode = 0u32;
    let ack = xfer_retry(DP_IDCODE_REQ, Some(&mut idcode));
    if ack != swd::ACK_OK {
        send_dormant_to_swd();
        let _ = xfer_retry(DP_IDCODE_REQ, Some(&mut idcode));
    }

    let st = unsafe { &mut *STATE.0.get() };
    st.swd_active = true;
    st.clear_caches();
    ERR_OK
}

pub fn disconnect() -> i32 {
    let st = unsafe { &mut *STATE.0.get() };
    if st.swd_active {
        send_swd_to_jtag();
        swd::disconnect();
    }
    st.swd_active = false;
    st.cmapi_connected = false;
    st.clear_caches();
    ERR_OK
}

pub fn cmapi_connect() -> (i32, u32) {
    let st = unsafe { &mut *STATE.0.get() };
    if bmp_mode::is_active() {
        st.cmapi_connected = false;
        return (ERR_SWD_PROTOCOL, 0);
    }
    if !st.swd_active {
        let _ = connect();
    }

    let mut idcode = 0u32;
    let mut ack = xfer_retry(DP_IDCODE_REQ, Some(&mut idcode));
    if ack != swd::ACK_OK {
        send_line_reset();
        ack = xfer_retry(DP_IDCODE_REQ, Some(&mut idcode));
    }
    if ack != swd::ACK_OK {
        send_dormant_to_swd();
        ack = xfer_retry(DP_IDCODE_REQ, Some(&mut idcode));
    }

    if ack != swd::ACK_OK {
        st.cmapi_connected = false;
        return (ack_to_err(ack), 0);
    }

    let mut abort_val = DP_ABORT_CLEAR_ALL;
    let _ = xfer_retry(DP_ABORT_REQ, Some(&mut abort_val));

    let mut ctrl_req = 0x5000_0000u32;
    if xfer_retry(swd::REQ_A2, Some(&mut ctrl_req)) == swd::ACK_OK {
        swd::idle_cycles(SWD_TRAILING_CLKS);
        for _ in 0..200 {
            let mut stat = 0u32;
            if xfer_retry(swd::REQ_RNW | swd::REQ_A2, Some(&mut stat)) != swd::ACK_OK {
                break;
            }
            if (stat & 0xA000_0000) == 0xA000_0000 {
                break;
            }
        }
    }

    st.cmapi_connected = true;
    st.clear_caches();
    (ERR_OK, idcode)
}

pub fn cmapi_disconnect() -> i32 {
    unsafe { (*STATE.0.get()).cmapi_connected = false };
    ERR_OK
}

pub fn cmapi_acquire() -> i32 {
    if unsafe { !(*STATE.0.get()).cmapi_connected } {
        ERR_SWD_PROTOCOL
    } else {
        ERR_OK
    }
}

pub fn cmapi_release() -> i32 {
    ERR_OK
}

pub fn cmapi_read_reg(reg_type: u8, ap_num: u8, addr: u8) -> (i32, u32) {
    let st = unsafe { &mut *STATE.0.get() };
    cmapi_read_reg_inner(st, reg_type, ap_num, addr)
}

pub fn cmapi_write_reg(reg_type: u8, ap_num: u8, addr: u8, val: u32) -> i32 {
    let st = unsafe { &mut *STATE.0.get() };
    if !st.swd_active {
        return ERR_SWD_PROTOCOL;
    }

    let reg_bits = addr & 0x0C;
    if reg_type == DAP_AP {
        let sel_err = select_ap_bank(st, ap_num, addr);
        if sel_err != ERR_OK {
            return sel_err;
        }
        let mut wval = val;
        let ack = cmapi_xfer(swd::REQ_AP_NDP | reg_bits, Some(&mut wval));
        let ap_idx = ap_num as usize;
        if ack != swd::ACK_OK {
            if addr == AP_CSW_ADDR && ap_idx < AP_CSW_CACHE_MAX {
                st.csw_valid[ap_idx] = false;
            }
            return ack_to_err(ack);
        }
        if addr == AP_CSW_ADDR && ap_idx < AP_CSW_CACHE_MAX {
            st.csw_cache[ap_idx] = val;
            st.csw_valid[ap_idx] = true;
        }
        swd::idle_cycles(SWD_TRAILING_CLKS);
        ERR_OK
    } else if reg_type == DAP_DP {
        let mut wval = val;
        let ack = cmapi_xfer(reg_bits, Some(&mut wval));
        if ack != swd::ACK_OK {
            return ack_to_err(ack);
        }
        if reg_bits == DP_SELECT_REQ {
            st.select_cache = val;
            st.select_valid = true;
        }
        swd::idle_cycles(SWD_TRAILING_CLKS);
        ERR_OK
    } else {
        ERR_INVALID_PARAM
    }
}

pub fn cmapi_read_mem(
    access_size: u8,
    flags: u8,
    ap_num: u8,
    addr: u32,
    byte_count: usize,
    csw_override: Option<u32>,
    out_data: &mut [u8],
) -> (i32, usize) {
    let st = unsafe { &mut *STATE.0.get() };
    if !st.swd_active {
        return (ERR_SWD_PROTOCOL, 0);
    }
    let asz = access_size as usize;
    if !matches!(access_size, 1 | 2 | 4)
        || byte_count > out_data.len()
        || !byte_count.is_multiple_of(asz)
    {
        return (ERR_INVALID_PARAM, 0);
    }
    if byte_count == 0 {
        return (ERR_OK, 0);
    }

    let addr_inc = (flags & 0x01) != 0;
    let err = prepare_mem_csw(st, ap_num, access_size, flags, csw_override);
    if err != ERR_OK {
        return (err, 0);
    }

    let mut cur_addr = addr;
    let mut off = 0usize;
    while off < byte_count {
        let mut tar = cur_addr;
        let ack = cmapi_xfer(swd::REQ_AP_NDP | AP_TAR_ADDR, Some(&mut tar));
        if ack != swd::ACK_OK {
            return (ack_to_err(ack), 0);
        }

        let mut chunk_bytes = byte_count - off;
        if addr_inc {
            let to_boundary = 1024 - ((cur_addr & 1023) as usize);
            chunk_bytes = chunk_bytes.min(to_boundary);
        }
        let count = chunk_bytes / asz;

        let ack = cmapi_xfer(swd::REQ_AP_NDP | swd::REQ_RNW | AP_DRW_ADDR, None);
        if ack != swd::ACK_OK {
            return (ack_to_err(ack), 0);
        }

        for i in 0..count {
            let wire_req = if i + 1 < count {
                swd::REQ_AP_NDP | swd::REQ_RNW | AP_DRW_ADDR
            } else {
                DP_RDBUFF_REQ
            };
            let mut word = 0u32;
            let ack = cmapi_xfer(wire_req, Some(&mut word));
            if ack != swd::ACK_OK {
                return (ack_to_err(ack), 0);
            }

            match access_size {
                4 => write_u32le(&mut out_data[off..off + 4], word),
                2 => {
                    let shift = (cur_addr & 2) * 8;
                    write_u16le(
                        &mut out_data[off..off + 2],
                        ((word >> shift) & 0xFFFF) as u16,
                    );
                }
                _ => {
                    let shift = (cur_addr & 3) * 8;
                    out_data[off] = ((word >> shift) & 0xFF) as u8;
                }
            }
            off += asz;
            if addr_inc {
                cur_addr = cur_addr.wrapping_add(u32::from(access_size));
            }
        }
    }

    (ERR_OK, off)
}

pub fn cmapi_write_mem(
    access_size: u8,
    flags: u8,
    ap_num: u8,
    addr: u32,
    csw_override: Option<u32>,
    in_data: &[u8],
) -> i32 {
    let st = unsafe { &mut *STATE.0.get() };
    if !st.swd_active {
        return ERR_SWD_PROTOCOL;
    }
    let asz = access_size as usize;
    let byte_count = in_data.len();
    if !matches!(access_size, 1 | 2 | 4) || !byte_count.is_multiple_of(asz) {
        return ERR_INVALID_PARAM;
    }
    if byte_count == 0 {
        return ERR_OK;
    }

    let addr_inc = (flags & 0x01) != 0;
    let err = prepare_mem_csw(st, ap_num, access_size, flags, csw_override);
    if err != ERR_OK {
        return err;
    }

    let mut cur_addr = addr;
    let mut off = 0usize;
    while off < byte_count {
        let mut tar = cur_addr;
        let ack = cmapi_xfer(swd::REQ_AP_NDP | AP_TAR_ADDR, Some(&mut tar));
        if ack != swd::ACK_OK {
            return ack_to_err(ack);
        }

        let mut chunk_bytes = byte_count - off;
        if addr_inc {
            let to_boundary = 1024 - ((cur_addr & 1023) as usize);
            chunk_bytes = chunk_bytes.min(to_boundary);
        }
        let count = chunk_bytes / asz;

        for _ in 0..count {
            let mut word = match access_size {
                4 => read_u32le(&in_data[off..off + 4]),
                2 => {
                    let shift = (cur_addr & 2) * 8;
                    u32::from(read_u16le(&in_data[off..off + 2])) << shift
                }
                _ => {
                    let shift = (cur_addr & 3) * 8;
                    u32::from(in_data[off]) << shift
                }
            };

            let ack = cmapi_xfer(swd::REQ_AP_NDP | AP_DRW_ADDR, Some(&mut word));
            if ack != swd::ACK_OK {
                return ack_to_err(ack);
            }
            off += asz;
            if addr_inc {
                cur_addr = cur_addr.wrapping_add(u32::from(access_size));
            }
        }
    }

    swd::idle_cycles(SWD_TRAILING_CLKS);
    ERR_OK
}

pub fn saci_write(ap_num: u8, word_count: usize, in_words: &[u8]) -> i32 {
    let st = unsafe { &mut *STATE.0.get() };
    if !st.swd_active {
        return ERR_SWD_PROTOCOL;
    }

    let err = select_ap_bank(st, ap_num, SACI_REG_TXD);
    if err != ERR_OK {
        return err;
    }

    for i in 0..word_count {
        let err = saci_poll_ctl(SACI_REG_TXCTL, false);
        if err != ERR_OK {
            return err;
        }
        let mut word = read_u32le(&in_words[i * 4..i * 4 + 4]);
        let ack = cmapi_xfer(swd::REQ_AP_NDP | SACI_REG_TXD, Some(&mut word));
        if ack != swd::ACK_OK {
            return ack_to_err(ack);
        }
    }

    saci_poll_ctl(SACI_REG_TXCTL, false)
}

pub fn saci_read(ap_num: u8, word_count: usize, out_words: &mut [u8]) -> (i32, usize) {
    let st = unsafe { &mut *STATE.0.get() };
    if !st.swd_active {
        return (ERR_SWD_PROTOCOL, 0);
    }
    let total_bytes = word_count * 4;
    if total_bytes > out_words.len() {
        return (ERR_INVALID_PARAM, 0);
    }

    let err = select_ap_bank(st, ap_num, SACI_REG_RXD);
    if err != ERR_OK {
        return (err, 0);
    }

    for i in 0..word_count {
        let err = saci_poll_ctl(SACI_REG_RXCTL, true);
        if err != ERR_OK {
            return (err, 0);
        }
        let ack = cmapi_xfer(swd::REQ_AP_NDP | swd::REQ_RNW | SACI_REG_RXD, None);
        if ack != swd::ACK_OK {
            return (ack_to_err(ack), 0);
        }
        let mut word = 0u32;
        let ack = cmapi_xfer(DP_RDBUFF_REQ, Some(&mut word));
        if ack != swd::ACK_OK {
            return (ack_to_err(ack), 0);
        }
        write_u32le(&mut out_words[i * 4..i * 4 + 4], word);
    }

    (ERR_OK, total_bytes)
}

pub fn ocd_dap_request(req: &[u8], resp_data: &mut [u8]) -> (i32, usize) {
    let st = unsafe { &mut *STATE.0.get() };
    let mut req_off = 0usize;
    let mut resp_off = 0usize;
    let mut err = if st.swd_active {
        ERR_OK
    } else {
        ERR_SWD_PROTOCOL
    };
    let mut last_was_write = false;

    while req_off < req.len() {
        let cmd = req[req_off];
        req_off += 1;
        if cmd == 0 {
            break;
        }

        let swd_req = (cmd >> 1) & 0x0F;
        if (cmd & SWD_CMD_RNW) != 0 {
            let mut val = 0u32;
            if err == ERR_OK {
                let ack = xfer_retry(swd_req, Some(&mut val));
                last_was_write = false;
                if ack != swd::ACK_OK {
                    err = ack_to_err(ack);
                }
            }
            if resp_off + 4 <= resp_data.len() {
                write_u32le(&mut resp_data[resp_off..resp_off + 4], val);
                resp_off += 4;
            }
        } else {
            if req_off + 4 > req.len() {
                if err == ERR_OK {
                    err = ERR_INVALID_PARAM;
                }
                break;
            }
            let mut wval = read_u32le(&req[req_off..req_off + 4]);
            req_off += 4;

            if err == ERR_OK {
                let ack = xfer_retry(swd_req, Some(&mut wval));
                if ack != swd::ACK_OK {
                    err = ack_to_err(ack);
                    last_was_write = false;
                } else {
                    last_was_write = true;
                    if swd_req == DP_SELECT_REQ {
                        st.select_cache = wval;
                        st.select_valid = true;
                    }
                }
            }
        }
    }

    if err == ERR_OK && last_was_write {
        swd::idle_cycles(SWD_TRAILING_CLKS);
    }

    (err, resp_off)
}

#[inline]
pub fn is_active() -> bool {
    unsafe { (*STATE.0.get()).swd_active }
}
