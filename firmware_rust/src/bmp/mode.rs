//! Runtime probe mode manager & cooperative Black Magic Debug bridge.
//!
//! Controls ownership of `CDC1` (`if03` / `ttyACM1`) and the target SWD/JTAG pins:
//!   - `PROBE_MODE_NORMAL (0)`: `CDC1` = Aux/SWO RX UART (`UART7`), SWD = CMSIS-DAP v2 / XDS110
//!   - `PROBE_MODE_BMP (1)`:    `CDC1` = Black Magic Debug GDB RSP server, SWD/JTAG = BMP
//!
//! In both modes, `CDC0` (`ttyACM0` App UART, unless claimed by RTT) and
//! EnergyTrace HDR (`IF 2` / `IF 6`) remain fully operational with zero USB
//! re-enumeration.

use core::cell::UnsafeCell;

use crate::dap::{cmsis_dap, swd, xds_swd};
use crate::protocol::xds_cmd::{ERR_INVALID_PARAM, ERR_OK};
use crate::usb::device::{self as usb_dev, CDC_PORT_AUX};

#[cfg(feature = "bmp")]
use crate::board;

/// Wire values for `XDS_CMD_PROBE_MODE` (opcode `0x63`).
pub const PROBE_MODE_NORMAL: u8 = 0x00;
pub const PROBE_MODE_BMP: u8 = 0x01;
pub const PROBE_MODE_QUERY: u8 = 0xFF;

/// Capability flags returned in byte 1 of opcode `0x63` response.
pub const PROBE_MODE_CAP_SWITCH: u8 = 1 << 0;
pub const PROBE_MODE_CAP_GDB_SERVER: u8 = 1 << 1;
pub const PROBE_MODE_CAP_DEFAULT_BMP: u8 = 1 << 2;

const DEFAULT_MODE: u8 = if cfg!(feature = "default-bmp-mode") {
    PROBE_MODE_BMP
} else {
    PROBE_MODE_NORMAL
};

#[cfg(feature = "bmp")]
const AUTODETECT_PEEK_MAX: usize = 32;
#[cfg(feature = "bmp")]
const AUTODETECT_CTRL_MAX: usize = 4;
#[cfg(feature = "bmp")]
const AUTODETECT_TIMEOUT_MS: u32 = 200;

#[cfg(feature = "bmp")]
#[derive(Clone, Copy, PartialEq, Eq)]
enum GdbDetectResult {
    None,
    Partial,
    Match,
}

#[cfg(feature = "bmp")]
const GDB_SIGNATURES: &[&[u8]] = &[
    b"$qSupported:",
    b"$QStartNoAckMode#",
    b"$qTStatus#",
    b"$qHostInfo#",
    b"$qRcmd,",
    b"$vMustReplyEmpty#",
    b"$Hg0#df",
    b"$?#3f",
    b"$!#21",
    b"!GA#",
    b"!HA#",
];

#[cfg(feature = "bmp")]
unsafe extern "C" {
    fn bmp_core_init();
    fn bmp_core_on_exit();
    fn bmp_core_rtt_enabled() -> bool;
    fn bmp_core_target_active() -> bool;
    fn bmp_core_target_running() -> bool;
    fn bmp_core_poll_step();
}

struct ModeState {
    mode: u8,
    bg_poll: Option<fn()>,
    detect_pending: bool,
    detect_start_ms: u32,
}

impl ModeState {
    const fn new() -> Self {
        Self {
            mode: DEFAULT_MODE,
            bg_poll: None,
            detect_pending: false,
            detect_start_ms: 0,
        }
    }
}

struct ModeCell(UnsafeCell<ModeState>);

// SAFETY: Accessed exclusively from the single-threaded main super-loop.
unsafe impl Sync for ModeCell {}

static STATE: ModeCell = ModeCell(UnsafeCell::new(ModeState::new()));

fn enter_bmp(st: &mut ModeState, flush_rx: bool) {
    // Release any active Normal-mode SWD owner before handing pins to BMP.
    cmsis_dap::force_disconnect();
    if xds_swd::is_active() {
        let _ = xds_swd::disconnect();
    }
    swd::disconnect();
    if flush_rx {
        usb_dev::cdc_rx_flush(CDC_PORT_AUX);
    }
    usb_dev::cdc_tx_flush(CDC_PORT_AUX);
    st.detect_pending = false;
    st.mode = PROBE_MODE_BMP;
}

#[cfg(feature = "bmp")]
#[inline]
fn is_gdb_leading_ctrl(ch: u8) -> bool {
    ch == b'+' || ch == b'-' || ch == 0x03
}

#[cfg(feature = "bmp")]
fn match_handshake(buf: &[u8]) -> GdbDetectResult {
    // Skip up to a few leading ACK/NACK/Ctrl-C bytes before '$' or '!'.
    let mut off = 0usize;
    while off < buf.len() && off < AUTODETECT_CTRL_MAX && is_gdb_leading_ctrl(buf[off]) {
        off += 1;
    }
    if off == buf.len() {
        return if buf.len() <= AUTODETECT_CTRL_MAX {
            GdbDetectResult::Partial
        } else {
            GdbDetectResult::None
        };
    }

    let payload = &buf[off..];
    let mut saw_partial = false;

    for &sig in GDB_SIGNATURES {
        if payload.len() >= sig.len() {
            if &payload[..sig.len()] == sig {
                return GdbDetectResult::Match;
            }
        } else if &sig[..payload.len()] == payload {
            saw_partial = true;
        }
    }

    if saw_partial {
        GdbDetectResult::Partial
    } else {
        GdbDetectResult::None
    }
}

#[cfg(feature = "bmp")]
fn discard_cdc_aux(st: &mut ModeState, max_bytes: usize) {
    let mut sink = [0u8; AUTODETECT_PEEK_MAX];
    let to_drop = max_bytes.min(sink.len());
    let _ = usb_dev::cdc_rx_read(CDC_PORT_AUX, &mut sink[..to_drop]);
    st.detect_pending = false;
}

#[cfg(feature = "bmp")]
fn autodetect_poll(st: &mut ModeState, host_ready: bool) -> bool {
    let avail = usb_dev::cdc_rx_available(CDC_PORT_AUX);
    if avail == 0 {
        st.detect_pending = false;
        return false;
    }

    if !host_ready {
        discard_cdc_aux(st, avail);
        return true;
    }

    let mut buf = [0u8; AUTODETECT_PEEK_MAX];
    let peek_len = usb_dev::cdc_rx_peek(CDC_PORT_AUX, &mut buf);
    match match_handshake(&buf[..peek_len]) {
        GdbDetectResult::Match => {
            // Switch into BMP mode while keeping the triggering packet intact in CDC1 RX.
            enter_bmp(st, false);
            true
        }
        GdbDetectResult::Partial => {
            let now_ms = board::get_uptime_ms();
            if !st.detect_pending {
                st.detect_pending = true;
                st.detect_start_ms = now_ms;
                return false;
            }
            if now_ms.wrapping_sub(st.detect_start_ms) < AUTODETECT_TIMEOUT_MS {
                return false;
            }
            discard_cdc_aux(st, peek_len);
            true
        }
        GdbDetectResult::None => {
            // Non-GDB data: drain & discard.
            discard_cdc_aux(st, peek_len);
            true
        }
    }
}

/// Initializes probe mode to `DEFAULT_MODE`, registers `bg_poll`, and initializes BMP TAPs.
pub fn init(bg_poll: fn()) {
    unsafe {
        let st = &mut *STATE.0.get();
        st.mode = DEFAULT_MODE;
        st.bg_poll = Some(bg_poll);
        st.detect_pending = false;
        st.detect_start_ms = 0;
    }

    #[cfg(feature = "bmp")]
    {
        unsafe { bmp_core_init() };
        // Leave target SWD/JTAG lines in high-Z idle until BMP scan actually runs.
        swd::disconnect();
    }
}

/// Invokes the registered cooperative background poll callback.
#[inline]
pub fn background_poll() {
    let cb = unsafe { (*STATE.0.get()).bg_poll };
    if let Some(f) = cb {
        f();
    }
}

/// Returns the current probe mode (`PROBE_MODE_NORMAL` or `PROBE_MODE_BMP`).
#[inline]
pub fn get() -> u8 {
    unsafe { (*STATE.0.get()).mode }
}

/// Returns the probe mode capability bitmask.
#[inline]
pub fn get_caps() -> u8 {
    let mut caps = PROBE_MODE_CAP_SWITCH;
    if cfg!(feature = "bmp") {
        caps |= PROBE_MODE_CAP_GDB_SERVER;
    }
    if cfg!(feature = "default-bmp-mode") {
        caps |= PROBE_MODE_CAP_DEFAULT_BMP;
    }
    caps
}

/// Returns `true` when the probe is currently in `PROBE_MODE_BMP`.
#[inline]
pub fn is_active() -> bool {
    get() == PROBE_MODE_BMP
}

/// Returns `true` when BMP mode is active and SEGGER RTT has claimed `CDC0`.
#[inline]
pub fn rtt_is_active() -> bool {
    #[cfg(feature = "bmp")]
    {
        is_active() && unsafe { bmp_core_rtt_enabled() }
    }
    #[cfg(not(feature = "bmp"))]
    {
        false
    }
}

/// Switches probe mode cleanly, disconnecting any active SWD/BMP session and flushing `CDC1`.
pub fn set(mode: u8) -> i32 {
    if mode != PROBE_MODE_NORMAL && mode != PROBE_MODE_BMP {
        return ERR_INVALID_PARAM;
    }

    let st = unsafe { &mut *STATE.0.get() };
    if mode == st.mode {
        return ERR_OK;
    }

    if mode == PROBE_MODE_BMP {
        enter_bmp(st, true);
    } else {
        #[cfg(feature = "bmp")]
        unsafe {
            bmp_core_on_exit();
        }
        swd::disconnect();
        usb_dev::cdc_rx_flush(CDC_PORT_AUX);
        usb_dev::cdc_tx_flush(CDC_PORT_AUX);
        st.detect_pending = false;
        st.mode = PROBE_MODE_NORMAL;
    }

    ERR_OK
}

/// Cooperative super-loop poll for GDB auto-detect (in Normal mode) and BMP GDB server.
pub fn poll() -> bool {
    #[cfg(feature = "bmp")]
    {
        let st = unsafe { &mut *STATE.0.get() };
        let host_ready = usb_dev::is_configured() && usb_dev::cdc_is_dtr_asserted(CDC_PORT_AUX);

        if st.mode != PROBE_MODE_BMP {
            let did_detect = autodetect_poll(st, host_ready);
            if st.mode != PROBE_MODE_BMP {
                return did_detect;
            }
            // Fall through immediately to serve the triggering GDB/BMP packet.
        }

        if !host_ready {
            if unsafe { bmp_core_target_active() } {
                unsafe { bmp_core_on_exit() };
                swd::disconnect();
                return true;
            }
            return false;
        }

        // Stay non-blocking in main() super-loop when GDB client is connected but idle.
        if !unsafe { bmp_core_target_running() } && usb_dev::cdc_rx_available(CDC_PORT_AUX) == 0 {
            return false;
        }

        unsafe { bmp_core_poll_step() };
        true
    }
    #[cfg(not(feature = "bmp"))]
    {
        false
    }
}

// ---- C FFI exports for bmp_shim.c -----------------------------------------

#[cfg(feature = "bmp")]
#[unsafe(no_mangle)]
pub extern "C" fn bmp_mode_is_active() -> bool {
    is_active()
}

#[cfg(feature = "bmp")]
#[unsafe(no_mangle)]
pub extern "C" fn bmp_mode_background_poll() {
    background_poll();
}
