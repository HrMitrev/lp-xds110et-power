//! Black Magic Debug platform HAL, CDC1 GDB RSP & CDC0 SEGGER RTT transport,
//! and stack-guarded newlib `_sbrk` / syscall stubs for LP-XDS110ET.

use core::cell::UnsafeCell;
use core::ffi::{c_char, c_int, c_void};
use core::ptr;
use core::sync::atomic::{AtomicU32, Ordering};

use crate::bmp::{mode as bmp_mode, tap};
use crate::board;
use crate::dfu_jump;
use crate::usb::device::{self as usb_dev, CDC_PORT_APP, CDC_PORT_AUX};

const BMP_GDB_TX_BUF_SIZE: usize = 64;
const RTT_DOWN_BUF_SIZE: usize = 256;

/// Reserve 16 KiB at top of 256 KiB SRAM (`0x2004_0000`) for MSP stack.
const HEAP_END_ADDR: usize = 0x2004_0000 - 0x4000;
const ENOMEM: c_int = 12;

/// SWCLK delay loop count exported as `target_clk_divider` for upstream BMP `timing.h`.
#[unsafe(export_name = "target_clk_divider")]
pub static TARGET_CLK_DIVIDER: AtomicU32 = AtomicU32::new(2);

unsafe extern "C" {
    static rtt_flag_skip: bool;
    fn __errno() -> *mut c_int;
}

struct PlatformState {
    max_freq_hz: u32,
    gdb_tx_buf: [u8; BMP_GDB_TX_BUF_SIZE],
    gdb_tx_count: usize,
    rtt_down_buf: [u8; RTT_DOWN_BUF_SIZE],
    rtt_down_head: usize,
    rtt_down_tail: usize,
    heap_cur: usize,
}

impl PlatformState {
    const fn new() -> Self {
        Self {
            max_freq_hz: 4_000_000,
            gdb_tx_buf: [0; BMP_GDB_TX_BUF_SIZE],
            gdb_tx_count: 0,
            rtt_down_buf: [0; RTT_DOWN_BUF_SIZE],
            rtt_down_head: 0,
            rtt_down_tail: 0,
            heap_cur: 0,
        }
    }
}

struct PlatformCell(UnsafeCell<PlatformState>);

// SAFETY: Accessed exclusively from the single-threaded main super-loop.
unsafe impl Sync for PlatformCell {}

static STATE: PlatformCell = PlatformCell(UnsafeCell::new(PlatformState::new()));

#[inline]
fn gdb_link_open() -> bool {
    bmp_mode::is_active() && usb_dev::is_configured() && usb_dev::cdc_is_dtr_asserted(CDC_PORT_AUX)
}

// ---- 1. Platform HAL (platform_support.h / timing.h / platform.h) ---------

#[unsafe(no_mangle)]
pub extern "C" fn board_led_red_set(on: bool) {
    board::led_red_set(on);
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_init() {
    let st = unsafe { &mut *STATE.0.get() };
    st.max_freq_hz = 4_000_000;
    if st.heap_cur == 0 {
        st.heap_cur = cortex_m_rt::heap_start() as usize;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_time_ms() -> u32 {
    board::get_uptime_ms()
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_delay(ms: u32) {
    let start = board::get_uptime_ms();
    while board::get_uptime_ms().wrapping_sub(start) < ms {
        bmp_mode::background_poll();
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_hwversion() -> c_int {
    board::get_hw_version() as c_int
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_target_voltage_sense() -> u32 {
    // LP-XDS110ET supplies regulated 3.3 V (BMP units: 0.1 V -> 33).
    33
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_target_voltage() -> *const c_char {
    c"3.3V".as_ptr()
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_nrst_set_val(assert: bool) {
    board::srst_set(assert);
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_nrst_get_val() -> bool {
    board::srst_get()
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_target_get_power() -> bool {
    true
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_target_set_power(_power: bool) -> bool {
    false
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_request_boot() {
    dfu_jump::enter();
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_max_frequency_set(freq: u32) {
    let st = unsafe { &mut *STATE.0.get() };
    if freq == 0 {
        TARGET_CLK_DIVIDER.store(u32::MAX, Ordering::Relaxed);
        st.max_freq_hz = 10_000_000;
        return;
    }

    let sys_clk = board::get_sys_clock_hz();
    let half_cycles = sys_clk / (2 * freq);
    if half_cycles <= 6 {
        TARGET_CLK_DIVIDER.store(u32::MAX, Ordering::Relaxed);
        st.max_freq_hz = 10_000_000;
    } else {
        TARGET_CLK_DIVIDER.store((half_cycles - 6) / 4, Ordering::Relaxed);
        st.max_freq_hz = freq;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_max_frequency_get() -> u32 {
    unsafe { (*STATE.0.get()).max_freq_hz }
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_target_clk_output_enable(enable: bool) {
    tap::clk_output_enable(enable);
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_ospeed_update(_frequency: u32) {}

#[unsafe(no_mangle)]
pub extern "C" fn platform_spi_init(_bus: u32) -> bool {
    false
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_spi_deinit(_bus: u32) -> bool {
    false
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_spi_chip_select(_device_select: u8) -> bool {
    false
}

#[unsafe(no_mangle)]
pub extern "C" fn platform_spi_xfer(_bus: u32, _value: u8) -> u8 {
    0xFF
}

#[unsafe(no_mangle)]
pub extern "C" fn debug_serial_send_stdout(_data: *const u8, _len: usize) {}

// ---- 2. GDB RSP Transport (gdb_if.h) over USB CDC1 (ttyACM1) --------------

#[unsafe(no_mangle)]
pub extern "C" fn gdb_if_init() -> c_int {
    unsafe {
        (*STATE.0.get()).gdb_tx_count = 0;
    }
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn gdb_if_flush(_force: bool) {
    let st = unsafe { &mut *STATE.0.get() };
    if st.gdb_tx_count == 0 {
        return;
    }

    let mut offset = 0usize;
    while offset < st.gdb_tx_count {
        if !gdb_link_open() {
            st.gdb_tx_count = 0;
            return;
        }
        let space = usb_dev::cdc_tx_space(CDC_PORT_AUX);
        if space == 0 {
            bmp_mode::background_poll();
            continue;
        }
        let rem = st.gdb_tx_count - offset;
        let chunk = rem.min(space);
        offset += usb_dev::cdc_tx_write(CDC_PORT_AUX, &st.gdb_tx_buf[offset..offset + chunk]);
    }

    st.gdb_tx_count = 0;
}

#[unsafe(no_mangle)]
pub extern "C" fn gdb_if_putchar(c: c_char, flush: bool) {
    let st = unsafe { &mut *STATE.0.get() };
    st.gdb_tx_buf[st.gdb_tx_count] = c;
    st.gdb_tx_count += 1;
    if flush || st.gdb_tx_count >= BMP_GDB_TX_BUF_SIZE {
        gdb_if_flush(flush);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn gdb_if_getchar() -> c_char {
    while usb_dev::cdc_rx_available(CDC_PORT_AUX) == 0 {
        if !gdb_link_open() {
            return 0x04 as c_char;
        }
        bmp_mode::background_poll();
        if usb_dev::cdc_rx_available(CDC_PORT_AUX) == 0 {
            cortex_m::asm::wfi();
        }
    }

    let mut ch = [0u8; 1];
    if usb_dev::cdc_rx_read(CDC_PORT_AUX, &mut ch) == 0 {
        return 0x04 as c_char;
    }
    ch[0] as c_char
}

#[unsafe(no_mangle)]
pub extern "C" fn gdb_if_getchar_to(timeout: u32) -> c_char {
    const TIMEOUT_CHAR: c_char = (-1i8) as c_char;

    if timeout == 0 {
        bmp_mode::background_poll();
        if !gdb_link_open() {
            return 0x04 as c_char;
        }
        let mut ch = [0u8; 1];
        if usb_dev::cdc_rx_read(CDC_PORT_AUX, &mut ch) > 0 {
            return ch[0] as c_char;
        }
        return TIMEOUT_CHAR;
    }

    let start_ms = board::get_uptime_ms();
    while usb_dev::cdc_rx_available(CDC_PORT_AUX) == 0 {
        if !gdb_link_open() {
            return 0x04 as c_char;
        }
        if board::get_uptime_ms().wrapping_sub(start_ms) >= timeout {
            return TIMEOUT_CHAR;
        }
        bmp_mode::background_poll();
    }

    let mut ch = [0u8; 1];
    if usb_dev::cdc_rx_read(CDC_PORT_AUX, &mut ch) == 0 {
        return 0x04 as c_char;
    }
    ch[0] as c_char
}

// ---- 3. SEGGER RTT Transport (rtt_if.h) over USB CDC0 (ttyACM0) -----------

#[unsafe(no_mangle)]
pub extern "C" fn rtt_if_init() -> c_int {
    let st = unsafe { &mut *STATE.0.get() };
    st.rtt_down_head = 0;
    st.rtt_down_tail = 0;
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn rtt_if_exit() -> c_int {
    let st = unsafe { &mut *STATE.0.get() };
    st.rtt_down_head = 0;
    st.rtt_down_tail = 0;
    0
}

fn rtt_push_bytes(st: &mut PlatformState, bytes: &[u8]) {
    for &b in bytes {
        let next_head = (st.rtt_down_head + 1) % RTT_DOWN_BUF_SIZE;
        if next_head == st.rtt_down_tail {
            break;
        }
        st.rtt_down_buf[st.rtt_down_head] = b;
        st.rtt_down_head = next_head;
    }
}

/// Copies `len` host-to-target RTT bytes from `data_buf` into the down ring.
///
/// # Safety
/// If `data_buf` is non-null and `len > 0`, `data_buf` must be valid for reads of `len` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rtt_load_recv_buf(data_buf: *const c_char, len: usize) {
    if data_buf.is_null() || len == 0 {
        return;
    }
    let slice = unsafe { core::slice::from_raw_parts(data_buf.cast::<u8>(), len) };
    let st = unsafe { &mut *STATE.0.get() };
    rtt_push_bytes(st, slice);
}

fn rtt_drain_cdc0(st: &mut PlatformState) {
    let mut tmp = [0u8; 64];
    while usb_dev::cdc_rx_available(CDC_PORT_APP) > 0 {
        let head = st.rtt_down_head;
        let tail = st.rtt_down_tail;
        let free_space = if tail <= head {
            RTT_DOWN_BUF_SIZE - head + tail - 1
        } else {
            tail - head - 1
        };
        if free_space == 0 {
            if unsafe { rtt_flag_skip } {
                let _ = usb_dev::cdc_rx_read(CDC_PORT_APP, &mut tmp);
                continue;
            }
            break;
        }
        let want = free_space.min(tmp.len());
        let got = usb_dev::cdc_rx_read(CDC_PORT_APP, &mut tmp[..want]);
        if got == 0 {
            break;
        }
        rtt_push_bytes(st, &tmp[..got]);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn rtt_nodata(channel: u32) -> bool {
    if channel != 0 {
        return true;
    }
    let st = unsafe { &mut *STATE.0.get() };
    rtt_drain_cdc0(st);
    st.rtt_down_head == st.rtt_down_tail
}

#[unsafe(no_mangle)]
pub extern "C" fn rtt_getchar(channel: u32) -> i32 {
    if channel != 0 {
        return -1;
    }
    let st = unsafe { &mut *STATE.0.get() };
    rtt_drain_cdc0(st);
    if st.rtt_down_head == st.rtt_down_tail {
        return -1;
    }
    let ch = st.rtt_down_buf[st.rtt_down_tail];
    st.rtt_down_tail = (st.rtt_down_tail + 1) % RTT_DOWN_BUF_SIZE;
    ch as i32
}

/// Writes `len` target-to-host RTT bytes from `buf` to `CDC0`.
///
/// # Safety
/// If `buf` is non-null and `len > 0`, `buf` must be valid for reads of `len` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rtt_write(channel: u32, buf: *const c_char, len: u32) -> u32 {
    if channel != 0 || len == 0 || buf.is_null() {
        return len;
    }
    if !bmp_mode::is_active()
        || !usb_dev::is_configured()
        || !usb_dev::cdc_is_dtr_asserted(CDC_PORT_APP)
    {
        return len;
    }

    let bytes = unsafe { core::slice::from_raw_parts(buf.cast::<u8>(), len as usize) };
    let mut offset = 0usize;
    let start_ms = board::get_uptime_ms();

    while offset < bytes.len() {
        let space = usb_dev::cdc_tx_space(CDC_PORT_APP);
        if space == 0 {
            if board::get_uptime_ms().wrapping_sub(start_ms) >= 25 {
                return offset as u32;
            }
            bmp_mode::background_poll();
            continue;
        }
        let rem = bytes.len() - offset;
        let chunk = rem.min(space);
        offset += usb_dev::cdc_tx_write(CDC_PORT_APP, &bytes[offset..offset + chunk]);
    }
    len
}

// ---- 4. Stack-Guarded Newlib `_sbrk` & Minimal Syscall Stubs --------------

#[unsafe(no_mangle)]
pub extern "C" fn _sbrk(incr: isize) -> *mut c_void {
    let st = unsafe { &mut *STATE.0.get() };
    let heap_start = cortex_m_rt::heap_start() as usize;
    if st.heap_cur == 0 {
        st.heap_cur = heap_start;
    }

    let next = match st.heap_cur.checked_add_signed(incr) {
        Some(n) if (heap_start..=HEAP_END_ADDR).contains(&n) => n,
        _ => {
            unsafe {
                ptr::write(__errno(), ENOMEM);
            }
            return ptr::without_provenance_mut::<c_void>(usize::MAX);
        }
    };

    let prev = st.heap_cur;
    st.heap_cur = next;
    ptr::without_provenance_mut::<c_void>(prev)
}

#[unsafe(no_mangle)]
pub extern "C" fn _write(_file: c_int, _ptr: *const c_void, len: usize) -> c_int {
    len as c_int
}

#[unsafe(no_mangle)]
pub extern "C" fn _read(_file: c_int, _ptr: *mut c_void, len: usize) -> c_int {
    len as c_int
}

#[unsafe(no_mangle)]
pub extern "C" fn _close(_file: c_int) -> c_int {
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn _lseek(_file: c_int, _offset: isize, _whence: c_int) -> isize {
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn _isatty(_file: c_int) -> c_int {
    1
}

#[unsafe(no_mangle)]
pub extern "C" fn _getpid() -> c_int {
    1
}

#[unsafe(no_mangle)]
pub extern "C" fn _kill(_pid: c_int, _sig: c_int) -> c_int {
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn _exit(_status: c_int) -> ! {
    loop {
        cortex_m::asm::wfi();
    }
}
