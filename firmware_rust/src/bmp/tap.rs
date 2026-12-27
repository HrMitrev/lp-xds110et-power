//! High-speed SWD & 4-wire JTAG TAP drivers for Black Magic Debug.
//!
//! Drives `PA2` (`TCK`/`SWCLK`), `PA3` (`TMS`/`SWDIO`, via `U10 SN74AVC2T245`
//! `PC5 TMS_DIR`), `PA5` (`TDI`), and samples `PA4` (`TDO`) using
//! single-instruction bit-masked `GPIO_DATA` accesses on LP-XDS110ET.

use core::cell::UnsafeCell;
use core::sync::atomic::Ordering;

use cortex_m::asm::nop;
use lib_rust_cm::cm3::common::Rw32;
use lib_rust_cm::msp432e4::gpio::{self, DriveStrength, Mode, OutputType, Pull, SlewCtl};

use crate::bmp::platform::TARGET_CLK_DIVIDER;
use crate::board;
use crate::dap::swd;

const DATA_TCK: Rw32 = gpio::data(board::JTAG_PORT_BASE, board::JTAG_TCK_PIN);
const DATA_TMS: Rw32 = gpio::data(board::JTAG_PORT_BASE, board::JTAG_TMS_PIN);
const DATA_TDO: Rw32 = gpio::data(board::JTAG_PORT_BASE, board::JTAG_TDO_PIN);
const DATA_TDI: Rw32 = gpio::data(board::JTAG_PORT_BASE, board::JTAG_TDI_PIN);
const DATA_TMS_DIR: Rw32 = gpio::data(board::TMS_DIR_PORT_BASE, board::TMS_DIR_PIN);

// Fast SWD shift assumes PA3 (bit 3) so `raw << 28` lands at bit 31.
const _: () = assert!(board::JTAG_TMS_PIN == (1 << 3));

#[derive(Clone, Copy, PartialEq, Eq)]
enum SwdioDir {
    Float,
    Drive,
}

struct TapCell(UnsafeCell<SwdioDir>);

// SAFETY: Accessed exclusively from the single-threaded main super-loop.
unsafe impl Sync for TapCell {}

static SWDIO_DIR: TapCell = TapCell(UnsafeCell::new(SwdioDir::Float));

#[inline(always)]
fn tap_delay(loops: u32) {
    if loops == u32::MAX {
        nop();
        nop();
        return;
    }
    for _ in 0..loops {
        nop();
    }
}

#[inline(always)]
fn swdio_float() {
    // Release PA3 to input BEFORE switching U10 TMS_DIR LOW (B->A).
    unsafe {
        gpio::dir(board::JTAG_PORT_BASE).clear_bits(board::JTAG_TMS_PIN as u32);
        DATA_TMS_DIR.write(0);
    }
}

#[inline(always)]
fn swdio_drive() {
    // Switch U10 TMS_DIR HIGH (A->B) BEFORE enabling MCU output on PA3.
    unsafe {
        DATA_TMS_DIR.write(board::TMS_DIR_PIN as u32);
        gpio::dir(board::JTAG_PORT_BASE).set_bits(board::JTAG_TMS_PIN as u32);
    }
}

/// Toggles only `SWCLK`/`TCK` output without disturbing `nSRST` or `SWDIO` direction.
pub fn clk_output_enable(enable: bool) {
    if enable {
        unsafe { DATA_TCK.write(0) };
        gpio::mode_setup(
            board::JTAG_PORT_BASE,
            Mode::Output,
            Pull::None,
            board::JTAG_TCK_PIN,
        );
        gpio::set_output_options(
            board::JTAG_PORT_BASE,
            OutputType::PushPull,
            DriveStrength::Ma8,
            SlewCtl::Disable,
            board::JTAG_TCK_PIN,
        );
    } else {
        gpio::mode_setup(
            board::JTAG_PORT_BASE,
            Mode::Input,
            Pull::None,
            board::JTAG_TCK_PIN,
        );
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn bmp_tap_clk_output_enable(enable: bool) {
    clk_output_enable(enable);
}

// ---- SWD TAP (swdptap) ----------------------------------------------------

fn swd_turnaround(dir: SwdioDir) {
    let cur = unsafe { &mut *SWDIO_DIR.0.get() };
    if *cur == dir {
        return;
    }
    *cur = dir;

    let loops = TARGET_CLK_DIVIDER.load(Ordering::Relaxed);
    if dir == SwdioDir::Float {
        swdio_float();
    }
    tap_delay(loops);
    unsafe { DATA_TCK.write(board::JTAG_TCK_PIN as u32) };
    tap_delay(loops);
    unsafe { DATA_TCK.write(0) };
    if dir == SwdioDir::Drive {
        swdio_drive();
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn bmp_rust_swd_init() {
    swd::connect();
    unsafe { DATA_TCK.write(0) };
    unsafe { *SWDIO_DIR.0.get() = SwdioDir::Drive };
}

#[unsafe(no_mangle)]
pub extern "C" fn bmp_rust_swd_seq_in(clock_cycles: usize) -> u32 {
    swd_turnaround(SwdioDir::Float);
    if clock_cycles == 0 {
        return 0;
    }

    let loops = TARGET_CLK_DIVIDER.load(Ordering::Relaxed);
    let mut value = 0u32;

    if loops == u32::MAX {
        for _ in 0..clock_cycles {
            nop();
            nop();
            nop();
            let raw = unsafe { DATA_TMS.read() };
            unsafe { DATA_TCK.write(board::JTAG_TCK_PIN as u32) };
            value = (value >> 1) | (raw << 28);
            nop();
            unsafe { DATA_TCK.write(0) };
        }
    } else {
        for _ in 0..clock_cycles {
            tap_delay(loops);
            let raw = unsafe { DATA_TMS.read() };
            unsafe { DATA_TCK.write(board::JTAG_TCK_PIN as u32) };
            value = (value >> 1) | (raw << 28);
            tap_delay(loops);
            unsafe { DATA_TCK.write(0) };
        }
    }

    if clock_cycles < 32 {
        value >>= 32 - clock_cycles;
    }
    value
}

/// Reads `clock_cycles` SWD bits plus odd parity, storing the value into `ret`.
///
/// # Safety
/// If `ret` is non-null, it must be valid and aligned for a 32-bit write.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn bmp_rust_swd_seq_in_parity(ret: *mut u32, clock_cycles: usize) -> bool {
    let result = bmp_rust_swd_seq_in(clock_cycles);
    let loops = TARGET_CLK_DIVIDER.load(Ordering::Relaxed);

    tap_delay(loops);
    let bit = unsafe { DATA_TMS.read() != 0 };
    unsafe { DATA_TCK.write(board::JTAG_TCK_PIN as u32) };
    tap_delay(loops);
    unsafe { DATA_TCK.write(0) };

    // Terminate read phase with turnaround back to Probe->Target.
    swd_turnaround(SwdioDir::Drive);

    let parity = (result.count_ones() & 1) != 0;
    if !ret.is_null() {
        unsafe { *ret = result };
    }
    parity == bit
}

#[unsafe(no_mangle)]
pub extern "C" fn bmp_rust_swd_seq_out(tms_states: u32, clock_cycles: usize) {
    swd_turnaround(SwdioDir::Drive);
    if clock_cycles == 0 {
        return;
    }

    let loops = TARGET_CLK_DIVIDER.load(Ordering::Relaxed);
    let mut value = tms_states;

    if loops == u32::MAX {
        for _ in 0..clock_cycles {
            unsafe {
                DATA_TMS.write(if (value & 1) != 0 {
                    board::JTAG_TMS_PIN as u32
                } else {
                    0
                });
            }
            nop();
            nop();
            unsafe { DATA_TCK.write(board::JTAG_TCK_PIN as u32) };
            value >>= 1;
            nop();
            unsafe { DATA_TCK.write(0) };
        }
    } else {
        for _ in 0..clock_cycles {
            unsafe {
                DATA_TMS.write(if (value & 1) != 0 {
                    board::JTAG_TMS_PIN as u32
                } else {
                    0
                });
            }
            tap_delay(loops);
            unsafe { DATA_TCK.write(board::JTAG_TCK_PIN as u32) };
            value >>= 1;
            tap_delay(loops);
            unsafe { DATA_TCK.write(0) };
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn bmp_rust_swd_seq_out_parity(tms_states: u32, clock_cycles: usize) {
    let parity = (tms_states.count_ones() & 1) != 0;
    bmp_rust_swd_seq_out(tms_states, clock_cycles);

    let loops = TARGET_CLK_DIVIDER.load(Ordering::Relaxed);
    unsafe {
        DATA_TMS.write(if parity {
            board::JTAG_TMS_PIN as u32
        } else {
            0
        });
    }
    tap_delay(loops);
    unsafe { DATA_TCK.write(board::JTAG_TCK_PIN as u32) };
    tap_delay(loops);
    unsafe { DATA_TCK.write(0) };
}

// ---- 4-Wire JTAG TAP (jtagtap) --------------------------------------------

#[unsafe(no_mangle)]
pub extern "C" fn bmp_rust_jtag_init() {
    swd::connect();
    unsafe { DATA_TCK.write(0) };
    unsafe { *SWDIO_DIR.0.get() = SwdioDir::Drive };
}

#[unsafe(no_mangle)]
pub extern "C" fn bmp_rust_jtag_next(tms: bool, tdi: bool) -> bool {
    let loops = TARGET_CLK_DIVIDER.load(Ordering::Relaxed);
    unsafe {
        DATA_TMS.write(if tms { board::JTAG_TMS_PIN as u32 } else { 0 });
        DATA_TDI.write(if tdi { board::JTAG_TDI_PIN as u32 } else { 0 });
    }
    tap_delay(loops);
    unsafe { DATA_TCK.write(board::JTAG_TCK_PIN as u32) };
    tap_delay(loops);
    let tdo = unsafe { DATA_TDO.read() != 0 };
    unsafe { DATA_TCK.write(0) };
    tdo
}

#[unsafe(no_mangle)]
pub extern "C" fn bmp_rust_jtag_tms_seq(mut tms_states: u32, clock_cycles: usize) {
    for _ in 0..clock_cycles {
        let _ = bmp_rust_jtag_next((tms_states & 1) != 0, true);
        tms_states >>= 1;
    }
}

/// Shifts `clock_cycles` bits on `TDI` and captures `TDO` into `data_out`.
///
/// # Safety
/// When non-null, `data_in` and `data_out` must be valid for `clock_cycles.div_ceil(8)` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn bmp_rust_jtag_tdi_tdo_seq(
    data_out: *mut u8,
    final_tms: bool,
    data_in: *const u8,
    clock_cycles: usize,
) {
    let mut out_byte = 0u8;
    for i in 0..clock_cycles {
        let tms = final_tms && (i + 1 == clock_cycles);
        let tdi = if !data_in.is_null() {
            let byte = unsafe { *data_in.add(i >> 3) };
            ((byte >> (i & 7)) & 1) != 0
        } else {
            false
        };
        let tdo = bmp_rust_jtag_next(tms, tdi);
        if tdo {
            out_byte |= 1u8 << (i & 7);
        }
        if (i & 7) == 7 || (i + 1 == clock_cycles) {
            if !data_out.is_null() {
                unsafe { *data_out.add(i >> 3) = out_byte };
            }
            out_byte = 0;
        }
    }
}

/// Shifts `clock_cycles` bits on `TDI`, ignoring `TDO`.
///
/// # Safety
/// When non-null, `data_in` must be valid for `clock_cycles.div_ceil(8)` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn bmp_rust_jtag_tdi_seq(
    final_tms: bool,
    data_in: *const u8,
    clock_cycles: usize,
) {
    unsafe { bmp_rust_jtag_tdi_tdo_seq(core::ptr::null_mut(), final_tms, data_in, clock_cycles) };
}

#[unsafe(no_mangle)]
pub extern "C" fn bmp_rust_jtag_cycle(tms: bool, tdi: bool, clock_cycles: usize) {
    for _ in 0..clock_cycles {
        let _ = bmp_rust_jtag_next(tms, tdi);
    }
}
