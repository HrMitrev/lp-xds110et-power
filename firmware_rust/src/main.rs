//! Open-source bare-metal Rust firmware for TI LP-XDS110ET (`MSP432E401YTPDT`).
//!
//! Ported from `firmware_src/` onto `lib-rust-cm`.

#![no_std]
#![no_main]
#![deny(unsafe_op_in_unsafe_fn)]

use core::cell::UnsafeCell;

use cortex_m_rt::entry;
use lib_rust_cm as _;
use panic_halt as _;

pub mod bmp;
pub mod board;
pub mod dap;
pub mod dfu_jump;
pub mod energytrace;
pub mod gpio;
pub mod protocol;
pub mod ringbuf;
pub mod uart;
pub mod usb;

/// Firmware version components (BCD: `3.0.0.45` -> `0x0300_0045`).
pub const FW_VERSION_MAJOR: u8 = 0x03;
pub const FW_VERSION_MINOR: u8 = 0x00;
pub const FW_VERSION_PATCH: u8 = 0x00;
pub const FW_VERSION_BUILD: u8 = 0x45;

/// Firmware version marker matching `XDS_VERSION` (CMD `0x03`) wire format:
/// `[build, patch, minor, major]`.
#[used]
#[unsafe(link_section = ".rodata.version")]
pub static FIRMWARE_VERSION: [u8; 4] = [
    FW_VERSION_BUILD,
    FW_VERSION_PATCH,
    FW_VERSION_MINOR,
    FW_VERSION_MAJOR,
];

struct AppState {
    board_ok: bool,
    led_on: bool,
    last_toggle_ms: u32,
}

impl AppState {
    const fn new() -> Self {
        Self {
            board_ok: false,
            led_on: false,
            last_toggle_ms: 0,
        }
    }
}

struct AppCell(UnsafeCell<AppState>);

// SAFETY: Accessed exclusively from the single-threaded main super-loop.
unsafe impl Sync for AppCell {}

static APP: AppCell = AppCell(UnsafeCell::new(AppState::new()));

fn app_update_leds() {
    let app = unsafe { &mut *APP.0.get() };
    let now_ms = board::get_uptime_ms();

    if !app.board_ok {
        // Fast Red fault blink if board ID or ULPI PHY was not detected.
        if now_ms.wrapping_sub(app.last_toggle_ms) >= 150 {
            app.last_toggle_ms = now_ms;
            app.led_on = !app.led_on;
            board::led_red_set(app.led_on);
        }
    } else if usb::device::is_configured() {
        // Solid Green when USB host has enumerated and configured the probe.
        board::led_green_set(true);
    } else {
        // Slow Green blink while awaiting USB host enumeration.
        if now_ms.wrapping_sub(app.last_toggle_ms) >= 500 {
            app.last_toggle_ms = now_ms;
            app.led_on = !app.led_on;
            board::led_green_set(app.led_on);
        }
    }
}

/// Cooperative background callback registered with `bmp::mode::init`:
/// keeps EnergyTrace control, XDS110 mode switch (`0x63`), DFU (`0x26`),
/// and `CDC0` App UART (`ttyACM0`) running at full speed while BMP waits on GDB.
fn app_background_poll() {
    let _ = protocol::xds_cmd::poll();
    let _ = uart::cdc_uart::poll();
    app_update_leds();
}

#[entry]
fn main() -> ! {
    board::init();
    dfu_jump::failsafe_check();

    let hw_version = board::get_hw_version();
    let ulpi_present = board::has_ulpi_phy();
    let board_ok = (hw_version == board::HW_VERSION_LP_XDS110ET) && ulpi_present;

    if board_ok {
        energytrace::et_hdr::init();
        energytrace::et_hdr::boot_calibrate();
    }

    protocol::xds_cmd::init(&FIRMWARE_VERSION);
    dap::cmsis_dap::init(&FIRMWARE_VERSION);
    gpio::aux_gpio::init();
    uart::cdc_uart::init();
    bmp::mode::init(app_background_poll);
    usb::device::init(&FIRMWARE_VERSION);

    unsafe {
        let app = &mut *APP.0.get();
        app.board_ok = board_ok;
        app.led_on = false;
        app.last_toggle_ms = board::get_uptime_ms();
    }

    loop {
        let mut did_work = protocol::xds_cmd::poll();
        if bmp::mode::poll() {
            did_work = true;
        }
        if uart::cdc_uart::poll() {
            did_work = true;
        }
        if !bmp::mode::is_active() && dap::cmsis_dap::poll() {
            did_work = true;
        }
        app_update_leds();

        if !did_work {
            cortex_m::asm::wfi();
        }
    }
}
