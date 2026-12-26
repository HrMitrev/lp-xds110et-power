//! Open-source bare-metal Rust firmware for TI LP-XDS110ET (`MSP432E401YTPDT`).
//!
//! Ported from `firmware_src/` onto `lib-rust-cm`.

#![no_std]
#![no_main]
#![deny(unsafe_op_in_unsafe_fn)]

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
    fn update_leds(&mut self) {
        let now_ms = board::get_uptime_ms();

        if !self.board_ok {
            // Fast Red fault blink if board ID or ULPI PHY was not detected.
            if now_ms.wrapping_sub(self.last_toggle_ms) >= 150 {
                self.last_toggle_ms = now_ms;
                self.led_on = !self.led_on;
                board::led_red_set(self.led_on);
            }
        } else if usb::device::is_configured() {
            // Solid Green when USB host has enumerated and configured the probe.
            board::led_green_set(true);
        } else {
            // Slow Green blink while awaiting USB host enumeration.
            if now_ms.wrapping_sub(self.last_toggle_ms) >= 500 {
                self.last_toggle_ms = now_ms;
                self.led_on = !self.led_on;
                board::led_green_set(self.led_on);
            }
        }
    }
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
    usb::device::init(&FIRMWARE_VERSION);

    let mut app = AppState {
        board_ok,
        led_on: false,
        last_toggle_ms: board::get_uptime_ms(),
    };

    loop {
        let mut did_work = protocol::xds_cmd::poll();
        if uart::cdc_uart::poll() {
            did_work = true;
        }
        if !bmp::mode::is_active() && dap::cmsis_dap::poll() {
            did_work = true;
        }
        app.update_leds();

        if !did_work {
            cortex_m::asm::wfi();
        }
    }
}
