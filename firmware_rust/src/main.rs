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

#[entry]
fn main() -> ! {
    // Phase 2+: board::init(), dfu_jump::failsafe_check(), subsystem init, super-loop.
    loop {
        cortex_m::asm::wfi();
    }
}
