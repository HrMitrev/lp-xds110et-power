//! Safe re-entry into TI's preserved 16 KiB USB DFU bootloader (`0x0000_0000`).
//!
//! Matches the verified teardown sequence from `firmware_src/src/dfu_jump.c`
//! (`firmware_3.0.0.45.bin` @ `0x00025F58`) using `lib-rust-cm`.

use core::cell::UnsafeCell;
use core::mem::MaybeUninit;
use core::ptr::{read_volatile, write_volatile};

use lib_rust_cm::msp432e4::nvic;
use lib_rust_cm::msp432e4::systemcontrol::{self, Periph};
use lib_rust_cm::msp432e4::usb;

use crate::board;

/// TI Flash DFU bootloader SVCall vector slot (index 11 = byte offset `0x2C`).
const DFU_BOOTLOADER_ENTRY_VEC_ADDR: usize = 0x0000_002C;
/// `480 MHz` PLL VCO / `8` = `60 MHz` internal USB clock expected by TI DFU bootloader.
const DFU_USB_INTERNAL_CLK_DIV: u8 = 8;
/// Warm-reset double-tap cookie (`"DFU!"`).
const DFU_DOUBLE_RESET_MAGIC: u32 = 0x4446_5521;
const DFU_DOUBLE_RESET_WINDOW_MS: u32 = 400;

struct UninitCookie(UnsafeCell<MaybeUninit<u32>>);

// SAFETY: Only accessed from single-threaded boot code in `failsafe_check()`.
unsafe impl Sync for UninitCookie {}

impl UninitCookie {
    const fn uninit() -> Self {
        Self(UnsafeCell::new(MaybeUninit::uninit()))
    }

    #[inline]
    fn read(&self) -> u32 {
        unsafe { read_volatile(self.0.get().cast::<u32>()) }
    }

    #[inline]
    fn write(&self, val: u32) {
        unsafe { write_volatile(self.0.get().cast::<u32>(), val) };
    }
}

#[unsafe(link_section = ".uninit.DFU_COOKIE")]
static DFU_RESET_COOKIE: UninitCookie = UninitCookie::uninit();

/// Checks the warm-reset cookie and enters DFU mode if reset twice within 400 ms.
pub fn failsafe_check() {
    if DFU_RESET_COOKIE.read() == DFU_DOUBLE_RESET_MAGIC {
        DFU_RESET_COOKIE.write(0);
        enter();
    }

    // Arm the double-reset window briefly while indicating boot on both LEDs.
    DFU_RESET_COOKIE.write(DFU_DOUBLE_RESET_MAGIC);
    board::led_green_set(true);
    board::led_red_set(true);
    board::delay_ms(DFU_DOUBLE_RESET_WINDOW_MS);
    DFU_RESET_COOKIE.write(0);
    board::led_green_set(false);
    board::led_red_set(false);
}

/// Tears down USB, SysTick, and NVIC interrupts and branches to TI's DFU bootloader.
pub fn enter() -> ! {
    board::led_green_set(false);
    board::led_red_set(false);

    if systemcontrol::periph_is_ready(Periph::Usb0) {
        usb::dev_disconnect();
    }

    cortex_m::interrupt::disable();

    unsafe {
        let mut cp = cortex_m::Peripherals::steal();
        cp.SYST.disable_interrupt();
        cp.SYST.disable_counter();
    }

    nvic::disable_all_irqs();

    // Reset USB0 and restore internal 60 MHz clock expected by the DFU bootloader.
    systemcontrol::periph_reset_pulse(Periph::Usb0);
    systemcontrol::periph_enable_and_wait(Periph::Usb0);
    usb::clock_enable(DFU_USB_INTERNAL_CLK_DIV, usb::ClockSource::Internal);

    // Hold detached for ~1 second so the USB host detects disconnect cleanly.
    board::delay_ms(1000);

    unsafe {
        cortex_m::interrupt::enable();

        let entry_addr = read_volatile(DFU_BOOTLOADER_ENTRY_VEC_ADDR as *const u32) as usize;
        let bootloader_enter: unsafe extern "C" fn() -> ! = core::mem::transmute(entry_addr);
        bootloader_enter();
    }
}
