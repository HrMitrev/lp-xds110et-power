//! LP-XDS110ET Target Auxiliary GPIO & Level-Shifter driver (opcodes `0x29`/`0x2A`).
//!
//! Controls `PF0..PF2` (`XDS_GPIO3`, `XDS_GPIO1`, `XDS_GPIO2`) and the `U49`
//! `SN74AVC4T245RSV` bidirectional level-shifter direction pins `PJ0`/`PJ1`:
//!   - Output -> Input: switch MCU pin `PFx` to input FIRST, then set `PJx` LOW (`B->A`).
//!   - Input -> Output: set `PJx` HIGH (`A->B`), then configure `PFx` as output with
//!     its cached logic level pre-loaded.

use core::sync::atomic::{AtomicU8, Ordering};

use lib_rust_cm::msp432e4::gpio::{self, DriveStrength, Mode, OutputType, Pull, SlewCtl};

use crate::board;
use crate::usb::device as usb_dev;

pub const SUBCMD_VALUE: u32 = 0x8000_0000;
pub const SUBCMD_DIR: u32 = 0x8000_0001;
pub const SUBCMD_BLINK_LED: u32 = 0x8000_0010;
pub const SUBCMD_SWD_SWITCH: u32 = 0x8000_8000;

const VALID_MASK: u8 = board::AUX_GPIO_ALL_PINS; // 0x07: PF0 | PF1 | PF2
const BLINK_CYCLES: u32 = 8;
const BLINK_DELAY_MS: u32 = 133;

static OUTPUT_MASK: AtomicU8 = AtomicU8::new(0);
static OUTPUT_VAL: AtomicU8 = AtomicU8::new(0);

fn set_dir_pin(gpio_bit: u8, is_output: bool) {
    let dir_pin = if gpio_bit == board::AUX_GPIO1_PIN {
        board::AUX_DIR_GPIO1_PIN
    } else if gpio_bit == board::AUX_GPIO2_PIN {
        board::AUX_DIR_GPIO2_PIN
    } else {
        0
    };

    if is_output {
        if dir_pin != 0 {
            gpio::set(board::AUX_DIR_PORT_BASE, dir_pin);
        }
        let val = OUTPUT_VAL.load(Ordering::Relaxed) & gpio_bit;
        gpio::write_pins(board::AUX_GPIO_PORT_BASE, gpio_bit, val);
        gpio::mode_setup(
            board::AUX_GPIO_PORT_BASE,
            Mode::Output,
            Pull::None,
            gpio_bit,
        );
        gpio::set_output_options(
            board::AUX_GPIO_PORT_BASE,
            OutputType::PushPull,
            DriveStrength::Ma8,
            SlewCtl::Disable,
            gpio_bit,
        );
    } else {
        gpio::mode_setup(board::AUX_GPIO_PORT_BASE, Mode::Input, Pull::None, gpio_bit);
        if dir_pin != 0 {
            gpio::clear(board::AUX_DIR_PORT_BASE, dir_pin);
        }
    }
}

fn blink_identify() {
    for _ in 0..BLINK_CYCLES {
        board::led_red_set(true);
        board::led_green_set(false);
        board::delay_ms(BLINK_DELAY_MS);
        board::led_red_set(false);
        board::led_green_set(true);
        board::delay_ms(BLINK_DELAY_MS);
    }
    board::led_red_set(false);
    board::led_green_set(usb_dev::is_configured());
}

/// Initializes `PF0..PF2` as high-Z inputs and `PJ0..PJ1` LOW (`B->A` input).
pub fn init() {
    OUTPUT_MASK.store(0, Ordering::Relaxed);
    OUTPUT_VAL.store(0, Ordering::Relaxed);

    gpio::mode_setup(
        board::AUX_GPIO_PORT_BASE,
        Mode::Input,
        Pull::None,
        board::AUX_GPIO_ALL_PINS,
    );

    gpio::mode_setup(
        board::AUX_DIR_PORT_BASE,
        Mode::Output,
        Pull::None,
        board::AUX_DIR_ALL_PINS,
    );
    gpio::set_output_options(
        board::AUX_DIR_PORT_BASE,
        OutputType::PushPull,
        DriveStrength::Ma8,
        SlewCtl::Disable,
        board::AUX_DIR_ALL_PINS,
    );
    gpio::clear(board::AUX_DIR_PORT_BASE, board::AUX_DIR_ALL_PINS);
}

/// Executes `XDS_GPIO_GET` (opcode `0x29`).
pub fn get(subcmd: u32) -> (i32, u16) {
    let val = match subcmd {
        SUBCMD_VALUE => u16::from(gpio::get(board::AUX_GPIO_PORT_BASE, VALID_MASK) & VALID_MASK),
        SUBCMD_DIR => u16::from(OUTPUT_MASK.load(Ordering::Relaxed) & VALID_MASK),
        _ => 0,
    };
    (0, val)
}

/// Executes `XDS_GPIO_SET` (opcode `0x2A`), where `mask_val = (mask << 8) | val`.
pub fn set(subcmd: u32, mask_val: u16) -> i32 {
    let mask = ((mask_val >> 8) as u8) & VALID_MASK;
    let val = (mask_val as u8) & VALID_MASK;

    match subcmd {
        SUBCMD_VALUE => {
            let eff_mask = mask & OUTPUT_MASK.load(Ordering::Relaxed);
            let eff_val = val & eff_mask;
            let prev = OUTPUT_VAL.load(Ordering::Relaxed);
            OUTPUT_VAL.store((prev & !eff_mask) | eff_val, Ordering::Relaxed);
            if eff_mask != 0 {
                gpio::write_pins(board::AUX_GPIO_PORT_BASE, eff_mask, eff_val);
            }
        }
        SUBCMD_DIR => {
            if mask != 0 {
                let prev = OUTPUT_MASK.load(Ordering::Relaxed);
                let new_out = ((prev & !mask) | (val & mask)) & VALID_MASK;
                OUTPUT_MASK.store(new_out, Ordering::Relaxed);

                for bit in [
                    board::AUX_GPIO3_PIN,
                    board::AUX_GPIO1_PIN,
                    board::AUX_GPIO2_PIN,
                ] {
                    if (mask & bit) != 0 {
                        set_dir_pin(bit, (new_out & bit) != 0);
                    }
                }
            }
        }
        SUBCMD_BLINK_LED => {
            if mask_val != 0 {
                blink_identify();
            }
        }
        SUBCMD_SWD_SWITCH => {}
        _ => {}
    }

    0
}
