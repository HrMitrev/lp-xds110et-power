//! High-speed ARM ADIv5.2 Serial Wire Debug (SWD) bit-bang engine for LP-XDS110ET.
//!
//! Uses `lib-rust-cm` MSP432E4 bit-masked `gpio::data(port, mask)` writes and
//! `gpio::dir()` for single-instruction `SWCLK`/`SWDIO` toggling (up to ~10 MHz)
//! with calibrated loop pacing for exact SWCLK frequency control.

use core::cell::UnsafeCell;

use cortex_m::asm::nop;
use lib_rust_cm::cm3::common::Rw32;
use lib_rust_cm::msp432e4::gpio::{self, DriveStrength, Mode, OutputType, Pull, SlewCtl};

use crate::board;

// CMSIS-DAP SWD transfer request bit definitions
pub const REQ_AP_NDP: u8 = 1 << 0;
pub const REQ_RNW: u8 = 1 << 1;
pub const REQ_A2: u8 = 1 << 2;
pub const REQ_A3: u8 = 1 << 3;

// SWD ACK codes (3-bit LSB-first wire values)
pub const ACK_OK: u8 = 0x01;
pub const ACK_WAIT: u8 = 0x02;
pub const ACK_FAULT: u8 = 0x04;
/// Parity error on received data.
pub const ACK_ERROR: u8 = 0x08;

// CMSIS-DAP DAP_SWJ_Pins bit definitions
pub const PIN_SWCLK_TCK: u8 = 0x01;
pub const PIN_SWDIO_TMS: u8 = 0x02;
pub const PIN_TDI: u8 = 0x04;
pub const PIN_TDO: u8 = 0x08;
pub const PIN_NRESET: u8 = 0x80;
pub const PIN_READ_MASK: u8 = PIN_SWCLK_TCK | PIN_SWDIO_TMS | PIN_TDI | PIN_TDO | PIN_NRESET;

// Bit-masked MSP432E4 GPIO data registers (single-instruction access)
const DATA_TCK: Rw32 = gpio::data(board::JTAG_PORT_BASE, board::JTAG_TCK_PIN);
const DATA_TMS: Rw32 = gpio::data(board::JTAG_PORT_BASE, board::JTAG_TMS_PIN);
const DATA_TCK_TMS: Rw32 = gpio::data(
    board::JTAG_PORT_BASE,
    board::JTAG_TCK_PIN | board::JTAG_TMS_PIN,
);
const DATA_TMS_DIR: Rw32 = gpio::data(board::TMS_DIR_PORT_BASE, board::TMS_DIR_PIN);

const GPIO_OVERHEAD_CYCLES: u32 = 6;
const DELAY_LOOP_CYCLES: u32 = 4;
const DEFAULT_CLOCK_HZ: u32 = 1_000_000;

const _: () = assert!(
    board::JTAG_TMS_PIN == (1 << 3),
    "fast read loop shifts bit 3 << 28 into bit 31"
);

struct SwdState {
    half_loops: u32,
    turnaround: u8,
    data_phase: bool,
    idle_cycles: u8,
}

struct SwdCell(UnsafeCell<SwdState>);

// SAFETY: Accessed exclusively from the single-threaded main super-loop.
unsafe impl Sync for SwdCell {}

static SWD: SwdCell = SwdCell(UnsafeCell::new(SwdState {
    half_loops: 13,
    turnaround: 1,
    data_phase: false,
    idle_cycles: 0,
}));

#[inline(always)]
fn delay_half(loops: u32) {
    for _ in 0..loops {
        nop();
    }
}

#[inline(always)]
const fn parity32(mut val: u32) -> u32 {
    val ^= val >> 16;
    val ^= val >> 8;
    val ^= val >> 4;
    val &= 0x0F;
    (0x6996u32 >> val) & 1
}

#[inline(always)]
fn clk_low() {
    unsafe { DATA_TCK.write(0) };
}

#[inline(always)]
fn dio_write(bit: u32) {
    unsafe {
        DATA_TMS.write(if bit != 0 {
            u32::from(board::JTAG_TMS_PIN)
        } else {
            0
        });
    }
}

#[inline(always)]
fn dio_dir_out() {
    // Switch U10 TMS_DIR HIGH (A->B) BEFORE enabling MCU output on PA3
    unsafe {
        DATA_TMS_DIR.write(u32::from(board::TMS_DIR_PIN));
        gpio::dir(board::JTAG_PORT_BASE).set_bits(u32::from(board::JTAG_TMS_PIN));
    }
}

#[inline(always)]
fn dio_dir_in() {
    // Release PA3 to input BEFORE switching U10 TMS_DIR LOW (B->A)
    unsafe {
        gpio::dir(board::JTAG_PORT_BASE).clear_bits(u32::from(board::JTAG_TMS_PIN));
        DATA_TMS_DIR.write(0);
    }
}

#[inline(always)]
fn write_bit(bit: u32, loops: u32) {
    let dio = if bit != 0 {
        u32::from(board::JTAG_TMS_PIN)
    } else {
        0
    };
    unsafe { DATA_TCK_TMS.write(dio) };
    delay_half(loops);
    unsafe { DATA_TCK_TMS.write(dio | u32::from(board::JTAG_TCK_PIN)) };
    delay_half(loops);
}

#[inline(always)]
fn read_bit(loops: u32) -> u32 {
    unsafe { DATA_TCK.write(0) };
    if loops == 0 {
        // ~30 ns settling margin for U10 level shifter & target T_do at max speed
        nop();
        nop();
        nop();
    } else {
        delay_half(loops);
    }
    let bit = u32::from(unsafe { DATA_TMS.read() } != 0);
    unsafe { DATA_TCK.write(u32::from(board::JTAG_TCK_PIN)) };
    delay_half(loops);
    bit
}

#[inline(always)]
fn clock_cycle(loops: u32) {
    unsafe { DATA_TCK.write(0) };
    delay_half(loops);
    unsafe { DATA_TCK.write(u32::from(board::JTAG_TCK_PIN)) };
    delay_half(loops);
}

// ---- Public API -----------------------------------------------------------

/// Enables Cortex-M4 DWT cycle counter and places SWD/JTAG lines in safe high-Z idle.
pub fn init() {
    unsafe {
        let mut cp = cortex_m::Peripherals::steal();
        cp.DCB.enable_trace();
        cp.DWT.enable_cycle_counter();

        let st = &mut *SWD.0.get();
        st.turnaround = 1;
        st.data_phase = false;
        st.idle_cycles = 0;
    }
    set_clock_hz(DEFAULT_CLOCK_HZ);
    disconnect();
}

/// Configures Port A and `PC5` (`U10 TMS_DIR`) for active SWD operation.
pub fn connect() {
    gpio::set(board::TMS_DIR_PORT_BASE, board::TMS_DIR_PIN);

    let out_pins = board::JTAG_TCK_PIN | board::JTAG_TMS_PIN | board::JTAG_TDI_PIN;
    // Idle SWCLK LOW per ARM ADIv5 SWD spec (also prevents latching BOOT0=1 on STM32G0)
    gpio::write_pins(
        board::JTAG_PORT_BASE,
        out_pins,
        board::JTAG_TMS_PIN | board::JTAG_TDI_PIN,
    );
    gpio::mode_setup(board::JTAG_PORT_BASE, Mode::Output, Pull::None, out_pins);
    gpio::set_output_options(
        board::JTAG_PORT_BASE,
        OutputType::PushPull,
        DriveStrength::Ma8,
        SlewCtl::Disable,
        out_pins,
    );

    gpio::mode_setup(
        board::JTAG_PORT_BASE,
        Mode::Input,
        Pull::Up,
        board::JTAG_TDO_PIN,
    );
}

/// Releases Port A and `PC5` (`U10 TMS_DIR`) back to safe high-Z input state.
pub fn disconnect() {
    let jtag_pins =
        board::JTAG_TCK_PIN | board::JTAG_TMS_PIN | board::JTAG_TDO_PIN | board::JTAG_TDI_PIN;

    gpio::mode_setup(board::JTAG_PORT_BASE, Mode::Input, Pull::None, jtag_pins);
    gpio::clear(board::TMS_DIR_PORT_BASE, board::TMS_DIR_PIN);

    board::srst_set(false);
}

/// Sets target SWCLK frequency in Hz.
pub fn set_clock_hz(clock_hz: u32) {
    if clock_hz == 0 {
        return;
    }
    let sys_clk = board::get_sys_clock_hz();
    let half_cycles = sys_clk / (2 * clock_hz);
    let loops = if half_cycles > GPIO_OVERHEAD_CYCLES {
        (half_cycles - GPIO_OVERHEAD_CYCLES) / DELAY_LOOP_CYCLES
    } else {
        0
    };
    unsafe { (*SWD.0.get()).half_loops = loops };
}

/// Configures SWD turnaround cycles (`1..=4`), data-phase-on-WAIT/FAULT, and idle cycles.
pub fn configure(turnaround_cycles: u8, data_phase: bool, idle_cycles: u8) {
    unsafe {
        let st = &mut *SWD.0.get();
        if (1..=4).contains(&turnaround_cycles) {
            st.turnaround = turnaround_cycles;
        }
        st.data_phase = data_phase;
        st.idle_cycles = idle_cycles;
    }
}

/// Reads current logic levels of `SWCLK`/`SWDIO`/`TDI`/`TDO`/`nRESET`.
pub fn pins_read() -> u8 {
    let read_mask = board::JTAG_TCK_PIN
        | board::JTAG_TMS_PIN
        | board::JTAG_TDO_PIN
        | board::JTAG_TDI_PIN
        | board::TARGET_SRST_PIN;
    let raw = gpio::get(board::JTAG_PORT_BASE, read_mask);
    let mut pins = 0u8;

    if (raw & board::JTAG_TCK_PIN) != 0 {
        pins |= PIN_SWCLK_TCK;
    }
    if (raw & board::JTAG_TMS_PIN) != 0 {
        pins |= PIN_SWDIO_TMS;
    }
    if (raw & board::JTAG_TDI_PIN) != 0 {
        pins |= PIN_TDI;
    }
    if (raw & board::JTAG_TDO_PIN) != 0 {
        pins |= PIN_TDO;
    }
    if (raw & board::TARGET_SRST_PIN) != 0 {
        pins |= PIN_NRESET;
    }
    pins
}

/// Drives selected SWJ pins (`pin_sel` bitmask) to `pin_out` values.
pub fn pins_write(pin_out: u8, pin_sel: u8) {
    if (pin_sel & PIN_SWCLK_TCK) != 0 {
        gpio::write_pins(
            board::JTAG_PORT_BASE,
            board::JTAG_TCK_PIN,
            if (pin_out & PIN_SWCLK_TCK) != 0 {
                board::JTAG_TCK_PIN
            } else {
                0
            },
        );
    }
    if (pin_sel & PIN_SWDIO_TMS) != 0 {
        dio_dir_out();
        gpio::write_pins(
            board::JTAG_PORT_BASE,
            board::JTAG_TMS_PIN,
            if (pin_out & PIN_SWDIO_TMS) != 0 {
                board::JTAG_TMS_PIN
            } else {
                0
            },
        );
    }
    if (pin_sel & PIN_TDI) != 0 {
        gpio::write_pins(
            board::JTAG_PORT_BASE,
            board::JTAG_TDI_PIN,
            if (pin_out & PIN_TDI) != 0 {
                board::JTAG_TDI_PIN
            } else {
                0
            },
        );
    }
    if (pin_sel & PIN_NRESET) != 0 {
        board::srst_set((pin_out & PIN_NRESET) == 0);
    }
}

/// Shifts out `bit_count` (`1..=256`) LSB-first bits on SWDIO (`DAP_SWJ_Sequence`).
pub fn sequence(bit_count: u32, data: &[u8]) {
    let loops = unsafe { (*SWD.0.get()).half_loops };
    dio_dir_out();

    let mut byte_idx = 0usize;
    let mut byte_val = 0u32;
    for i in 0..bit_count {
        if (i & 7) == 0 {
            byte_val = u32::from(data[byte_idx]);
            byte_idx += 1;
        }
        write_bit(byte_val & 1, loops);
        byte_val >>= 1;
    }
    clk_low();
}

/// Clocks `count` idle SWCLK cycles with SWDIO LOW.
pub fn idle_cycles(count: u32) {
    let loops = unsafe { (*SWD.0.get()).half_loops };
    dio_dir_out();
    for _ in 0..count {
        write_bit(0, loops);
    }
    clk_low();
    dio_write(0);
}

/// Executes a single SWD DP/AP read or write transaction.
///
/// `request` low 4 bits = `[A3, A2, RnW, APnDP]`.
/// Returns 3-bit ACK (`ACK_OK` / `ACK_WAIT` / `ACK_FAULT` / `0x07`) or `ACK_ERROR` on parity mismatch.
pub fn transfer(request: u8, data: Option<&mut u32>) -> u8 {
    let (loops, turnaround, data_phase, idle_cnt) = unsafe {
        let st = &*SWD.0.get();
        (st.half_loops, st.turnaround, st.data_phase, st.idle_cycles)
    };

    // 1. Build and transmit 8-bit SWD packet header (LSB first)
    let req4 = u32::from(request & 0x0F);
    let parity = parity32(req4);
    let mut hdr = 0x81u32 | (req4 << 1) | (parity << 5);

    dio_dir_out();
    for _ in 0..8 {
        write_bit(hdr & 1, loops);
        hdr >>= 1;
    }

    // 2. Turnaround: Probe -> Target
    dio_dir_in();
    for _ in 0..turnaround {
        clock_cycle(loops);
    }

    // 3. Receive 3-bit ACK (LSB first)
    let mut ack = read_bit(loops) as u8;
    ack |= (read_bit(loops) as u8) << 1;
    ack |= (read_bit(loops) as u8) << 2;

    if ack == ACK_OK {
        if (request & REQ_RNW) != 0 {
            // 4a. Read 32-bit word + parity bit (LSB first)
            let mut val = 0u32;
            if loops == 0 {
                for _ in 0..32 {
                    unsafe { DATA_TCK.write(0) };
                    nop();
                    nop();
                    nop();
                    let bit = unsafe { DATA_TMS.read() };
                    unsafe { DATA_TCK.write(u32::from(board::JTAG_TCK_PIN)) };
                    val = (val >> 1) | (bit << 28);
                }
            } else {
                for _ in 0..32 {
                    unsafe { DATA_TCK.write(0) };
                    delay_half(loops);
                    let bit = unsafe { DATA_TMS.read() };
                    unsafe { DATA_TCK.write(u32::from(board::JTAG_TCK_PIN)) };
                    val = (val >> 1) | (bit << 28);
                    delay_half(loops);
                }
            }
            let rx_parity = read_bit(loops);

            for _ in 0..turnaround {
                clock_cycle(loops);
            }
            dio_dir_out();

            if rx_parity != parity32(val) {
                ack = ACK_ERROR;
            }
            if let Some(slot) = data {
                *slot = val;
            }
        } else {
            // 4b. Turnaround: Target -> Probe, then write 32-bit word + parity
            for _ in 0..turnaround {
                clock_cycle(loops);
            }
            dio_dir_out();

            let mut val = data.map_or(0, |v| *v);
            let tx_parity = parity32(val);
            if loops == 0 {
                for _ in 0..32 {
                    let dio = if (val & 1) != 0 {
                        u32::from(board::JTAG_TMS_PIN)
                    } else {
                        0
                    };
                    unsafe { DATA_TCK_TMS.write(dio) };
                    nop();
                    nop();
                    unsafe { DATA_TCK_TMS.write(dio | u32::from(board::JTAG_TCK_PIN)) };
                    val >>= 1;
                }
            } else {
                for _ in 0..32 {
                    write_bit(val & 1, loops);
                    val >>= 1;
                }
            }
            write_bit(tx_parity, loops);
        }

        // 5. Append configured idle cycles with SWDIO LOW, then park SWCLK LOW
        for _ in 0..idle_cnt {
            write_bit(0, loops);
        }
        clk_low();
        dio_write(0);
        return ack;
    }

    // Non-OK response (WAIT, FAULT, or protocol error)
    if ack == ACK_WAIT || ack == ACK_FAULT {
        if data_phase && (request & REQ_RNW) != 0 {
            for _ in 0..33 {
                clock_cycle(loops);
            }
        }
        for _ in 0..turnaround {
            clock_cycle(loops);
        }
        dio_dir_out();
        if data_phase && (request & REQ_RNW) == 0 {
            for _ in 0..33 {
                write_bit(0, loops);
            }
        }
        clk_low();
        dio_write(0);
        return ack;
    }

    // Protocol error (e.g. 0x07 no target): clock out 33 dummy cycles and reclaim SWDIO
    for _ in 0..(33 + u32::from(turnaround)) {
        clock_cycle(loops);
    }
    dio_dir_out();
    clk_low();
    dio_write(0);
    ack
}
