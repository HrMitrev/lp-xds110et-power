//! LP-XDS110ET USB CDC ACM <-> `UART0` / `UART7` hardware bridge.
//!
//!   - `UART0` (`PA0 = XDS_RX`, `PA1 = XDS_TX`) <-> `CDC0` (App UART, full-duplex)
//!   - `UART7` (`PC4 = XDS_SWO`, RX-only)       <-> `CDC1` (Aux/SWO UART)
//!
//! `UART0` and `UART7` ISRs run at priority 1 (above `SSI1`/`USB0` = 2) and
//! touch only local lock-free `RingBuf` instances (`< 1 us`).

use cortex_m::register::basepri;
use lib_rust_cm::msp432e4::gpio::{self, AF1, Mode, Pull};
use lib_rust_cm::msp432e4::interrupt;
use lib_rust_cm::msp432e4::nvic::{self, Interrupt};
use lib_rust_cm::msp432e4::systemcontrol;
use lib_rust_cm::msp432e4::uart::{self, Parity, RxFifoLevel, TxFifoLevel};

use crate::bmp::mode as bmp_mode;
use crate::board;
use crate::ringbuf::RingBuf;
use crate::usb::device::{
    self as usb_dev, CDC_PORT_APP, CDC_PORT_AUX, CDC_PORT_COUNT, CdcLineCoding,
};

const RX_RING_SIZE: usize = 2048;
const TX_RING_SIZE: usize = 512;
const PUMP_CHUNK: usize = 256;

const DEFAULT_BAUD: u32 = 115_200;
const MIN_BAUD: u32 = 300;
const MAX_BAUD: u32 = 12_000_000;

/// Priority 1 (above `SSI1`/`USB0` = 2).
const UART_IRQ_PRIO: u8 = 1;

const UART_BASES: [usize; CDC_PORT_COUNT] = [board::APP_UART_BASE, board::AUX_UART_BASE];
const UART_IRQS: [Interrupt; CDC_PORT_COUNT] = [Interrupt::UART0, Interrupt::UART7];

static RX_RINGS: [RingBuf<RX_RING_SIZE>; CDC_PORT_COUNT] = [RingBuf::new(), RingBuf::new()];
static TX0_RING: RingBuf<TX_RING_SIZE> = RingBuf::new();

struct UartCritGuard(u8);

impl Drop for UartCritGuard {
    #[inline(always)]
    fn drop(&mut self) {
        unsafe { basepri::write(self.0) };
    }
}

#[inline(always)]
fn uart_crit<R>(f: impl FnOnce() -> R) -> R {
    let prev = basepri::read();
    let mask = board::nvic_prio(UART_IRQ_PRIO);
    if prev == 0 || mask < prev {
        unsafe { basepri::write(mask) };
    }
    let _guard = UartCritGuard(prev);
    f()
}

fn coding_to_parity(parity: u8) -> Parity {
    match parity {
        1 => Parity::Odd,
        2 => Parity::Even,
        3 => Parity::One,
        4 => Parity::Zero,
        _ => Parity::None,
    }
}

fn clamp_baud(baud: u32) -> u32 {
    if baud == 0 {
        DEFAULT_BAUD
    } else {
        baud.clamp(MIN_BAUD, MAX_BAUD)
    }
}

fn uart0_tx_fill_fifo() {
    while !uart::is_tx_fifo_full(board::APP_UART_BASE) {
        let Some(ch) = TX0_RING.pop_byte() else {
            break;
        };
        uart::send(board::APP_UART_BASE, ch);
    }
}

fn apply_line_coding(port: usize, coding: &CdcLineCoding) {
    if port >= CDC_PORT_COUNT {
        return;
    }

    let base = UART_BASES[port];
    let irqn = UART_IRQS[port];
    let baud = clamp_baud(coding.baud_rate);
    let databits = if (5..=8).contains(&coding.data_bits) {
        coding.data_bits
    } else {
        8
    };
    let stopbits = if coding.stop_bits == 2 { 2 } else { 1 };
    let parity = coding_to_parity(coding.parity);

    nvic::disable_irq(irqn);

    uart::config(
        base,
        board::get_sys_clock_hz(),
        baud,
        databits,
        stopbits,
        parity,
    );
    uart::set_fifo_trigger_levels(base, RxFifoLevel::Fifo2_8, TxFifoLevel::Fifo2_8);
    uart::set_tx_int_eot(base, false);
    uart::clear_rx_errors(base);
    uart::clear_interrupt_flags(base, uart::INT_RX | uart::INT_RT | uart::INT_TX);
    uart::enable_interrupts(base, uart::INT_RX | uart::INT_RT);

    if port == CDC_PORT_APP {
        uart0_tx_fill_fifo();
        if TX0_RING.used() > 0 {
            uart::enable_interrupts(base, uart::INT_TX);
        }
    }

    unsafe { nvic::enable_irq(irqn) };
}

#[inline]
fn rx_drain_isr(base: usize, ring: &RingBuf<RX_RING_SIZE>) {
    while !uart::is_rx_fifo_empty(base) {
        let _ = ring.push_byte(uart::recv(base));
    }
    if uart::get_rx_errors(base) != 0 {
        uart::clear_rx_errors(base);
    }
}

#[interrupt]
fn UART0() {
    let status = uart::get_interrupt_status(board::APP_UART_BASE, true);
    uart::clear_interrupt_flags(board::APP_UART_BASE, status);

    if (status & (uart::INT_RX | uart::INT_RT)) != 0 {
        rx_drain_isr(board::APP_UART_BASE, &RX_RINGS[CDC_PORT_APP]);
    }
    if (status & uart::INT_TX) != 0 {
        uart0_tx_fill_fifo();
        if TX0_RING.used() == 0 {
            uart::disable_interrupts(board::APP_UART_BASE, uart::INT_TX);
        }
    }
}

#[interrupt]
fn UART7() {
    let status = uart::get_interrupt_status(board::AUX_UART_BASE, true);
    uart::clear_interrupt_flags(board::AUX_UART_BASE, status);

    if (status & (uart::INT_RX | uart::INT_RT)) != 0 {
        rx_drain_isr(board::AUX_UART_BASE, &RX_RINGS[CDC_PORT_AUX]);
    }
}

/// Initializes `UART0` (`CDC0`) and `UART7` RX-only (`CDC1`) and enables priority-1 ISRs.
pub fn init() {
    RX_RINGS[0].reset();
    RX_RINGS[1].reset();
    TX0_RING.reset();

    systemcontrol::periph_reset_pulse(board::APP_UART_PERIPH);
    systemcontrol::periph_enable_and_wait(board::APP_UART_PERIPH);

    systemcontrol::periph_reset_pulse(board::AUX_UART_PERIPH);
    systemcontrol::periph_enable_and_wait(board::AUX_UART_PERIPH);

    // UART0: PA0 (U0RX, pull-up) + PA1 (U0TX)
    gpio::mode_setup(
        board::APP_UART_PORT_BASE,
        Mode::Af,
        Pull::Up,
        board::APP_UART_RX_PIN,
    );
    gpio::mode_setup(
        board::APP_UART_PORT_BASE,
        Mode::Af,
        Pull::None,
        board::APP_UART_TX_PIN,
    );
    gpio::set_af(
        board::APP_UART_PORT_BASE,
        AF1,
        board::APP_UART_RX_PIN | board::APP_UART_TX_PIN,
    );

    // UART7: PC4 (U7RX only; PC5 is XDS_TMS_DIR and must not be touched)
    gpio::mode_setup(
        board::AUX_UART_PORT_BASE,
        Mode::Af,
        Pull::Up,
        board::AUX_UART_RX_PIN,
    );
    gpio::set_af(board::AUX_UART_PORT_BASE, AF1, board::AUX_UART_RX_PIN);

    uart::set_clock_source(board::APP_UART_BASE, uart::CC_CS_SYSCLK);
    uart::set_clock_source(board::AUX_UART_BASE, uart::CC_CS_SYSCLK);

    unsafe {
        nvic::set_priority(Interrupt::UART0, board::nvic_prio(UART_IRQ_PRIO));
        nvic::set_priority(Interrupt::UART7, board::nvic_prio(UART_IRQ_PRIO));
    }
    nvic::clear_pending_irq(Interrupt::UART0);
    nvic::clear_pending_irq(Interrupt::UART7);

    for port in 0..CDC_PORT_COUNT {
        let coding = usb_dev::cdc_get_line_coding(port);
        apply_line_coding(port, &coding);
    }
}

/// Non-blocking super-loop poll bridging USB CDC <-> hardware UART rings.
pub fn poll() -> bool {
    let mut did_work = false;
    let mut chunk_buf = [0u8; PUMP_CHUNK];

    let bmp_active = bmp_mode::is_active();
    let rtt_active = bmp_mode::rtt_is_active();
    let port_start = usize::from(rtt_active);
    let port_limit = if bmp_active { 1 } else { CDC_PORT_COUNT };

    // 1. Apply pending SET_LINE_CODING changes
    for port in port_start..port_limit {
        if let Some(coding) = usb_dev::cdc_take_line_coding(port) {
            apply_line_coding(port, &coding);
            did_work = true;
        }
    }

    if !usb_dev::is_configured() {
        RX_RINGS[CDC_PORT_APP].discard_all();
        RX_RINGS[CDC_PORT_AUX].discard_all();
        return did_work;
    }

    if rtt_active {
        RX_RINGS[CDC_PORT_APP].discard_all();
    }
    if bmp_active {
        RX_RINGS[CDC_PORT_AUX].discard_all();
    }

    // 2. Forward UART RX rings -> USB CDC IN
    for (port, ring) in RX_RINGS
        .iter()
        .enumerate()
        .take(port_limit)
        .skip(port_start)
    {
        let rx_avail = ring.used();
        if rx_avail == 0 {
            continue;
        }
        let usb_space = usb_dev::cdc_tx_space(port);
        if usb_space == 0 {
            continue;
        }
        let to_send = rx_avail.min(usb_space).min(chunk_buf.len());
        let got = ring.pop(&mut chunk_buf[..to_send]);
        if got > 0 {
            let _ = usb_dev::cdc_tx_write(port, &chunk_buf[..got]);
            did_work = true;
        }
    }

    // 3. Forward USB CDC0 OUT -> UART0 TX ring
    if !rtt_active {
        let cdc0_avail = usb_dev::cdc_rx_available(CDC_PORT_APP);
        let tx_space = TX0_RING.free();
        if cdc0_avail > 0 && tx_space > 0 {
            let to_tx = cdc0_avail.min(tx_space).min(chunk_buf.len());
            let got = usb_dev::cdc_rx_read(CDC_PORT_APP, &mut chunk_buf[..to_tx]);
            if got > 0 {
                let _ = TX0_RING.push(&chunk_buf[..got]);
                uart_crit(|| {
                    uart0_tx_fill_fifo();
                    if TX0_RING.used() > 0 {
                        uart::enable_interrupts(board::APP_UART_BASE, uart::INT_TX);
                    }
                });
                did_work = true;
            }
        }
    }

    // 4. Without BMP auto-detect, drain & discard CDC1 OUT (UART7 is RX-only)
    #[cfg(not(feature = "bmp"))]
    if !bmp_active {
        let cdc1_avail = usb_dev::cdc_rx_available(CDC_PORT_AUX);
        if cdc1_avail > 0 {
            let to_drop = cdc1_avail.min(chunk_buf.len());
            let _ = usb_dev::cdc_rx_read(CDC_PORT_AUX, &mut chunk_buf[..to_drop]);
            did_work = true;
        }
    }

    did_work
}
