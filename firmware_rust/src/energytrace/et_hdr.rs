//! LP-XDS110ET EnergyTrace HDR (`256 kS/s` `ADS127L01` + `SSI1` + `uDMA`) engine.
//!
//! Translated 1:1 from `firmware_src/src/energytrace/et_hdr.c` onto `lib-rust-cm`:
//!   - `SSI1` Master (Mode 1: `CPOL=0`, `CPHA=1`, 8-bit, `15 MHz` SCLK)
//!   - `PB4` (`ADS127L01 nDRDY`) falling-edge hardware DMA trigger -> `uDMA Ch 5`
//!     pushes 4 dummy bytes per sample into `SSI1_DR` (`32 SCLKs = 2.13 us < 3.91 us`)
//!   - `uDMA Ch 24` (`SSI1 RX`) ping-pongs 1024-byte frames directly into two
//!     pre-framed 1030-byte (`0x68`) Bulk 1 IN packet buffers (`1 kHz` ISR rate).

use core::cell::UnsafeCell;
use core::ffi::c_void;
use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

use lib_rust_cm::msp432e4::gpio::{self, AF15, Mode, Pull, Trigger};
use lib_rust_cm::msp432e4::interrupt;
use lib_rust_cm::msp432e4::nvic::{self, Interrupt};
use lib_rust_cm::msp432e4::ssi::{self, Mode as SsiMode, Protocol as SsiProtocol};
use lib_rust_cm::msp432e4::systemcontrol::{self, Periph};
use lib_rust_cm::msp432e4::udma::{self, ControlTable};

use crate::board;
use crate::usb::device as usb_dev;

// EnergyTrace hardware type & capability flags (CMD 0x46 ET_HARDWARE_INFO)
pub const HW_TYPE_HDR: u32 = 2;
pub const HW_CAPS_STD: u8 = 0x07;
pub const HW_CAPS_ALT: u8 = 0x02;

pub const ERR_OK: i32 = 0;
pub const ERR_UNSUPPORTED_MODE: i32 = -640;
pub const ERR_NOT_INITIALIZED: i32 = -644;
pub const ERR_UNSUPPORTED_HW: i32 = -670;
pub const ERR_INVALID_CONFIG: i32 = -671;

// EnergyTrace operating modes (CMD 0x1D mode argument)
pub const MODE_STANDARD: u8 = 0;
pub const MODE_HDR: u8 = 1;
pub const MODE_ALT: u8 = 2;

// Calibration point indices (CMD 0x1E cal_idx argument)
pub const CAL_IDX_ZERO_MA: u16 = 0;
pub const CAL_IDX_40_2_MA: u16 = 1;
pub const CAL_IDX_90_4_MA: u16 = 2;
pub const CAL_IDX_1_5_MA: u16 = 4;
pub const CAL_SAMPLE_CNT: u32 = 5;

// Stream framing constants (Bulk 1 IN 0x87)
pub const STREAM_SYNC_MAGIC: u8 = 0x35;
pub const STREAM_PKT_ANALOG: u8 = 0x68;
pub const STREAM_PKT_HEADER_SZ: usize = 6;
pub const STREAM_SAMPLES_PKT: usize = 256;
pub const STREAM_PAYLOAD_BYTES: usize = STREAM_SAMPLES_PKT * 4; // 1024 B
pub const STREAM_PKT_SIZE: usize = STREAM_PKT_HEADER_SZ + STREAM_PAYLOAD_BYTES; // 1030 B

const SSI_BITRATE_HZ: u32 = 15_000_000;
const CAL_SETTLE_MS: u32 = 30;
const BOOT_ISOLATE_MS: u32 = 300;
const CAL_CACHE_SLOTS: usize = 4;

const GPIOB_IRQ_PRIO: u8 = 1;
const STREAM_IRQ_PRIO: u8 = usb_dev::USB_IRQ_PRIO; // 2 — shared with USB0

const DMA_IDLE: u8 = 0;
const DMA_CALIBRATING: u8 = 1;
const DMA_STREAMING: u8 = 2;

struct EtDmaBuffers {
    control_table: ControlTable,
    tx_dummy: [u8; 2],
    pkt_ping: [u8; STREAM_PKT_SIZE],
    pkt_pong: [u8; STREAM_PKT_SIZE],
}

impl EtDmaBuffers {
    const fn new() -> Self {
        Self {
            control_table: ControlTable::new(),
            tx_dummy: [0; 2],
            pkt_ping: [0; STREAM_PKT_SIZE],
            pkt_pong: [0; STREAM_PKT_SIZE],
        }
    }
}

struct EtSessionState {
    cal_cache: [i32; CAL_CACHE_SLOTS],
    cal_valid: bool,
    hw_initialized: bool,
    session_setup: bool,
    pkt_seq: u8,
    cfg_range: u8,
    cfg_dig_type: u8,
    cfg_sample_freq: u32,
}

impl EtSessionState {
    const fn new() -> Self {
        Self {
            cal_cache: [0; CAL_CACHE_SLOTS],
            cal_valid: false,
            hw_initialized: false,
            session_setup: false,
            pkt_seq: 0,
            cfg_range: 0,
            cfg_dig_type: 0,
            cfg_sample_freq: 48_000,
        }
    }
}

struct DmaBufCell(UnsafeCell<EtDmaBuffers>);
struct SessionCell(UnsafeCell<EtSessionState>);

// SAFETY: `EtDmaBuffers` is partitioned between uDMA hardware and `GPIOB`/`SSI1` ISRs
// (mutated by main only when DMA is stopped); `EtSessionState` is accessed by main
// when stopped and `pkt_seq` exclusively by `SSI1` while streaming.
unsafe impl Sync for DmaBufCell {}
unsafe impl Sync for SessionCell {}

static DMA_BUFS: DmaBufCell = DmaBufCell(UnsafeCell::new(EtDmaBuffers::new()));
static SESSION: SessionCell = SessionCell(UnsafeCell::new(EtSessionState::new()));

static DMA_MODE: AtomicU8 = AtomicU8::new(DMA_IDLE);
static CAL_CAPTURE_DONE: AtomicBool = AtomicBool::new(false);

// ---- Analog Switch & ADC GPIO Helpers -------------------------------------

#[inline]
fn switch_shunt_enable(enable: bool) {
    gpio::write_pins(
        board::ET_SW_PORT_BASE,
        board::ET_BYPASS_PIN,
        if enable { board::ET_BYPASS_PIN } else { 0 },
    );
}

#[inline]
fn switch_calibrate_isolate(isolate_target: bool) {
    gpio::write_pins(
        board::ET_SW_PORT_BASE,
        board::ET_CALIBRATE_PIN,
        if isolate_target {
            board::ET_CALIBRATE_PIN
        } else {
            0
        },
    );
}

#[inline]
fn adc_start_pin_set(high: bool) {
    gpio::write_pins(
        board::ET_SW_PORT_BASE,
        board::ET_ADC_START_PIN,
        if high { board::ET_ADC_START_PIN } else { 0 },
    );
}

#[inline]
fn cal_resistors_all_off() {
    gpio::clear(
        board::ET_SW_PORT_BASE,
        board::ET_CAL0_PIN | board::ET_CAL1_PIN,
    );
    gpio::clear(board::ET_CAL2_PORT_BASE, board::ET_CAL2_PIN);
}

fn cal_select_resistor(cal_idx: u16) {
    cal_resistors_all_off();
    match cal_idx {
        CAL_IDX_40_2_MA => gpio::set(board::ET_SW_PORT_BASE, board::ET_CAL0_PIN),
        CAL_IDX_90_4_MA => gpio::set(board::ET_SW_PORT_BASE, board::ET_CAL1_PIN),
        CAL_IDX_1_5_MA => gpio::set(board::ET_CAL2_PORT_BASE, board::ET_CAL2_PIN),
        _ => {}
    }
}

fn adc_reset_pulse() {
    gpio::clear(board::ET_RESET_PORT, board::ET_ADC_NRESET_PIN);
    board::delay_us(200);
    gpio::set(board::ET_RESET_PORT, board::ET_ADC_NRESET_PIN);
    board::delay_ms(2);
}

fn ssi1_drain_rx_fifo() {
    while ssi::data_get_nonblocking(board::ET_SSI_BASE).is_some() {}
}

#[inline(always)]
fn ssi1_dr_ptr() -> *mut c_void {
    ssi::dr(board::ET_SSI_BASE).addr() as *mut c_void
}

// ---- uDMA Ping-Pong Setup & Teardown --------------------------------------

fn dma_configure_rx() {
    udma::channel_assign(udma::CH24_SSI1RX);
    udma::channel_attr_enable(udma::CH24_SSI1RX, udma::ATTR_HIGH_PRIORITY);
    udma::channel_attr_disable(
        udma::CH24_SSI1RX,
        udma::ATTR_USEBURST | udma::ATTR_ALTSELECT | udma::ATTR_REQMASK,
    );

    let rx_ctrl = udma::SIZE_8 | udma::SRC_INC_NONE | udma::DST_INC_8 | udma::ARB_4;
    unsafe {
        let bufs = &mut *DMA_BUFS.0.get();
        let ping_dst = bufs.pkt_ping[STREAM_PKT_HEADER_SZ..]
            .as_mut_ptr()
            .cast::<c_void>();
        let pong_dst = bufs.pkt_pong[STREAM_PKT_HEADER_SZ..]
            .as_mut_ptr()
            .cast::<c_void>();

        udma::channel_control_set(udma::CH24_SSI1RX | udma::PRI_SELECT, rx_ctrl);
        udma::channel_control_set(udma::CH24_SSI1RX | udma::ALT_SELECT, rx_ctrl);

        udma::channel_transfer_set(
            udma::CH24_SSI1RX | udma::PRI_SELECT,
            udma::MODE_PINGPONG,
            ssi1_dr_ptr(),
            ping_dst,
            STREAM_PAYLOAD_BYTES as u32,
        );
        udma::channel_transfer_set(
            udma::CH24_SSI1RX | udma::ALT_SELECT,
            udma::MODE_PINGPONG,
            ssi1_dr_ptr(),
            pong_dst,
            STREAM_PAYLOAD_BYTES as u32,
        );
    }

    ssi::enable_dma(board::ET_SSI_BASE, ssi::DMACTL_RXDMAE);
    ssi::clear_interrupt_flags(board::ET_SSI_BASE, ssi::INT_DMARX);
    ssi::enable_interrupts(board::ET_SSI_BASE, ssi::INT_DMARX);
    udma::channel_enable(udma::CH24_SSI1RX);
}

fn dma_configure_tx_trigger() {
    udma::channel_assign(udma::CH5_GPIOB);
    udma::channel_attr_enable(
        udma::CH5_GPIOB,
        udma::ATTR_USEBURST | udma::ATTR_HIGH_PRIORITY,
    );
    udma::channel_attr_disable(udma::CH5_GPIOB, udma::ATTR_ALTSELECT | udma::ATTR_REQMASK);

    let tx_ctrl = udma::SIZE_8 | udma::SRC_INC_NONE | udma::DST_INC_NONE | udma::ARB_4;
    unsafe {
        let bufs = &mut *DMA_BUFS.0.get();
        let dummy0 = (&raw mut bufs.tx_dummy[0]).cast::<c_void>();
        let dummy1 = (&raw mut bufs.tx_dummy[1]).cast::<c_void>();

        udma::channel_control_set(udma::CH5_GPIOB | udma::PRI_SELECT, tx_ctrl);
        udma::channel_control_set(udma::CH5_GPIOB | udma::ALT_SELECT, tx_ctrl);

        udma::channel_transfer_set(
            udma::CH5_GPIOB | udma::PRI_SELECT,
            udma::MODE_PINGPONG,
            dummy0,
            ssi1_dr_ptr(),
            STREAM_PAYLOAD_BYTES as u32,
        );
        udma::channel_transfer_set(
            udma::CH5_GPIOB | udma::ALT_SELECT,
            udma::MODE_PINGPONG,
            dummy1,
            ssi1_dr_ptr(),
            STREAM_PAYLOAD_BYTES as u32,
        );
    }

    ssi::enable_dma(board::ET_SSI_BASE, ssi::DMACTL_TXDMAE);
    udma::channel_enable(udma::CH5_GPIOB);
    gpio::enable_dma_trigger(board::ET_DRDY_PORT_BASE, board::ET_DRDY_PIN);
}

fn ssi1_reset_and_config() {
    systemcontrol::periph_reset_pulse(board::ET_SSI_PERIPH);
    while !systemcontrol::periph_is_ready(board::ET_SSI_PERIPH) {}
    ssi::disable(board::ET_SSI_BASE);
    ssi::set_clock_source(board::ET_SSI_BASE, ssi::CC_CS_SYSCLK);
    ssi::config(
        board::ET_SSI_BASE,
        board::get_sys_clock_hz(),
        SsiProtocol::MotoMode1,
        SsiMode::Master,
        SSI_BITRATE_HZ,
        8,
    );
}

fn dma_stop_all() {
    adc_start_pin_set(false);

    nvic::disable_irq(Interrupt::GPIOB);
    nvic::disable_irq(Interrupt::SSI1);

    gpio::disable_dma_interrupt(board::ET_DRDY_PORT_BASE);
    gpio::disable_dma_trigger(board::ET_DRDY_PORT_BASE, board::ET_DRDY_PIN);
    gpio::clear_dma_interrupt_flag(board::ET_DRDY_PORT_BASE);
    gpio::clear_interrupt_flag(board::ET_DRDY_PORT_BASE, board::ET_DRDY_PIN);

    udma::channel_disable(udma::CH5_GPIOB);

    // Let any in-flight 4-byte SSI1 burst finish (<= 3 us) so neither the
    // SSI1 TX FIFO nor the ADS127L01 shift register stops mid-frame.
    let mut guard = 10_000u32;
    while ssi::is_busy(board::ET_SSI_BASE) && guard > 0 {
        guard -= 1;
    }

    udma::channel_disable(udma::CH24_SSI1RX);

    ssi::disable_interrupts(board::ET_SSI_BASE, ssi::INT_DMARX);
    ssi::clear_interrupt_flags(board::ET_SSI_BASE, ssi::INT_DMARX);
    ssi::disable_dma(board::ET_SSI_BASE, ssi::DMACTL_RXDMAE | ssi::DMACTL_TXDMAE);
    ssi::disable(board::ET_SSI_BASE);

    ssi1_drain_rx_fifo();

    // Allow any in-progress ADS127L01 conversion to finish asserting nDRDY
    // before clearing edge latches for the next capture.
    board::delay_us(30);
    gpio::clear_interrupt_flag(board::ET_DRDY_PORT_BASE, board::ET_DRDY_PIN);

    DMA_MODE.store(DMA_IDLE, Ordering::Release);
}

fn dma_start_capture(mode: u8) {
    dma_stop_all();
    // Hardware-reset SSI1 so TX/RX FIFOs and shift register are guaranteed
    // empty (prevents 1..3 leftover dummy bytes shifting 4-byte ADC frames).
    ssi1_reset_and_config();

    gpio::clear_interrupt_flag(board::ET_DRDY_PORT_BASE, board::ET_DRDY_PIN);
    gpio::clear_dma_interrupt_flag(board::ET_DRDY_PORT_BASE);

    CAL_CAPTURE_DONE.store(false, Ordering::Release);
    DMA_MODE.store(mode, Ordering::Release);

    dma_configure_rx();
    dma_configure_tx_trigger();

    gpio::clear_dma_interrupt_flag(board::ET_DRDY_PORT_BASE);
    gpio::enable_dma_interrupt(board::ET_DRDY_PORT_BASE);

    nvic::clear_pending_irq(Interrupt::GPIOB);
    nvic::clear_pending_irq(Interrupt::SSI1);
    unsafe {
        nvic::enable_irq(Interrupt::SSI1);
        nvic::enable_irq(Interrupt::GPIOB);
    }

    ssi::enable(board::ET_SSI_BASE);
    adc_start_pin_set(true);
}

// ---- Hardware Interrupt Handlers ------------------------------------------

#[interrupt]
fn GPIOB() {
    gpio::clear_dma_interrupt_flag(board::ET_DRDY_PORT_BASE);

    if DMA_MODE.load(Ordering::Acquire) != DMA_STREAMING {
        return;
    }

    unsafe {
        let bufs = &mut *DMA_BUFS.0.get();
        if udma::channel_mode_get(udma::CH5_GPIOB | udma::PRI_SELECT) == udma::MODE_STOP {
            udma::channel_transfer_set(
                udma::CH5_GPIOB | udma::PRI_SELECT,
                udma::MODE_PINGPONG,
                (&raw mut bufs.tx_dummy[0]).cast::<c_void>(),
                ssi1_dr_ptr(),
                STREAM_PAYLOAD_BYTES as u32,
            );
        }
        if udma::channel_mode_get(udma::CH5_GPIOB | udma::ALT_SELECT) == udma::MODE_STOP {
            udma::channel_transfer_set(
                udma::CH5_GPIOB | udma::ALT_SELECT,
                udma::MODE_PINGPONG,
                (&raw mut bufs.tx_dummy[1]).cast::<c_void>(),
                ssi1_dr_ptr(),
                STREAM_PAYLOAD_BYTES as u32,
            );
        }
    }

    udma::channel_enable(udma::CH5_GPIOB);
}

#[interrupt]
fn SSI1() {
    let status = ssi::get_interrupt_status(board::ET_SSI_BASE, true);
    ssi::clear_interrupt_flags(board::ET_SSI_BASE, status);

    let mode = DMA_MODE.load(Ordering::Acquire);
    if mode == DMA_CALIBRATING {
        if unsafe { udma::channel_mode_get(udma::CH24_SSI1RX | udma::ALT_SELECT) }
            == udma::MODE_STOP
        {
            CAL_CAPTURE_DONE.store(true, Ordering::Release);
        }
        return;
    }

    if mode != DMA_STREAMING {
        return;
    }

    unsafe {
        let bufs = &mut *DMA_BUFS.0.get();
        let sess = &mut *SESSION.0.get();

        if udma::channel_mode_get(udma::CH24_SSI1RX | udma::PRI_SELECT) == udma::MODE_STOP {
            if usb_dev::data_tx_space() >= STREAM_PKT_SIZE {
                let _ = usb_dev::data_tx_write(&bufs.pkt_ping);
            }
            bufs.pkt_ping[1] = sess.pkt_seq;
            sess.pkt_seq = sess.pkt_seq.wrapping_add(1);
            udma::channel_transfer_set(
                udma::CH24_SSI1RX | udma::PRI_SELECT,
                udma::MODE_PINGPONG,
                ssi1_dr_ptr(),
                bufs.pkt_ping[STREAM_PKT_HEADER_SZ..]
                    .as_mut_ptr()
                    .cast::<c_void>(),
                STREAM_PAYLOAD_BYTES as u32,
            );
        }

        if udma::channel_mode_get(udma::CH24_SSI1RX | udma::ALT_SELECT) == udma::MODE_STOP {
            if usb_dev::data_tx_space() >= STREAM_PKT_SIZE {
                let _ = usb_dev::data_tx_write(&bufs.pkt_pong);
            }
            bufs.pkt_pong[1] = sess.pkt_seq;
            sess.pkt_seq = sess.pkt_seq.wrapping_add(1);
            udma::channel_transfer_set(
                udma::CH24_SSI1RX | udma::ALT_SELECT,
                udma::MODE_PINGPONG,
                ssi1_dr_ptr(),
                bufs.pkt_pong[STREAM_PKT_HEADER_SZ..]
                    .as_mut_ptr()
                    .cast::<c_void>(),
                STREAM_PAYLOAD_BYTES as u32,
            );
        }
    }

    udma::channel_enable(udma::CH24_SSI1RX);
}

// ---- Calibration Measurement Helpers --------------------------------------

#[inline]
fn decode_signed24_be(sample: &[u8]) -> i32 {
    let raw = (u32::from(sample[0]) << 16) | (u32::from(sample[1]) << 8) | u32::from(sample[2]);
    if raw >= 0x0080_0000 {
        (raw.wrapping_sub(0x0100_0000)) as i32
    } else {
        raw as i32
    }
}

fn measure_cal_point(cal_idx: u16) -> i32 {
    cal_select_resistor(cal_idx);
    board::delay_ms(CAL_SETTLE_MS);

    let mut total_sum: i32 = 0;

    for _ in 0..CAL_SAMPLE_CNT {
        dma_start_capture(DMA_CALIBRATING);

        let start_ms = board::get_uptime_ms();
        while !CAL_CAPTURE_DONE.load(Ordering::Acquire) {
            if board::get_uptime_ms().wrapping_sub(start_ms) >= 50 {
                break;
            }
            cortex_m::asm::wfi();
        }

        dma_stop_all();

        // Discard first 256 samples (ping); average second 256 samples (pong)
        let bufs = unsafe { &*DMA_BUFS.0.get() };
        let samples = &bufs.pkt_pong[STREAM_PKT_HEADER_SZ..];
        let mut burst_sum: i32 = 0;
        for i in 0..STREAM_SAMPLES_PKT {
            burst_sum = burst_sum.wrapping_add(decode_signed24_be(&samples[i * 4..i * 4 + 3]));
        }
        total_sum = total_sum.wrapping_add(burst_sum / (STREAM_SAMPLES_PKT as i32));
    }

    cal_resistors_all_off();
    total_sum
}

#[inline]
fn cal_idx_to_slot(cal_idx: u16) -> Option<usize> {
    match cal_idx {
        CAL_IDX_ZERO_MA => Some(0),
        CAL_IDX_40_2_MA => Some(1),
        CAL_IDX_90_4_MA => Some(2),
        CAL_IDX_1_5_MA => Some(3),
        _ => None,
    }
}

fn init_packet_headers() {
    let payload_lo = (STREAM_PAYLOAD_BYTES & 0xFF) as u8;
    let payload_hi = ((STREAM_PAYLOAD_BYTES >> 8) & 0xFF) as u8;

    unsafe {
        let bufs = &mut *DMA_BUFS.0.get();
        let sess = &mut *SESSION.0.get();

        bufs.pkt_ping[0] = STREAM_PKT_ANALOG;
        bufs.pkt_ping[1] = sess.pkt_seq;
        sess.pkt_seq = sess.pkt_seq.wrapping_add(1);
        bufs.pkt_ping[2] = payload_lo;
        bufs.pkt_ping[3] = payload_hi;
        bufs.pkt_ping[4] = 0;
        bufs.pkt_ping[5] = 0;

        bufs.pkt_pong[0] = STREAM_PKT_ANALOG;
        bufs.pkt_pong[1] = sess.pkt_seq;
        sess.pkt_seq = sess.pkt_seq.wrapping_add(1);
        bufs.pkt_pong[2] = payload_lo;
        bufs.pkt_pong[3] = payload_hi;
        bufs.pkt_pong[4] = 0;
        bufs.pkt_pong[5] = 0;
    }
}

// ---- Public API -----------------------------------------------------------

/// Initializes uDMA, `SSI1`, `PB4` `nDRDY` DMA trigger, and resets `ADS127L01`.
pub fn init() {
    systemcontrol::periph_enable_and_wait(Periph::Dma);
    udma::enable();
    unsafe {
        let table_ptr = (*DMA_BUFS.0.get()).control_table.entries.as_mut_ptr();
        udma::set_control_base(table_ptr);
    }

    systemcontrol::periph_enable_and_wait(board::ET_SSI_PERIPH);

    gpio::mode_setup(
        board::ET_SCLK_PORT_BASE,
        Mode::Af,
        Pull::None,
        board::ET_SCLK_PIN,
    );
    gpio::set_af(board::ET_SCLK_PORT_BASE, AF15, board::ET_SCLK_PIN);

    let data_pins = board::ET_DIN_PIN | board::ET_DOUT_PIN;
    gpio::mode_setup(board::ET_DATA_PORT_BASE, Mode::Af, Pull::None, data_pins);
    gpio::set_af(board::ET_DATA_PORT_BASE, AF15, data_pins);

    // PB4 (ADS127L01 nDRDY) falling-edge GPIO DMA trigger input
    gpio::mode_setup(
        board::ET_DRDY_PORT_BASE,
        Mode::Input,
        Pull::Down,
        board::ET_DRDY_PIN,
    );
    gpio::configure_trigger(
        board::ET_DRDY_PORT_BASE,
        Trigger::EdgeFall,
        board::ET_DRDY_PIN,
    );

    ssi1_reset_and_config();

    unsafe {
        nvic::set_priority(Interrupt::GPIOB, board::nvic_prio(GPIOB_IRQ_PRIO));
        nvic::set_priority(Interrupt::SSI1, board::nvic_prio(STREAM_IRQ_PRIO));
        nvic::set_priority(Interrupt::USB0, board::nvic_prio(STREAM_IRQ_PRIO));
    }

    adc_reset_pulse();
    unsafe {
        let sess = &mut *SESSION.0.get();
        sess.cfg_sample_freq = 48_000;
        sess.hw_initialized = true;
    }
}

/// Runs one-shot boot-time calibration across indices `0, 1, 2, 4` and caches sums.
pub fn boot_calibrate() {
    let initialized = unsafe { (*SESSION.0.get()).hw_initialized };
    if !initialized {
        init();
    }

    if board::get_hw_version() != board::HW_VERSION_LP_XDS110ET {
        unsafe { (*SESSION.0.get()).cal_valid = false };
        return;
    }

    board::srst_set(true);
    switch_calibrate_isolate(true);
    board::delay_ms(BOOT_ISOLATE_MS);

    switch_shunt_enable(true);
    adc_reset_pulse();

    let c0 = measure_cal_point(CAL_IDX_ZERO_MA);
    let c1 = measure_cal_point(CAL_IDX_40_2_MA);
    let c2 = measure_cal_point(CAL_IDX_90_4_MA);
    let c3 = measure_cal_point(CAL_IDX_1_5_MA);

    unsafe {
        let sess = &mut *SESSION.0.get();
        sess.cal_cache = [c0, c1, c2, c3];
        sess.cal_valid = true;
    }

    switch_shunt_enable(false);
    switch_calibrate_isolate(false);
    board::delay_ms(BOOT_ISOLATE_MS);
    board::srst_set(false);
}

/// Queries EnergyTrace hardware info for `CMD 0x46`.
pub fn get_hw_info() -> (i32, u32, u8) {
    if board::get_hw_version() != board::HW_VERSION_LP_XDS110ET {
        return (ERR_UNSUPPORTED_HW, 0, 0);
    }

    let cfg = board::read_config_word();
    if cfg == board::CONFIG_DRAG_DROP {
        return (ERR_INVALID_CONFIG, 0, 0);
    }

    let caps = if cfg == board::CONFIG_CMSIS_DAP_V2 {
        HW_CAPS_ALT
    } else {
        HW_CAPS_STD
    };
    (ERR_OK, HW_TYPE_HDR, caps)
}

pub fn set_range(range: u8) -> i32 {
    unsafe { (*SESSION.0.get()).cfg_range = range };
    ERR_OK
}

pub fn set_dig(dig_type: u8) -> i32 {
    unsafe { (*SESSION.0.get()).cfg_dig_type = dig_type };
    ERR_OK
}

pub fn setup(mode: u8, _dig_en: u8, sample_freq: u32, _trigger_mode: u8) -> i32 {
    if board::get_hw_version() != board::HW_VERSION_LP_XDS110ET || mode != MODE_HDR {
        return ERR_UNSUPPORTED_MODE;
    }

    if !unsafe { (*SESSION.0.get()).hw_initialized } {
        init();
    }

    dma_stop_all();
    adc_reset_pulse();
    switch_shunt_enable(true);

    unsafe {
        let sess = &mut *SESSION.0.get();
        sess.cfg_sample_freq = sample_freq;
        sess.pkt_seq = 0;
        sess.session_setup = true;
    }

    usb_dev::data_tx_flush();
    ERR_OK
}

pub fn get_calibration(cal_idx: u16) -> (i32, i32, u32) {
    let sess = unsafe { &*SESSION.0.get() };
    if !sess.session_setup {
        return (ERR_NOT_INITIALIZED, 0, 0);
    }

    match cal_idx_to_slot(cal_idx) {
        Some(slot) if sess.cal_valid => (ERR_OK, sess.cal_cache[slot], CAL_SAMPLE_CNT),
        _ => (ERR_OK, 0, 0),
    }
}

pub fn start() -> i32 {
    let sample_freq = unsafe {
        let sess = &*SESSION.0.get();
        if !sess.session_setup {
            return ERR_NOT_INITIALIZED;
        }
        sess.cfg_sample_freq
    };

    // Send 3-byte EnergyTrace sync header: [0x35, sample_freq_lo, sample_freq_hi]
    let sync_hdr = [
        STREAM_SYNC_MAGIC,
        (sample_freq & 0xFF) as u8,
        ((sample_freq >> 8) & 0xFF) as u8,
    ];
    let _ = usb_dev::data_tx_write(&sync_hdr);

    init_packet_headers();
    dma_start_capture(DMA_STREAMING);
    ERR_OK
}

pub fn stop() -> i32 {
    if !unsafe { (*SESSION.0.get()).session_setup } {
        return ERR_NOT_INITIALIZED;
    }
    dma_stop_all();
    ERR_OK
}

pub fn cleanup() -> i32 {
    let sess = unsafe { &mut *SESSION.0.get() };
    if !sess.session_setup {
        return ERR_NOT_INITIALIZED;
    }
    dma_stop_all();
    switch_shunt_enable(false);
    sess.session_setup = false;
    ERR_OK
}

#[inline]
pub fn is_running() -> bool {
    DMA_MODE.load(Ordering::Acquire) == DMA_STREAMING
}
