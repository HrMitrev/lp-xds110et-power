//! MSP432E401Y `USB0` High-Speed (`USB3300-EZK` ULPI) device stack.
//!
//! Translated 1:1 from `firmware_src/src/usb/usb_device.c` onto `lib-rust-cm`:
//!   - `USB3300-EZK` ULPI pin mux, external 60 MHz clock, and HS PHY setup
//!   - USB 2.1 EP0 control transfer state machine (Standard, CDC ACM, MS OS 2.0)
//!   - Bulk 0 (`OUT 0x02` / `IN 0x83`): XDS110 command ring buffers
//!   - Bulk 1 (`OUT 0x06` / `IN 0x87`): 64 KiB EnergyTrace streaming ring buffer
//!   - CDC 0 (`OUT 0x01` / `IN 0x82` / `INT 0x81`): App UART / RTT
//!   - CDC 1 (`OUT 0x04` / `IN 0x85` / `INT 0x84`): Aux/SWO UART / BMP GDB
//!   - CMSIS-DAP v2 WinUSB Bulk (`OUT 0x05` / `IN 0x86`): 4-deep 512 B queues

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicU16, Ordering};

use cortex_m::register::basepri;
use lib_rust_cm::msp432e4::gpio::{
    self, AF14, DriveStrength, GPIO0, GPIO1, GPIO6, GPIO7, GPIOB, GPIOL, Mode, OutputType, Pull,
    SlewCtl,
};
use lib_rust_cm::msp432e4::interrupt;
use lib_rust_cm::msp432e4::nvic::{self, Interrupt};
use lib_rust_cm::msp432e4::systemcontrol::{self, Periph};
use lib_rust_cm::msp432e4::usb::{self, ClockSource, EpDir, EpType};

use crate::board;
use crate::ringbuf::RingBuf;
use crate::usb::descriptors::{
    self, BULK_MPS_FS, BULK_MPS_HS, CDC_INT_MPS, CONFIG_VALUE, EP0_MPS, IF_CDC0_CTRL, IF_CDC0_DATA,
    IF_CDC1_CTRL, IF_CDC1_DATA, MS_OS_20_DESC_INDEX, MS_OS_20_VENDOR_CODE,
};

// Ring buffer sizes (powers of two)
pub const CMD_RX_BUF_SIZE: usize = 8192;
pub const CMD_TX_BUF_SIZE: usize = 8192;
pub const DATA_RX_BUF_SIZE: usize = 2048;
pub const DATA_TX_BUF_SIZE: usize = 65536;
pub const CDC_RX_BUF_SIZE: usize = 4096;
pub const CDC_TX_BUF_SIZE: usize = 8192;

// CMSIS-DAP v2 WinUSB Bulk variable-length packet queue parameters
pub const DAP_MAX_PKT_SIZE: usize = 512;
pub const DAP_QUEUE_DEPTH: usize = 4;

// CDC port indices
pub const CDC_PORT_APP: usize = 0;
pub const CDC_PORT_AUX: usize = 1;
pub const CDC_PORT_COUNT: usize = 2;

/// Shared NVIC priority for `USB0` and EnergyTrace `SSI1`.
pub const USB_IRQ_PRIO: u8 = 2;

// Standard USB setup request codes
const REQ_GET_STATUS: u8 = 0x00;
const REQ_CLEAR_FEATURE: u8 = 0x01;
const REQ_SET_FEATURE: u8 = 0x03;
const REQ_SET_ADDRESS: u8 = 0x05;
const REQ_GET_DESCRIPTOR: u8 = 0x06;
const REQ_GET_CONFIGURATION: u8 = 0x08;
const REQ_SET_CONFIGURATION: u8 = 0x09;
const REQ_GET_INTERFACE: u8 = 0x0A;
const REQ_SET_INTERFACE: u8 = 0x0B;

// Request type bitfields
const REQ_TYPE_MASK: u8 = 0x60;
const REQ_TYPE_STANDARD: u8 = 0x00;
const REQ_TYPE_CLASS: u8 = 0x20;
const REQ_TYPE_VENDOR: u8 = 0x40;
const REQ_DIR_IN_MASK: u8 = 0x80;
const REQ_RECIPIENT_MASK: u8 = 0x1F;
const REQ_RECIPIENT_EP: u8 = 0x02;

// CDC ACM class requests
const CDC_SET_LINE_CODING: u8 = 0x20;
const CDC_GET_LINE_CODING: u8 = 0x21;
const CDC_SET_CONTROL_LINE_STATE: u8 = 0x22;
const CDC_SEND_BREAK: u8 = 0x23;
const CDC_LINE_CODING_LEN: usize = 7;

// USB3300 ULPI PHY register addresses
const ULPI_REG_FUNC_CTRL: u8 = 0x04;
const ULPI_REG_IF_CTRL: u8 = 0x07;

// 4,096-byte USB0 FIFO RAM layout (all addresses 8-byte aligned; 4,064 / 4,096 B used)
const FIFO_ADDR_CDC0_INT: u16 = 64;
const FIFO_ADDR_CDC1_INT: u16 = 80;
const FIFO_ADDR_CDC1_IN: u16 = 96;
const FIFO_ADDR_CDC0_IN: u16 = 160;
const FIFO_ADDR_DATA_OUT: u16 = 256;
const FIFO_ADDR_CMD_IN: u16 = 512;
const FIFO_ADDR_CMD_OUT: u16 = 1024;
const FIFO_ADDR_DATA_IN: u16 = 1536;
const FIFO_ADDR_CDC1_OUT: u16 = 2048;
const FIFO_ADDR_CDC0_OUT: u16 = 2560;
const FIFO_ADDR_DAP_OUT: u16 = 3072;
const FIFO_ADDR_DAP_IN: u16 = 3584;

const CMD_IN_FIFO_BYTES: usize = 512;
const CDC0_IN_FIFO_BYTES: usize = 64;
const CDC1_IN_FIFO_BYTES: usize = 64;

const CDC_OUT_EP: [u8; CDC_PORT_COUNT] = [1, 4];
const CDC_IN_EP: [u8; CDC_PORT_COUNT] = [2, 5];
const CDC_IN_FIFO_BYTES: [usize; CDC_PORT_COUNT] = [CDC0_IN_FIFO_BYTES, CDC1_IN_FIFO_BYTES];

/// USB CDC ACM line coding parameters (7-byte `SET`/`GET_LINE_CODING` wire format).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct CdcLineCoding {
    pub baud_rate: u32,
    pub stop_bits: u8,
    pub parity: u8,
    pub data_bits: u8,
}

impl CdcLineCoding {
    pub const DEFAULT: Self = Self {
        baud_rate: 115_200,
        stop_bits: 0,
        parity: 0,
        data_bits: 8,
    };

    fn pack(&self) -> [u8; CDC_LINE_CODING_LEN] {
        let b = self.baud_rate.to_le_bytes();
        [
            b[0],
            b[1],
            b[2],
            b[3],
            self.stop_bits,
            self.parity,
            self.data_bits,
        ]
    }

    fn unpack(raw: &[u8]) -> Self {
        Self {
            baud_rate: u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]),
            stop_bits: raw[4],
            parity: raw[5],
            data_bits: raw[6],
        }
    }
}

#[derive(Copy, Clone, PartialEq, Eq)]
enum Ep0State {
    Idle,
    TxData,
    RxData,
    StatusSetAddr,
}

#[derive(Copy, Clone)]
enum Ep0TxBuf {
    Static(&'static [u8]),
    Inline([u8; 8]),
}

struct Ep0Ctrl {
    state: Ep0State,
    pending_addr: u8,
    tx_buf: Ep0TxBuf,
    tx_off: usize,
    tx_rem: usize,
    tx_need_zlp: bool,
    rx_scratch: [u8; 16],
    rx_rem: usize,
    rx_cdc_port: usize,
}

impl Ep0Ctrl {
    const fn new() -> Self {
        Self {
            state: Ep0State::Idle,
            pending_addr: 0,
            tx_buf: Ep0TxBuf::Static(&[]),
            tx_off: 0,
            tx_rem: 0,
            tx_need_zlp: false,
            rx_scratch: [0; 16],
            rx_rem: 0,
            rx_cdc_port: 0,
        }
    }
}

#[derive(Copy, Clone)]
struct DapPkt {
    len: u16,
    data: [u8; DAP_MAX_PKT_SIZE],
}

impl DapPkt {
    const fn empty() -> Self {
        Self {
            len: 0,
            data: [0; DAP_MAX_PKT_SIZE],
        }
    }
}

struct DapState {
    rx_queue: [DapPkt; DAP_QUEUE_DEPTH],
    tx_queue: [DapPkt; DAP_QUEUE_DEPTH],
    rx_head: usize,
    rx_tail: usize,
    rx_count: usize,
    tx_head: usize,
    tx_tail: usize,
    tx_count: usize,
    tx_busy: bool,
}

impl DapState {
    const fn new() -> Self {
        Self {
            rx_queue: [DapPkt::empty(); DAP_QUEUE_DEPTH],
            tx_queue: [DapPkt::empty(); DAP_QUEUE_DEPTH],
            rx_head: 0,
            rx_tail: 0,
            rx_count: 0,
            tx_head: 0,
            tx_tail: 0,
            tx_count: 0,
            tx_busy: false,
        }
    }

    fn reset(&mut self) {
        self.rx_head = 0;
        self.rx_tail = 0;
        self.rx_count = 0;
        self.tx_head = 0;
        self.tx_tail = 0;
        self.tx_count = 0;
        self.tx_busy = false;
    }
}

struct CdcCtrlState {
    tx_busy: bool,
    coding: CdcLineCoding,
    coding_dirty: bool,
    ctrl_state: u16,
}

impl CdcCtrlState {
    const fn new() -> Self {
        Self {
            tx_busy: false,
            coding: CdcLineCoding::DEFAULT,
            coding_dirty: false,
            ctrl_state: 0,
        }
    }
}

struct UsbMutState {
    ep0: Ep0Ctrl,
    cmd_tx_busy: bool,
    cmd_tx_need_zlp: bool,
    data_tx_busy: bool,
    cdc: [CdcCtrlState; CDC_PORT_COUNT],
    dap: DapState,
}

impl UsbMutState {
    const fn new() -> Self {
        Self {
            ep0: Ep0Ctrl::new(),
            cmd_tx_busy: false,
            cmd_tx_need_zlp: false,
            data_tx_busy: false,
            cdc: [CdcCtrlState::new(), CdcCtrlState::new()],
            dap: DapState::new(),
        }
    }
}

struct UsbStateCell(UnsafeCell<UsbMutState>);

// SAFETY: Accessed exclusively inside `USB0` ISR or inside `usb_crit` (`BASEPRI = USB_IRQ_PRIO`).
unsafe impl Sync for UsbStateCell {}

static CONFIGURED: AtomicBool = AtomicBool::new(false);
static HIGH_SPEED: AtomicBool = AtomicBool::new(true);
static BULK_MPS: AtomicU16 = AtomicU16::new(BULK_MPS_HS);

static CMD_RX_RING: RingBuf<CMD_RX_BUF_SIZE> = RingBuf::new();
static CMD_TX_RING: RingBuf<CMD_TX_BUF_SIZE> = RingBuf::new();
static DATA_RX_RING: RingBuf<DATA_RX_BUF_SIZE> = RingBuf::new();
static DATA_TX_RING: RingBuf<DATA_TX_BUF_SIZE> = RingBuf::new();
static CDC_RX_RINGS: [RingBuf<CDC_RX_BUF_SIZE>; CDC_PORT_COUNT] = [RingBuf::new(), RingBuf::new()];
static CDC_TX_RINGS: [RingBuf<CDC_TX_BUF_SIZE>; CDC_PORT_COUNT] = [RingBuf::new(), RingBuf::new()];

static USB_STATE: UsbStateCell = UsbStateCell(UnsafeCell::new(UsbMutState::new()));

/// Nestable `BASEPRI` critical section masking priority `>= USB_IRQ_PRIO` (2)
/// while keeping higher-priority `GPIOB`/`UART0`/`UART7` (prio 1) unmasked.
struct BasepriGuard(u8);

impl Drop for BasepriGuard {
    #[inline(always)]
    fn drop(&mut self) {
        unsafe { basepri::write(self.0) };
    }
}

#[inline(always)]
fn usb_crit<R>(f: impl FnOnce(&mut UsbMutState) -> R) -> R {
    let prev = basepri::read();
    let mask = board::nvic_prio(USB_IRQ_PRIO);
    if prev == 0 || mask < prev {
        unsafe { basepri::write(mask) };
    }
    let _guard = BasepriGuard(prev);
    let state = unsafe { &mut *USB_STATE.0.get() };
    f(state)
}

#[inline]
fn iface_to_cdc_port(iface: u16) -> Option<usize> {
    if iface == u16::from(IF_CDC0_CTRL) || iface == u16::from(IF_CDC0_DATA) {
        Some(CDC_PORT_APP)
    } else if iface == u16::from(IF_CDC1_CTRL) || iface == u16::from(IF_CDC1_DATA) {
        Some(CDC_PORT_AUX)
    } else {
        None
    }
}

// ---- ULPI & Endpoint Configuration ----------------------------------------

fn init_ulpi_pins() {
    // PB0 (USB0ID) and PB1 (USB0VBUS) as analog
    gpio::mode_setup(GPIOB, Mode::Analog, Pull::None, GPIO0 | GPIO1);

    // PB2 (USB0STP) and PB3 (USB0CLK)
    let ctrl_pins = board::ULPI_STP_PIN | board::ULPI_CLK_PIN;
    gpio::mode_setup(board::ULPI_CTRL_PORT_BASE, Mode::Af, Pull::None, ctrl_pins);
    gpio::set_af(board::ULPI_CTRL_PORT_BASE, AF14, ctrl_pins);
    gpio::set_output_options(
        board::ULPI_CTRL_PORT_BASE,
        OutputType::PushPull,
        DriveStrength::Ma12,
        SlewCtl::Disable,
        ctrl_pins,
    );

    // PP2 (USB0NXT), PP3 (USB0DIR), PP4 (USB0D7), PP5 (USB0D6)
    gpio::mode_setup(
        board::ULPI_DATA_HI_BASE,
        Mode::Af,
        Pull::None,
        board::ULPI_HI_PINS,
    );
    gpio::set_af(board::ULPI_DATA_HI_BASE, AF14, board::ULPI_HI_PINS);
    gpio::set_output_options(
        board::ULPI_DATA_HI_BASE,
        OutputType::PushPull,
        DriveStrength::Ma12,
        SlewCtl::Disable,
        board::ULPI_HI_PINS,
    );

    // PL0..PL5 (USB0D0..USB0D5)
    gpio::mode_setup(
        board::ULPI_DATA_LO_BASE,
        Mode::Af,
        Pull::None,
        board::ULPI_DATA_LO_PINS,
    );
    gpio::set_af(board::ULPI_DATA_LO_BASE, AF14, board::ULPI_DATA_LO_PINS);
    gpio::set_output_options(
        board::ULPI_DATA_LO_BASE,
        OutputType::PushPull,
        DriveStrength::Ma12,
        SlewCtl::Disable,
        board::ULPI_DATA_LO_PINS,
    );
}

fn configure_endpoints(st: &mut UsbMutState) {
    let mps = BULK_MPS.load(Ordering::Relaxed);
    let hs = HIGH_SPEED.load(Ordering::Relaxed);
    let fifo_full = if hs { usb::FIFOSZ_512 } else { usb::FIFOSZ_64 };
    let fifo_data_out = if hs { usb::FIFOSZ_256 } else { usb::FIFOSZ_64 };

    // CDC0 / CDC1 Interrupt IN (EP1 IN 0x81, EP4 IN 0x84)
    usb::dev_ep_config(1, EpDir::In, EpType::Int, CDC_INT_MPS);
    usb::fifo_config(1, EpDir::In, FIFO_ADDR_CDC0_INT, usb::FIFOSZ_16, false);

    usb::dev_ep_config(4, EpDir::In, EpType::Int, CDC_INT_MPS);
    usb::fifo_config(4, EpDir::In, FIFO_ADDR_CDC1_INT, usb::FIFOSZ_16, false);

    // Bulk 0 OUT (EP2, 0x02) & IN (EP3, 0x83) — XDS110 Command Port
    usb::dev_ep_config(2, EpDir::Out, EpType::Bulk, mps);
    usb::fifo_config(2, EpDir::Out, FIFO_ADDR_CMD_OUT, fifo_full, false);

    usb::dev_ep_config(3, EpDir::In, EpType::Bulk, mps);
    usb::fifo_config(3, EpDir::In, FIFO_ADDR_CMD_IN, fifo_full, false);

    // Bulk 1 OUT (EP6, 0x06) & IN (EP7, 0x87) — EnergyTrace Data Port
    usb::dev_ep_config(6, EpDir::Out, EpType::Bulk, mps);
    usb::fifo_config(6, EpDir::Out, FIFO_ADDR_DATA_OUT, fifo_data_out, false);

    usb::dev_ep_config(7, EpDir::In, EpType::Bulk, mps);
    usb::fifo_config(7, EpDir::In, FIFO_ADDR_DATA_IN, fifo_full, false);

    // CDC0 Bulk OUT (EP1, 0x01) & IN (EP2, 0x82) — Application UART / RTT
    usb::dev_ep_config(1, EpDir::Out, EpType::Bulk, mps);
    usb::fifo_config(1, EpDir::Out, FIFO_ADDR_CDC0_OUT, fifo_full, false);

    usb::dev_ep_config(2, EpDir::In, EpType::Bulk, mps);
    usb::fifo_config(2, EpDir::In, FIFO_ADDR_CDC0_IN, usb::FIFOSZ_64, false);

    // CDC1 Bulk OUT (EP4, 0x04) & IN (EP5, 0x85) — Aux UART / BMP GDB
    usb::dev_ep_config(4, EpDir::Out, EpType::Bulk, mps);
    usb::fifo_config(4, EpDir::Out, FIFO_ADDR_CDC1_OUT, fifo_full, false);

    usb::dev_ep_config(5, EpDir::In, EpType::Bulk, mps);
    usb::fifo_config(5, EpDir::In, FIFO_ADDR_CDC1_IN, usb::FIFOSZ_64, false);

    // CMSIS-DAP v2 WinUSB Bulk OUT (EP5, 0x05) & IN (EP6, 0x86)
    usb::dev_ep_config(5, EpDir::Out, EpType::Bulk, mps);
    usb::fifo_config(5, EpDir::Out, FIFO_ADDR_DAP_OUT, fifo_full, false);

    usb::dev_ep_config(6, EpDir::In, EpType::Bulk, mps);
    usb::fifo_config(6, EpDir::In, FIFO_ADDR_DAP_IN, fifo_full, false);

    st.cmd_tx_busy = false;
    st.cmd_tx_need_zlp = false;
    st.data_tx_busy = false;
    st.cdc[0].tx_busy = false;
    st.cdc[1].tx_busy = false;
    st.dap.tx_busy = false;
}

// ---- Bulk & DAP Endpoint Pump Helpers -------------------------------------

fn kick_dap_in(st: &mut UsbMutState) {
    if !CONFIGURED.load(Ordering::Relaxed) || st.dap.tx_busy || st.dap.tx_count == 0 {
        return;
    }

    let tail = st.dap.tx_tail;
    let pkt_len = st.dap.tx_queue[tail].len as usize;
    st.dap.tx_tail = (tail + 1) % DAP_QUEUE_DEPTH;
    st.dap.tx_count -= 1;
    st.dap.tx_busy = true;

    usb::ep_fifo_write(6, &st.dap.tx_queue[tail].data[..pkt_len]);
    usb::ep_tx_send(6);
}

fn handle_dap_out(st: &mut UsbMutState) {
    let avail = usb::ep_rx_avail(5);
    if avail == 0 {
        usb::ep_rx_ack(5);
        return;
    }
    if st.dap.rx_count >= DAP_QUEUE_DEPTH {
        return;
    }

    let head = st.dap.rx_head;
    let read_len = usb::ep_fifo_read(5, &mut st.dap.rx_queue[head].data);
    usb::ep_rx_ack(5);
    st.dap.rx_queue[head].len = read_len as u16;
    st.dap.rx_head = (head + 1) % DAP_QUEUE_DEPTH;
    st.dap.rx_count += 1;
}

fn kick_bulk_in<const N: usize>(
    ep: u8,
    ring: &RingBuf<N>,
    busy: &mut bool,
    need_zlp: Option<&mut bool>,
    max_chunk: usize,
) {
    if !CONFIGURED.load(Ordering::Relaxed) || *busy {
        return;
    }

    let avail = ring.used();
    if avail == 0 {
        if let Some(zlp) = need_zlp
            && *zlp
        {
            *zlp = false;
            *busy = true;
            usb::ep_tx_send(ep);
        }
        return;
    }

    let mps = BULK_MPS.load(Ordering::Relaxed) as usize;
    let limit = max_chunk.min(mps);
    let chunk = avail.min(limit);

    let mut pkt = [0u8; BULK_MPS_HS as usize];
    ring.pop(&mut pkt[..chunk]);

    *busy = true;
    usb::ep_fifo_write(ep, &pkt[..chunk]);
    usb::ep_tx_send(ep);
}

fn handle_bulk_out<const N: usize>(ep: u8, ring: &RingBuf<N>) {
    let avail = usb::ep_rx_avail(ep) as usize;
    if avail == 0 {
        usb::ep_rx_ack(ep);
        return;
    }
    if avail > ring.free() {
        return;
    }

    let mut pkt = [0u8; BULK_MPS_HS as usize];
    let read_len = usb::ep_fifo_read(ep, &mut pkt);
    usb::ep_rx_ack(ep);
    ring.push(&pkt[..read_len]);
}

// ---- EP0 Control Transfer State Machine -----------------------------------

fn ep0_send_next_chunk(st: &mut UsbMutState) {
    let ep0 = &mut st.ep0;
    let mps = EP0_MPS as usize;
    let chunk = ep0.tx_rem.min(mps);
    let is_last = ep0.tx_rem < mps || (ep0.tx_rem == mps && !ep0.tx_need_zlp);

    if chunk > 0 {
        let slice = match &ep0.tx_buf {
            Ep0TxBuf::Static(s) => &s[ep0.tx_off..ep0.tx_off + chunk],
            Ep0TxBuf::Inline(buf) => &buf[ep0.tx_off..ep0.tx_off + chunk],
        };
        usb::ep_fifo_write(0, slice);
        ep0.tx_off += chunk;
        ep0.tx_rem -= chunk;
    }

    if is_last {
        ep0.state = Ep0State::Idle;
        ep0.tx_need_zlp = false;
        usb::ep0_send(true);
    } else {
        ep0.state = Ep0State::TxData;
        usb::ep0_send(false);
    }
}

fn ep0_start_tx_static(st: &mut UsbMutState, data: &'static [u8], req_len: u16) {
    let send_len = data.len().min(req_len as usize);
    st.ep0.tx_buf = Ep0TxBuf::Static(data);
    st.ep0.tx_off = 0;
    st.ep0.tx_rem = send_len;
    st.ep0.tx_need_zlp = send_len < (req_len as usize) && send_len.is_multiple_of(EP0_MPS as usize);

    usb::ep0_ack(false);
    ep0_send_next_chunk(st);
}

fn ep0_start_tx_inline(st: &mut UsbMutState, data: &[u8], req_len: u16) {
    let mut buf = [0u8; 8];
    let n = data.len().min(buf.len());
    buf[..n].copy_from_slice(&data[..n]);
    let send_len = n.min(req_len as usize);
    st.ep0.tx_buf = Ep0TxBuf::Inline(buf);
    st.ep0.tx_off = 0;
    st.ep0.tx_rem = send_len;
    st.ep0.tx_need_zlp = send_len < (req_len as usize) && send_len.is_multiple_of(EP0_MPS as usize);

    usb::ep0_ack(false);
    ep0_send_next_chunk(st);
}

#[inline]
fn ep0_stall(st: &mut UsbMutState) {
    st.ep0.state = Ep0State::Idle;
    usb::ep0_stall();
}

fn ep0_handle_standard_request(st: &mut UsbMutState, setup: &[u8; 8]) {
    let bm_req_type = setup[0];
    let b_request = setup[1];
    let w_value = u16::from_le_bytes([setup[2], setup[3]]);
    let w_index = u16::from_le_bytes([setup[4], setup[5]]);
    let w_length = u16::from_le_bytes([setup[6], setup[7]]);
    let recipient = bm_req_type & REQ_RECIPIENT_MASK;

    match b_request {
        REQ_GET_STATUS => ep0_start_tx_inline(st, &[0, 0], w_length),

        REQ_CLEAR_FEATURE | REQ_SET_FEATURE => {
            if recipient == REQ_RECIPIENT_EP && w_value == 0 {
                let ep_num = (w_index & 0x0F) as u8;
                let ep_dir = if (w_index & 0x80) != 0 {
                    EpDir::In
                } else {
                    EpDir::Out
                };
                if (1..=7).contains(&ep_num) {
                    if b_request == REQ_CLEAR_FEATURE {
                        usb::dev_ep_stall_clear(ep_num, ep_dir);
                        usb::ep_clear_data_toggle(ep_num, ep_dir);
                    } else {
                        usb::dev_ep_stall(ep_num, ep_dir);
                    }
                }
            }
            usb::ep0_ack(true);
            st.ep0.state = Ep0State::Idle;
        }

        REQ_SET_ADDRESS => {
            st.ep0.pending_addr = (w_value & 0x7F) as u8;
            st.ep0.state = Ep0State::StatusSetAddr;
            usb::ep0_ack(true);
        }

        REQ_GET_DESCRIPTOR => {
            let desc_type = (w_value >> 8) as u8;
            let desc_idx = (w_value & 0xFF) as u8;
            if let Some(desc) = unsafe { descriptors::get(desc_type, desc_idx) } {
                ep0_start_tx_static(st, desc, w_length);
            } else {
                ep0_stall(st);
            }
        }

        REQ_GET_CONFIGURATION => {
            let val = if CONFIGURED.load(Ordering::Relaxed) {
                CONFIG_VALUE
            } else {
                0
            };
            ep0_start_tx_inline(st, &[val], w_length);
        }

        REQ_SET_CONFIGURATION => {
            if w_value == 0 || w_value == u16::from(CONFIG_VALUE) {
                let configured = w_value == u16::from(CONFIG_VALUE);
                CONFIGURED.store(configured, Ordering::Relaxed);
                if configured {
                    configure_endpoints(st);
                }
                usb::ep0_ack(true);
                st.ep0.state = Ep0State::Idle;
            } else {
                ep0_stall(st);
            }
        }

        REQ_GET_INTERFACE => ep0_start_tx_inline(st, &[0], w_length),

        REQ_SET_INTERFACE => {
            usb::ep0_ack(true);
            st.ep0.state = Ep0State::Idle;
        }

        _ => ep0_stall(st),
    }
}

fn ep0_handle_class_request(st: &mut UsbMutState, setup: &[u8; 8]) {
    let b_request = setup[1];
    let w_value = u16::from_le_bytes([setup[2], setup[3]]);
    let w_index = u16::from_le_bytes([setup[4], setup[5]]);
    let w_length = u16::from_le_bytes([setup[6], setup[7]]);

    match b_request {
        CDC_GET_LINE_CODING => {
            if let Some(port) = iface_to_cdc_port(w_index) {
                let wire = st.cdc[port].coding.pack();
                ep0_start_tx_inline(st, &wire, w_length);
            } else {
                ep0_stall(st);
            }
        }

        CDC_SET_LINE_CODING => {
            let Some(port) = iface_to_cdc_port(w_index) else {
                ep0_stall(st);
                return;
            };
            let len = w_length as usize;
            if len > 0 && len <= st.ep0.rx_scratch.len() {
                st.ep0.rx_cdc_port = port;
                st.ep0.rx_rem = len;
                st.ep0.state = Ep0State::RxData;
                usb::ep0_ack(false);
            } else {
                usb::ep0_ack(true);
                st.ep0.state = Ep0State::Idle;
            }
        }

        CDC_SET_CONTROL_LINE_STATE => {
            if let Some(port) = iface_to_cdc_port(w_index) {
                st.cdc[port].ctrl_state = w_value;
            }
            usb::ep0_ack(true);
            st.ep0.state = Ep0State::Idle;
        }

        CDC_SEND_BREAK => {
            usb::ep0_ack(true);
            st.ep0.state = Ep0State::Idle;
        }

        _ => ep0_stall(st),
    }
}

fn ep0_handle_vendor_request(st: &mut UsbMutState, setup: &[u8; 8]) {
    let bm_req_type = setup[0];
    let b_request = setup[1];
    let w_value = u16::from_le_bytes([setup[2], setup[3]]);
    let w_index = u16::from_le_bytes([setup[4], setup[5]]);
    let w_length = u16::from_le_bytes([setup[6], setup[7]]);

    if (bm_req_type & REQ_DIR_IN_MASK) != 0
        && b_request == MS_OS_20_VENDOR_CODE
        && w_value == 0
        && w_index == MS_OS_20_DESC_INDEX
    {
        ep0_start_tx_static(st, descriptors::get_ms_os_20(), w_length);
        return;
    }

    ep0_stall(st);
}

fn ep0_handle_interrupt(st: &mut UsbMutState) {
    let status = usb::ep0_get_status();

    if (status & usb::CSRL0_STALLED) != 0 {
        usb::ep0_clear_status(usb::CSRL0_STALLED);
        st.ep0.state = Ep0State::Idle;
    }
    if (status & usb::CSRL0_SETEND) != 0 {
        usb::ep0_clear_status(usb::CSRL0_SETEND);
        st.ep0.state = Ep0State::Idle;
    }

    if st.ep0.state == Ep0State::StatusSetAddr {
        usb::dev_set_address(st.ep0.pending_addr);
        st.ep0.state = Ep0State::Idle;
        return;
    }
    if st.ep0.state == Ep0State::TxData {
        ep0_send_next_chunk(st);
        return;
    }
    if (status & usb::CSRL0_RXRDY) == 0 {
        return;
    }

    if st.ep0.state == Ep0State::RxData {
        let got = usb::ep_fifo_read(0, &mut st.ep0.rx_scratch);
        if got >= CDC_LINE_CODING_LEN
            && st.ep0.rx_rem >= CDC_LINE_CODING_LEN
            && st.ep0.rx_cdc_port < CDC_PORT_COUNT
        {
            let port = st.ep0.rx_cdc_port;
            st.cdc[port].coding = CdcLineCoding::unpack(&st.ep0.rx_scratch);
            st.cdc[port].coding_dirty = true;
        }
        st.ep0.rx_rem = st.ep0.rx_rem.saturating_sub(got);
        let is_last = st.ep0.rx_rem == 0;
        if is_last {
            st.ep0.state = Ep0State::Idle;
        }
        usb::ep0_ack(is_last);
        return;
    }

    // Fresh 8-byte SETUP packet
    let mut setup = [0u8; 8];
    if usb::ep_fifo_read(0, &mut setup) != 8 {
        ep0_stall(st);
        return;
    }

    match setup[0] & REQ_TYPE_MASK {
        REQ_TYPE_STANDARD => ep0_handle_standard_request(st, &setup),
        REQ_TYPE_CLASS => ep0_handle_class_request(st, &setup),
        REQ_TYPE_VENDOR => ep0_handle_vendor_request(st, &setup),
        _ => ep0_stall(st),
    }
}

// ---- USB0 Hardware Interrupt Handler (IRQ 42) -----------------------------

#[interrupt]
fn USB0() {
    let st = unsafe { &mut *USB_STATE.0.get() };

    let ctrl_status = usb::get_control_interrupt_status();
    let tx_status = usb::get_tx_interrupt_status();
    let rx_status = usb::get_rx_interrupt_status();

    if (ctrl_status & usb::INT_RESET) != 0 {
        CONFIGURED.store(false, Ordering::Relaxed);
        st.ep0.state = Ep0State::Idle;
        st.ep0.pending_addr = 0;
        st.cmd_tx_busy = false;
        st.cmd_tx_need_zlp = false;
        st.data_tx_busy = false;
        st.cdc[0].tx_busy = false;
        st.cdc[1].tx_busy = false;
        st.cdc[0].ctrl_state = 0;
        st.cdc[1].ctrl_state = 0;

        CMD_RX_RING.reset();
        CMD_TX_RING.reset();
        DATA_RX_RING.reset();
        DATA_TX_RING.reset();
        CDC_RX_RINGS[0].reset();
        CDC_RX_RINGS[1].reset();
        CDC_TX_RINGS[0].reset();
        CDC_TX_RINGS[1].reset();
        st.dap.reset();

        let hs = usb::is_high_speed();
        HIGH_SPEED.store(hs, Ordering::Relaxed);
        BULK_MPS.store(
            if hs { BULK_MPS_HS } else { BULK_MPS_FS },
            Ordering::Relaxed,
        );
        descriptors::set_speed(hs);
    }

    if (ctrl_status & usb::INT_DISCON) != 0 {
        CONFIGURED.store(false, Ordering::Relaxed);
        st.cmd_tx_busy = false;
        st.data_tx_busy = false;
        st.cdc[0].tx_busy = false;
        st.cdc[1].tx_busy = false;
        st.cdc[0].ctrl_state = 0;
        st.cdc[1].ctrl_state = 0;
        st.dap.reset();
    }

    if (tx_status & usb::ep_bit(0)) != 0 {
        ep0_handle_interrupt(st);
    }

    // Bulk 0 — XDS110 Command (OUT 0x02 / IN 0x83)
    if (rx_status & usb::ep_bit(2)) != 0 {
        handle_bulk_out(2, &CMD_RX_RING);
    }
    if (tx_status & usb::ep_bit(3)) != 0 {
        st.cmd_tx_busy = false;
        kick_bulk_in(
            3,
            &CMD_TX_RING,
            &mut st.cmd_tx_busy,
            Some(&mut st.cmd_tx_need_zlp),
            CMD_IN_FIFO_BYTES,
        );
    }

    // Bulk 1 — EnergyTrace Data (OUT 0x06 / IN 0x87)
    if (rx_status & usb::ep_bit(6)) != 0 {
        handle_bulk_out(6, &DATA_RX_RING);
    }
    if (tx_status & usb::ep_bit(7)) != 0 {
        st.data_tx_busy = false;
        kick_bulk_in(
            7,
            &DATA_TX_RING,
            &mut st.data_tx_busy,
            None,
            BULK_MPS_HS as usize,
        );
    }

    // CDC 0 — App UART (OUT 0x01 / IN 0x82)
    if (rx_status & usb::ep_bit(1)) != 0 {
        handle_bulk_out(1, &CDC_RX_RINGS[CDC_PORT_APP]);
    }
    if (tx_status & usb::ep_bit(2)) != 0 {
        st.cdc[CDC_PORT_APP].tx_busy = false;
        kick_bulk_in(
            2,
            &CDC_TX_RINGS[CDC_PORT_APP],
            &mut st.cdc[CDC_PORT_APP].tx_busy,
            None,
            CDC0_IN_FIFO_BYTES,
        );
    }

    // CDC 1 — Aux / SWO UART / BMP GDB (OUT 0x04 / IN 0x85)
    if (rx_status & usb::ep_bit(4)) != 0 {
        handle_bulk_out(4, &CDC_RX_RINGS[CDC_PORT_AUX]);
    }
    if (tx_status & usb::ep_bit(5)) != 0 {
        st.cdc[CDC_PORT_AUX].tx_busy = false;
        kick_bulk_in(
            5,
            &CDC_TX_RINGS[CDC_PORT_AUX],
            &mut st.cdc[CDC_PORT_AUX].tx_busy,
            None,
            CDC1_IN_FIFO_BYTES,
        );
    }

    // CMSIS-DAP v2 WinUSB Bulk (OUT 0x05 / IN 0x86)
    if (rx_status & usb::ep_bit(5)) != 0 {
        handle_dap_out(st);
    }
    if (tx_status & usb::ep_bit(6)) != 0 {
        st.dap.tx_busy = false;
        kick_dap_in(st);
    }
}

// ---- Public API -----------------------------------------------------------

/// Initializes `USB3300-EZK` ULPI PHY, `USB0` controller, descriptors, and attaches to bus.
pub fn init(fw_version: &[u8; 4]) {
    let serial = board::read_serial();
    descriptors::init(fw_version, &serial);

    systemcontrol::periph_reset_pulse(Periph::Usb0);
    systemcontrol::periph_enable_and_wait(Periph::Usb0);

    if board::has_ulpi_phy() {
        init_ulpi_pins();
        usb::clock_enable(1, ClockSource::External);
        usb::ulpi_enable();

        let func_ctrl = usb::ulpi_reg_read(ULPI_REG_FUNC_CTRL);
        usb::ulpi_reg_write(ULPI_REG_FUNC_CTRL, func_ctrl & 0xFC);

        let if_ctrl = usb::ulpi_reg_read(ULPI_REG_IF_CTRL);
        usb::ulpi_reg_write(ULPI_REG_IF_CTRL, if_ctrl & 0x8F);

        usb::set_high_speed(true);
    } else {
        gpio::mode_setup(GPIOL, Mode::Analog, Pull::None, GPIO6 | GPIO7);
        usb::clock_enable(8, ClockSource::Internal);
        usb::ulpi_disable();
        usb::set_high_speed(false);
    }

    usb::set_device_mode();

    // Clear stale interrupt flags before enabling IRQs
    let _ = usb::get_control_interrupt_status();
    let _ = usb::get_tx_interrupt_status();
    let _ = usb::get_rx_interrupt_status();

    usb::enable_control_interrupts(
        usb::INT_RESET | usb::INT_DISCON | usb::INT_SUSPEND | usb::INT_RESUME,
    );
    usb::enable_endpoint_interrupts(
        usb::ep_bit(0)
            | usb::ep_bit(2)
            | usb::ep_bit(3)
            | usb::ep_bit(5)
            | usb::ep_bit(6)
            | usb::ep_bit(7),
        usb::ep_bit(1) | usb::ep_bit(2) | usb::ep_bit(4) | usb::ep_bit(5) | usb::ep_bit(6),
    );

    unsafe {
        nvic::set_priority(Interrupt::USB0, board::nvic_prio(USB_IRQ_PRIO));
        nvic::clear_pending_irq(Interrupt::USB0);
        nvic::enable_irq(Interrupt::USB0);
    }

    usb::dev_connect();
}

/// Detaches cleanly from the USB bus and masks `USB0` interrupts.
pub fn disconnect() {
    nvic::disable_irq(Interrupt::USB0);
    if systemcontrol::periph_is_ready(Periph::Usb0) {
        usb::dev_disconnect();
    }
    CONFIGURED.store(false, Ordering::Relaxed);
    usb_crit(|st| {
        st.cmd_tx_busy = false;
        st.data_tx_busy = false;
        st.cdc[0].tx_busy = false;
        st.cdc[1].tx_busy = false;
        st.cdc[0].ctrl_state = 0;
        st.cdc[1].ctrl_state = 0;
        st.dap.reset();
    });
}

#[inline]
pub fn is_configured() -> bool {
    CONFIGURED.load(Ordering::Relaxed)
}

#[inline]
pub fn is_high_speed() -> bool {
    HIGH_SPEED.load(Ordering::Relaxed)
}

// --- Bulk 0: XDS110 Command (OUT 0x02 / IN 0x83) ---------------------------

#[inline]
pub fn cmd_rx_available() -> usize {
    CMD_RX_RING.used()
}

#[inline]
pub fn cmd_rx_peek(dst: &mut [u8]) -> usize {
    CMD_RX_RING.peek(dst)
}

pub fn cmd_rx_read(dst: &mut [u8]) -> usize {
    usb_crit(|_| {
        let got = CMD_RX_RING.pop(dst);
        if usb::ep_rx_avail(2) > 0 {
            handle_bulk_out(2, &CMD_RX_RING);
        }
        got
    })
}

pub fn cmd_rx_flush() {
    usb_crit(|_| CMD_RX_RING.reset());
}

#[inline]
pub fn cmd_tx_space() -> usize {
    CMD_TX_RING.free()
}

pub fn cmd_tx_write(src: &[u8]) -> usize {
    usb_crit(|st| {
        let written = CMD_TX_RING.push(src);
        let mps = BULK_MPS.load(Ordering::Relaxed) as usize;
        if written > 0 && CMD_IN_FIFO_BYTES >= mps && written.is_multiple_of(mps) {
            st.cmd_tx_need_zlp = true;
        }
        kick_bulk_in(
            3,
            &CMD_TX_RING,
            &mut st.cmd_tx_busy,
            Some(&mut st.cmd_tx_need_zlp),
            CMD_IN_FIFO_BYTES,
        );
        written
    })
}

// --- Bulk 1: EnergyTrace Data (OUT 0x06 / IN 0x87) -------------------------

#[inline]
pub fn data_rx_available() -> usize {
    DATA_RX_RING.used()
}

pub fn data_rx_read(dst: &mut [u8]) -> usize {
    usb_crit(|_| {
        let got = DATA_RX_RING.pop(dst);
        if usb::ep_rx_avail(6) > 0 {
            handle_bulk_out(6, &DATA_RX_RING);
        }
        got
    })
}

#[inline]
pub fn data_tx_space() -> usize {
    DATA_TX_RING.free()
}

pub fn data_tx_write(src: &[u8]) -> usize {
    usb_crit(|st| {
        let written = DATA_TX_RING.push(src);
        kick_bulk_in(
            7,
            &DATA_TX_RING,
            &mut st.data_tx_busy,
            None,
            BULK_MPS_HS as usize,
        );
        written
    })
}

pub fn data_tx_flush() {
    usb_crit(|_| DATA_TX_RING.reset());
}

// --- CDC ACM Virtual COM Ports ---------------------------------------------

#[inline]
pub fn cdc_rx_available(port: usize) -> usize {
    if port >= CDC_PORT_COUNT {
        return 0;
    }
    CDC_RX_RINGS[port].used()
}

#[inline]
pub fn cdc_rx_peek(port: usize, dst: &mut [u8]) -> usize {
    if port >= CDC_PORT_COUNT {
        return 0;
    }
    CDC_RX_RINGS[port].peek(dst)
}

pub fn cdc_rx_read(port: usize, dst: &mut [u8]) -> usize {
    if port >= CDC_PORT_COUNT {
        return 0;
    }
    usb_crit(|_| {
        let got = CDC_RX_RINGS[port].pop(dst);
        let ep = CDC_OUT_EP[port];
        if usb::ep_rx_avail(ep) > 0 {
            handle_bulk_out(ep, &CDC_RX_RINGS[port]);
        }
        got
    })
}

pub fn cdc_rx_flush(port: usize) {
    if port >= CDC_PORT_COUNT {
        return;
    }
    usb_crit(|_| {
        CDC_RX_RINGS[port].reset();
        let ep = CDC_OUT_EP[port];
        if usb::ep_rx_avail(ep) > 0 {
            let mut discard = [0u8; BULK_MPS_HS as usize];
            let _ = usb::ep_fifo_read(ep, &mut discard);
            usb::ep_rx_ack(ep);
        }
    });
}

#[inline]
pub fn cdc_tx_space(port: usize) -> usize {
    if port >= CDC_PORT_COUNT {
        return 0;
    }
    CDC_TX_RINGS[port].free()
}

pub fn cdc_tx_write(port: usize, src: &[u8]) -> usize {
    if port >= CDC_PORT_COUNT {
        return 0;
    }
    usb_crit(|st| {
        let written = CDC_TX_RINGS[port].push(src);
        kick_bulk_in(
            CDC_IN_EP[port],
            &CDC_TX_RINGS[port],
            &mut st.cdc[port].tx_busy,
            None,
            CDC_IN_FIFO_BYTES[port],
        );
        written
    })
}

pub fn cdc_tx_flush(port: usize) {
    if port >= CDC_PORT_COUNT {
        return;
    }
    usb_crit(|_| CDC_TX_RINGS[port].reset());
}

pub fn cdc_take_line_coding(port: usize) -> Option<CdcLineCoding> {
    if port >= CDC_PORT_COUNT {
        return None;
    }
    usb_crit(|st| {
        if st.cdc[port].coding_dirty {
            st.cdc[port].coding_dirty = false;
            Some(st.cdc[port].coding)
        } else {
            None
        }
    })
}

pub fn cdc_get_line_coding(port: usize) -> CdcLineCoding {
    if port >= CDC_PORT_COUNT {
        return CdcLineCoding::DEFAULT;
    }
    usb_crit(|st| st.cdc[port].coding)
}

pub fn cdc_is_dtr_asserted(port: usize) -> bool {
    if port >= CDC_PORT_COUNT {
        return false;
    }
    usb_crit(|st| (st.cdc[port].ctrl_state & 0x0001) != 0)
}

// --- CMSIS-DAP v2 WinUSB Bulk (OUT 0x05 / IN 0x86) -------------------------

#[inline]
pub fn dap_packet_size() -> u16 {
    BULK_MPS.load(Ordering::Relaxed)
}

pub fn dap_rx_available() -> bool {
    usb_crit(|st| st.dap.rx_count > 0)
}

pub fn dap_rx_pop(out_pkt: &mut [u8]) -> usize {
    usb_crit(|st| {
        if st.dap.rx_count == 0 {
            return 0;
        }
        let tail = st.dap.rx_tail;
        let pkt_len = (st.dap.rx_queue[tail].len as usize).min(out_pkt.len());
        out_pkt[..pkt_len].copy_from_slice(&st.dap.rx_queue[tail].data[..pkt_len]);
        st.dap.rx_tail = (tail + 1) % DAP_QUEUE_DEPTH;
        st.dap.rx_count -= 1;

        if usb::ep_rx_avail(5) > 0 {
            handle_dap_out(st);
        }
        pkt_len
    })
}

pub fn dap_tx_space() -> bool {
    usb_crit(|st| st.dap.tx_count < DAP_QUEUE_DEPTH)
}

pub fn dap_tx_push(pkt: &[u8]) -> bool {
    let mps = BULK_MPS.load(Ordering::Relaxed) as usize;
    if pkt.is_empty() || pkt.len() > mps {
        return false;
    }
    usb_crit(|st| {
        if st.dap.tx_count >= DAP_QUEUE_DEPTH {
            return false;
        }
        let head = st.dap.tx_head;
        st.dap.tx_queue[head].data[..pkt.len()].copy_from_slice(pkt);
        st.dap.tx_queue[head].len = pkt.len() as u16;
        st.dap.tx_head = (head + 1) % DAP_QUEUE_DEPTH;
        st.dap.tx_count += 1;

        kick_dap_in(st);
        true
    })
}
