//! LP-XDS110ET (`MCU101 Rev B`) Board Support Package.
//!
//! Configures the 120 MHz system clock, GPIO peripherals, board hardware ID
//! strap detection (`0x23`), `USB3300-EZK` ULPI PHY presence detection, status
//! LEDs, target `nSRST`, 1 kHz `SysTick` timebase, and safe default states for
//! the EnergyTrace analog front-end switches.

use core::ptr::read_volatile;
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, Ordering};

use cortex_m::peripheral::scb::SystemHandler;
use cortex_m::peripheral::syst::SystClkSource;
use cortex_m_rt::exception;
use lib_rust_cm::msp432e4::flash;
use lib_rust_cm::msp432e4::gpio::{
    self, DriveStrength, GPIO0, GPIO1, GPIO2, GPIO3, GPIO4, GPIO5, GPIO6, GPIO7, GPIOA, GPIOB,
    GPIOC, GPIOD, GPIOE, GPIOF, GPIOJ, GPIOK, GPIOL, GPIOM, GPION, GPIOP, Mode, OutputType, Pull,
    SlewCtl,
};
use lib_rust_cm::msp432e4::memorymap::{SSI1_BASE, UART0_BASE, UART7_BASE};
use lib_rust_cm::msp432e4::systemcontrol::{self, OscSrc, Periph, Vco, Xtal};

/// System clock configuration (`16 MHz` crystal `Y3` -> `480 MHz` VCO -> `120 MHz` SYSCLK).
pub const SYS_CLOCK_HZ: u32 = 120_000_000;

/// MSP432E4 implements 3 NVIC priority bits in `[7:5]`.
pub const NVIC_PRIO_BITS: u32 = 3;

/// Encodes logical NVIC priority level (`0..=7`, `0` = highest) into register byte.
#[inline(always)]
pub const fn nvic_prio(level: u8) -> u8 {
    level << (8 - NVIC_PRIO_BITS)
}

/// Expected hardware version ID for LP-XDS110ET (`0x20 | PK7..PK4 = 0x23`).
pub const HW_VERSION_LP_XDS110ET: u16 = 0x0023;
pub const TARGET_VCC_MV: u16 = 3300;

// --- Flash config / serial block layout (last 16 KiB sector @ 0x000FC000) --

pub const SERIAL_LEN: usize = 8;
pub const CONFIG_WORD_OFFSET: u32 = 0x10;
pub const CONFIG_STD: u32 = 0xAA55_0001;
pub const CONFIG_DRAG_DROP: u32 = 0xAA55_0002;
pub const CONFIG_CMSIS_DAP_V2: u32 = 0xAA55_0004;

// --- Status LEDs on Port D (active-high: CR4 Red = PD2, CR5 Green = PD3) ---

pub const LED_PORT_PERIPH: Periph = Periph::GpioD;
pub const LED_PORT_BASE: usize = GPIOD;
pub const LED_RED_PIN: u8 = GPIO2;
pub const LED_GREEN_PIN: u8 = GPIO3;
pub const LED_ALL_PINS: u8 = LED_RED_PIN | LED_GREEN_PIN;

// --- 4-bit Hardware ID resistor straps (PK4..PK7) --------------------------

pub const HWID_PORT_PERIPH: Periph = Periph::GpioK;
pub const HWID_PORT_BASE: usize = GPIOK;
pub const HWID_PINS: u8 = GPIO4 | GPIO5 | GPIO6 | GPIO7;

// --- Target JTAG / SWD / Reset & Level Shifter Direction (Port A & C) ------

pub const JTAG_PORT_PERIPH: Periph = Periph::GpioA;
pub const JTAG_PORT_BASE: usize = GPIOA;
pub const JTAG_TCK_PIN: u8 = GPIO2;
pub const JTAG_TMS_PIN: u8 = GPIO3;
pub const JTAG_TDO_PIN: u8 = GPIO4;
pub const JTAG_TDI_PIN: u8 = GPIO5;
pub const TARGET_SRST_PIN: u8 = GPIO6;
pub const TMS_DIR_PORT_PERIPH: Periph = Periph::GpioC;
pub const TMS_DIR_PORT_BASE: usize = GPIOC;
pub const TMS_DIR_PIN: u8 = GPIO5;

// --- USB3300-EZK External ULPI High-Speed PHY pins -------------------------

pub const ULPI_CTRL_PORT_BASE: usize = GPIOB;
pub const ULPI_STP_PIN: u8 = GPIO2;
pub const ULPI_CLK_PIN: u8 = GPIO3;
pub const ULPI_DATA_LO_BASE: usize = GPIOL;
pub const ULPI_DATA_LO_PINS: u8 = GPIO0 | GPIO1 | GPIO2 | GPIO3 | GPIO4 | GPIO5;
pub const ULPI_DATA_HI_BASE: usize = GPIOP;
pub const ULPI_NXT_PIN: u8 = GPIO2;
pub const ULPI_DIR_PIN: u8 = GPIO3;
pub const ULPI_D7_PIN: u8 = GPIO4;
pub const ULPI_D6_PIN: u8 = GPIO5;
pub const ULPI_HI_PINS: u8 = ULPI_NXT_PIN | ULPI_DIR_PIN | ULPI_D7_PIN | ULPI_D6_PIN;

// --- EnergyTrace HDR (ADS127L01 + TS3A24159 / TS3A4751 analog switches) ----

pub const ET_SSI_PERIPH: Periph = Periph::Ssi1;
pub const ET_SSI_BASE: usize = SSI1_BASE;
pub const ET_DRDY_PORT_BASE: usize = GPIOB;
pub const ET_DRDY_PIN: u8 = GPIO4;
pub const ET_SCLK_PORT_BASE: usize = GPIOB;
pub const ET_SCLK_PIN: u8 = GPIO5;
pub const ET_DATA_PORT_BASE: usize = GPIOE;
pub const ET_DIN_PIN: u8 = GPIO4;
pub const ET_DOUT_PIN: u8 = GPIO5;

pub const ET_SW_PORT_BASE: usize = GPIOM;
/// `LOW` = bypass shunt, `HIGH` = measure through 1 ohm shunt.
pub const ET_BYPASS_PIN: u8 = GPIO0;
/// `LOW` = target `LP_VDD`, `HIGH` = isolate target for calibration.
pub const ET_CALIBRATE_PIN: u8 = GPIO1;
/// `ADS127L01 START` (`HIGH` = converting).
pub const ET_ADC_START_PIN: u8 = GPIO2;
/// `40.2 mA` cal switch (`R123 = 82 ohm`, cal idx 1).
pub const ET_CAL0_PIN: u8 = GPIO4;
/// `90.4 mA` cal switch (`R125 = 36.5 ohm`, cal idx 2).
pub const ET_CAL1_PIN: u8 = GPIO5;
pub const ET_CAL2_PORT_BASE: usize = GPIOC;
/// `1.5 mA` cal switch (`R130 = 2.2 kohm`, cal idx 4).
pub const ET_CAL2_PIN: u8 = GPIO6;
pub const ET_RESET_PORT: usize = GPION;
/// `ADS127L01 nRESET/nPWDN`.
pub const ET_ADC_NRESET_PIN: u8 = GPIO3;

// --- Application UART (CDC0 -> UART0) and Aux/SWO UART (CDC1 -> UART7) -----

pub const APP_UART_PERIPH: Periph = Periph::Uart0;
pub const APP_UART_BASE: usize = UART0_BASE;
pub const APP_UART_PORT_BASE: usize = GPIOA;
pub const APP_UART_RX_PIN: u8 = GPIO0;
pub const APP_UART_TX_PIN: u8 = GPIO1;
pub const AUX_UART_PERIPH: Periph = Periph::Uart7;
pub const AUX_UART_BASE: usize = UART7_BASE;
pub const AUX_UART_PORT_BASE: usize = GPIOC;
pub const AUX_UART_RX_PIN: u8 = GPIO4;

// --- Target Aux GPIOs (PF0..PF2) & U49 SN74AVC4T245 directions (PJ0..PJ1) --

pub const AUX_GPIO_PORT_BASE: usize = GPIOF;
pub const AUX_GPIO3_PIN: u8 = GPIO0;
pub const AUX_GPIO1_PIN: u8 = GPIO1;
pub const AUX_GPIO2_PIN: u8 = GPIO2;
pub const AUX_GPIO_ALL_PINS: u8 = AUX_GPIO3_PIN | AUX_GPIO1_PIN | AUX_GPIO2_PIN;
pub const AUX_DIR_PORT_BASE: usize = GPIOJ;
pub const AUX_DIR_GPIO1_PIN: u8 = GPIO0;
pub const AUX_DIR_GPIO2_PIN: u8 = GPIO1;
pub const AUX_DIR_ALL_PINS: u8 = AUX_DIR_GPIO1_PIN | AUX_DIR_GPIO2_PIN;

// --- Runtime BSP state -----------------------------------------------------

static ACTUAL_SYS_CLOCK_HZ: AtomicU32 = AtomicU32::new(systemcontrol::PIOSC_HZ);
static FLASH_SIZE_BYTES: AtomicU32 = AtomicU32::new(0);
static CONFIG_FLASH_ADDR: AtomicU32 = AtomicU32::new(0x000F_C000);
static HW_VERSION: AtomicU16 = AtomicU16::new(0);
static HAS_ULPI_PHY: AtomicBool = AtomicBool::new(false);
static UPTIME_MS: AtomicU32 = AtomicU32::new(0);

#[exception]
fn SysTick() {
    UPTIME_MS.fetch_add(1, Ordering::Relaxed);
}

fn init_systick(sysclk_hz: u32) {
    unsafe {
        let mut cp = cortex_m::Peripherals::steal();
        cp.SCB.set_priority(SystemHandler::SysTick, nvic_prio(3));
        cp.SYST.set_clock_source(SystClkSource::Core);
        cp.SYST.set_reload((sysclk_hz / 1000).saturating_sub(1));
        cp.SYST.clear_current();
        cp.SYST.enable_interrupt();
        cp.SYST.enable_counter();
        cortex_m::interrupt::enable();
    }
}

fn init_leds() {
    systemcontrol::periph_enable_and_wait(LED_PORT_PERIPH);
    gpio::mode_setup(LED_PORT_BASE, Mode::Output, Pull::None, LED_ALL_PINS);
    gpio::set_output_options(
        LED_PORT_BASE,
        OutputType::PushPull,
        DriveStrength::Ma8,
        SlewCtl::Disable,
        LED_ALL_PINS,
    );
    led_green_set(false);
    led_red_set(false);
}

fn detect_ulpi_phy() {
    // Probe USB3300-EZK presence on PP2 (USBNXT): configure with weak pull-up.
    // An idle USB3300 actively drives USBNXT LOW; unpopulated boards read HIGH.
    gpio::mode_setup(ULPI_DATA_HI_BASE, Mode::Input, Pull::Up, ULPI_NXT_PIN);
    delay_us(10);

    let nxt_val = gpio::get(ULPI_DATA_HI_BASE, ULPI_NXT_PIN);
    HAS_ULPI_PHY.store(nxt_val == 0, Ordering::Relaxed);
}

fn detect_hw_version() {
    gpio::mode_setup(HWID_PORT_BASE, Mode::Input, Pull::Up, HWID_PINS);
    delay_us(10);

    let strap_nibble = (u16::from(gpio::get(HWID_PORT_BASE, HWID_PINS)) >> 4) & 0x0F;
    HW_VERSION.store(0x0020 | strap_nibble, Ordering::Relaxed);
}

fn init_safe_defaults() {
    // Release target nSRST (PA6) high with weak pull-up
    gpio::mode_setup(JTAG_PORT_BASE, Mode::Output, Pull::Up, TARGET_SRST_PIN);
    gpio::set_output_options(
        JTAG_PORT_BASE,
        OutputType::PushPull,
        DriveStrength::Ma8,
        SlewCtl::Disable,
        TARGET_SRST_PIN,
    );
    srst_set(false);

    // Set TMS level-shifter direction (PC5) high (output) as default
    gpio::mode_setup(TMS_DIR_PORT_BASE, Mode::Output, Pull::None, TMS_DIR_PIN);
    gpio::set_output_options(
        TMS_DIR_PORT_BASE,
        OutputType::PushPull,
        DriveStrength::Ma8,
        SlewCtl::Disable,
        TMS_DIR_PIN,
    );
    gpio::set(TMS_DIR_PORT_BASE, TMS_DIR_PIN);

    // Safe defaults for EnergyTrace HDR analog front-end:
    //   - PM0 (ET_BYPASS)    = LOW  (1 ohm shunt bypassed; low-impedance supply)
    //   - PM1 (ET_CALIBRATE) = LOW  (target LP_VDD connected, cal bank disconnected)
    //   - PM2 (ADS START)    = LOW  (ADC idle)
    //   - PM4/PM5/PC6 (CAL)  = LOW  (all calibration resistors disconnected)
    //   - PN3 (ADS nRESET)   = HIGH (ADC held out of reset)
    let et_portm_pins =
        ET_BYPASS_PIN | ET_CALIBRATE_PIN | ET_ADC_START_PIN | ET_CAL0_PIN | ET_CAL1_PIN;
    gpio::mode_setup(ET_SW_PORT_BASE, Mode::Output, Pull::None, et_portm_pins);
    gpio::clear(ET_SW_PORT_BASE, et_portm_pins);

    gpio::mode_setup(ET_CAL2_PORT_BASE, Mode::Output, Pull::None, ET_CAL2_PIN);
    gpio::clear(ET_CAL2_PORT_BASE, ET_CAL2_PIN);

    gpio::mode_setup(ET_RESET_PORT, Mode::Output, Pull::None, ET_ADC_NRESET_PIN);
    gpio::set(ET_RESET_PORT, ET_ADC_NRESET_PIN);
}

/// Initializes clocks, GPIO ports, board detection, safe defaults, and 1 kHz `SysTick`.
pub fn init() {
    let sysclk_hz =
        systemcontrol::clock_setup_pll(OscSrc::Mosc, Xtal::Mhz16, Vco::Mhz480, SYS_CLOCK_HZ);
    ACTUAL_SYS_CLOCK_HZ.store(sysclk_hz, Ordering::Relaxed);

    let flash_size = flash::get_size();
    FLASH_SIZE_BYTES.store(flash_size, Ordering::Relaxed);
    let sector_size = flash::get_sector_size();
    if flash_size > sector_size {
        CONFIG_FLASH_ADDR.store(flash_size - sector_size, Ordering::Relaxed);
    }

    init_leds();

    const GPIO_PERIPHS: [Periph; 12] = [
        Periph::GpioA,
        Periph::GpioB,
        Periph::GpioC,
        Periph::GpioE,
        Periph::GpioF,
        Periph::GpioJ,
        Periph::GpioK,
        Periph::GpioL,
        Periph::GpioM,
        Periph::GpioN,
        Periph::GpioP,
        Periph::GpioQ,
    ];
    for periph in GPIO_PERIPHS {
        systemcontrol::periph_enable_and_wait(periph);
    }

    detect_ulpi_phy();
    detect_hw_version();
    init_safe_defaults();
    init_systick(sysclk_hz);
}

#[inline]
pub fn get_sys_clock_hz() -> u32 {
    ACTUAL_SYS_CLOCK_HZ.load(Ordering::Relaxed)
}

#[inline]
pub fn get_flash_size_bytes() -> u32 {
    FLASH_SIZE_BYTES.load(Ordering::Relaxed)
}

#[inline]
pub fn get_hw_version() -> u16 {
    HW_VERSION.load(Ordering::Relaxed)
}

#[inline]
pub fn has_ulpi_phy() -> bool {
    HAS_ULPI_PHY.load(Ordering::Relaxed)
}

/// Reads the 8-character factory ASCII serial number from the preserved config sector.
pub fn read_serial() -> [u8; SERIAL_LEN] {
    let base = CONFIG_FLASH_ADDR.load(Ordering::Relaxed) as usize;
    let mut serial = [0u8; SERIAL_LEN];
    let mut valid = true;

    for (i, slot) in serial.iter_mut().enumerate() {
        let ch = unsafe { read_volatile((base + i) as *const u8) };
        if !(0x20..=0x7E).contains(&ch) {
            valid = false;
            break;
        }
        *slot = ch;
    }

    if !valid {
        serial.copy_from_slice(b"NOserial");
    }
    serial
}

/// Reads the factory probe configuration word from `config_flash_addr + 0x10`.
pub fn read_config_word() -> u32 {
    let addr = (CONFIG_FLASH_ADDR.load(Ordering::Relaxed) + CONFIG_WORD_OFFSET) as usize;
    let word = unsafe { read_volatile(addr as *const u32) };
    if (word & 0xFFFF_0000) != 0xAA55_0000 {
        CONFIG_STD
    } else {
        word
    }
}

#[inline]
pub fn led_green_set(on: bool) {
    gpio::write_pins(
        LED_PORT_BASE,
        LED_GREEN_PIN,
        if on { LED_GREEN_PIN } else { 0 },
    );
}

#[inline]
pub fn led_red_set(on: bool) {
    gpio::write_pins(LED_PORT_BASE, LED_RED_PIN, if on { LED_RED_PIN } else { 0 });
}

#[inline]
pub fn srst_set(assert_low: bool) {
    gpio::write_pins(
        JTAG_PORT_BASE,
        TARGET_SRST_PIN,
        if assert_low { 0 } else { TARGET_SRST_PIN },
    );
}

#[inline]
pub fn srst_get() -> bool {
    gpio::get(JTAG_PORT_BASE, TARGET_SRST_PIN) == 0
}

#[inline]
pub fn get_uptime_ms() -> u32 {
    UPTIME_MS.load(Ordering::Relaxed)
}

pub fn delay_ms(mut ms: u32) {
    let cycles_per_ms = get_sys_clock_hz() / 3_000;
    while ms > 0 {
        systemcontrol::delay(cycles_per_ms);
        ms -= 1;
    }
}

pub fn delay_us(us: u32) {
    let cycles_per_us = get_sys_clock_hz() / 3_000_000;
    if us > 0 && cycles_per_us > 0 {
        systemcontrol::delay(us.saturating_mul(cycles_per_us));
    }
}
