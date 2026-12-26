/*
 * board_lp_xds110et.h - LP-XDS110ET (MCU101 Rev B) Board Support Package.
 *
 * Pinout and peripheral assignments verified against docs/LP-XDS110ET_SCH.pdf
 * and rev-eng/HARDWARE_MAP.md. All hardware access uses libopencm3.
 */

#ifndef BOARD_LP_XDS110ET_H
#define BOARD_LP_XDS110ET_H

#include <stdbool.h>
#include <stdint.h>

#include <libopencm3/msp432/e4/gpio.h>
#include <libopencm3/msp432/e4/memorymap.h>
#include <libopencm3/msp432/e4/systemcontrol.h>

/* System clock configuration (16 MHz crystal Y3 -> 480 MHz VCO -> 120 MHz SYSCLK) */
#define BOARD_SYS_CLOCK_HZ 120000000U

/* MSP432E4 implements 3 NVIC priority bits in [7:5] */
#define BOARD_NVIC_PRIO_BITS 3U
#define BOARD_NVIC_PRIO(lvl) ((uint8_t)((uint32_t)(lvl) << (8U - BOARD_NVIC_PRIO_BITS)))

/* Expected hardware version ID for LP-XDS110ET (0x20 | PK7..PK4 strap = 0x23) */
#define BOARD_HW_VERSION_LP_XDS110ET 0x0023U
#define BOARD_TARGET_VCC_MV          3300U

/* Flash config / serial block layout (last 16 KiB flash sector) */
#define BOARD_SERIAL_LEN          8U
#define BOARD_CONFIG_WORD_OFFSET  0x10U
#define BOARD_CONFIG_STD          0xAA550001U
#define BOARD_CONFIG_DRAG_DROP    0xAA550002U
#define BOARD_CONFIG_CMSIS_DAP_V2 0xAA550004U

/* Status LEDs on Port D (active-high on LP-XDS110ET: CR4 Red = PD2, CR5 Green = PD3) */
#define BOARD_LED_PORT_PERIPH PERIPH_GPIOD
#define BOARD_LED_PORT_BASE   GPIOD
#define BOARD_LED_RED_PIN     GPIO2
#define BOARD_LED_GREEN_PIN   GPIO3
#define BOARD_LED_ALL_PINS    (BOARD_LED_RED_PIN | BOARD_LED_GREEN_PIN)

/* 4-bit Hardware ID resistor straps (PK4..PK7) */
#define BOARD_HWID_PORT_PERIPH PERIPH_GPIOK
#define BOARD_HWID_PORT_BASE   GPIOK
#define BOARD_HWID_PINS        (GPIO4 | GPIO5 | GPIO6 | GPIO7)

/* Target JTAG / SWD / Reset & Level Shifter Direction (Port A & Port C) */
#define BOARD_JTAG_PORT_PERIPH    PERIPH_GPIOA
#define BOARD_JTAG_PORT_BASE      GPIOA
#define BOARD_JTAG_TCK_PIN        GPIO2
#define BOARD_JTAG_TMS_PIN        GPIO3
#define BOARD_JTAG_TDO_PIN        GPIO4
#define BOARD_JTAG_TDI_PIN        GPIO5
#define BOARD_TARGET_SRST_PIN     GPIO6
#define BOARD_TMS_DIR_PORT_PERIPH PERIPH_GPIOC
#define BOARD_TMS_DIR_PORT_BASE   GPIOC
#define BOARD_TMS_DIR_PIN         GPIO5

/* USB3300-EZK External ULPI High-Speed PHY pins */
#define BOARD_ULPI_CTRL_PORT_BASE GPIOB
#define BOARD_ULPI_STP_PIN        GPIO2
#define BOARD_ULPI_CLK_PIN        GPIO3
#define BOARD_ULPI_DATA_LO_BASE   GPIOL
#define BOARD_ULPI_DATA_LO_PINS   (GPIO0 | GPIO1 | GPIO2 | GPIO3 | GPIO4 | GPIO5)
#define BOARD_ULPI_DATA_HI_BASE   GPIOP
#define BOARD_ULPI_NXT_PIN        GPIO2
#define BOARD_ULPI_DIR_PIN        GPIO3
#define BOARD_ULPI_D7_PIN         GPIO4
#define BOARD_ULPI_D6_PIN         GPIO5
#define BOARD_ULPI_HI_PINS        (BOARD_ULPI_NXT_PIN | BOARD_ULPI_DIR_PIN | BOARD_ULPI_D7_PIN | BOARD_ULPI_D6_PIN)

/* EnergyTrace HDR (ADS127L01 + TS3A24159 / TS3A4751 analog switches) */
#define BOARD_ET_SSI_PERIPH     PERIPH_SSI1
#define BOARD_ET_SSI_BASE       SSI1_BASE
#define BOARD_ET_DRDY_PORT_BASE GPIOB
#define BOARD_ET_DRDY_PIN       GPIO4
#define BOARD_ET_SCLK_PORT_BASE GPIOB
#define BOARD_ET_SCLK_PIN       GPIO5
#define BOARD_ET_DATA_PORT_BASE GPIOE
#define BOARD_ET_DIN_PIN        GPIO4
#define BOARD_ET_DOUT_PIN       GPIO5

#define BOARD_ET_SW_PORT_BASE   GPIOM
#define BOARD_ET_BYPASS_PIN     GPIO0 /* LOW = bypass shunt, HIGH = measure through 1 ohm shunt */
#define BOARD_ET_CALIBRATE_PIN  GPIO1 /* LOW = target LP_VDD, HIGH = isolate target for calibration */
#define BOARD_ET_ADC_START_PIN  GPIO2 /* ADS127L01 START (HIGH = converting) */
#define BOARD_ET_CAL0_PIN       GPIO4 /* 40.2 mA cal switch (R123 = 82 ohm, cal idx 1) */
#define BOARD_ET_CAL1_PIN       GPIO5 /* 90.4 mA cal switch (R125 = 36.5 ohm, cal idx 2) */
#define BOARD_ET_CAL2_PORT_BASE GPIOC
#define BOARD_ET_CAL2_PIN       GPIO6 /* 1.5 mA cal switch (R130 = 2.2 kohm, cal idx 4) */
#define BOARD_ET_RESET_PORT     GPION
#define BOARD_ET_ADC_NRESET_PIN GPIO3 /* ADS127L01 nRESET/nPWDN */

/* Application UART (CDC0 -> UART0) and Aux/SWO UART (CDC1 -> UART7, RX-only) */
#define BOARD_APP_UART_PERIPH    PERIPH_UART0
#define BOARD_APP_UART_BASE      UART0_BASE
#define BOARD_APP_UART_PORT_BASE GPIOA
#define BOARD_APP_UART_RX_PIN    GPIO0 /* PA0: XDS_RX (U0RX) */
#define BOARD_APP_UART_TX_PIN    GPIO1 /* PA1: XDS_TX (U0TX) */
#define BOARD_AUX_UART_PERIPH    PERIPH_UART7
#define BOARD_AUX_UART_BASE      UART7_BASE
#define BOARD_AUX_UART_PORT_BASE GPIOC
#define BOARD_AUX_UART_RX_PIN    GPIO4 /* PC4: XDS_SWO (U7RX; PC5 is XDS_TMS_DIR) */

/* Target Aux GPIOs (PF0..PF2) & U49 SN74AVC4T245 direction controls (PJ0..PJ1) */
#define BOARD_AUX_GPIO_PORT_BASE GPIOF
#define BOARD_AUX_GPIO3_PIN      GPIO0 /* PF0: XDS_GPIO3 (U8 fixed A->B output) */
#define BOARD_AUX_GPIO1_PIN      GPIO1 /* PF1: XDS_GPIO1 (U49 bidir, dir=PJ0) */
#define BOARD_AUX_GPIO2_PIN      GPIO2 /* PF2: XDS_GPIO2 (U49 bidir, dir=PJ1) */
#define BOARD_AUX_GPIO_ALL_PINS  (BOARD_AUX_GPIO3_PIN | BOARD_AUX_GPIO1_PIN | BOARD_AUX_GPIO2_PIN)
#define BOARD_AUX_DIR_PORT_BASE  GPIOJ
#define BOARD_AUX_DIR_GPIO1_PIN  GPIO0 /* PJ0: XDS_DIR_GPIO1 (HIGH=A->B out, LOW=B->A in) */
#define BOARD_AUX_DIR_GPIO2_PIN  GPIO1 /* PJ1: XDS_DIR_GPIO2 (HIGH=A->B out, LOW=B->A in) */
#define BOARD_AUX_DIR_ALL_PINS   (BOARD_AUX_DIR_GPIO1_PIN | BOARD_AUX_DIR_GPIO2_PIN)

/* BSP API */
void board_init(void);
uint32_t board_get_sys_clock_hz(void);
uint32_t board_get_flash_size_bytes(void);
uint16_t board_get_hw_version(void);
bool board_has_ulpi_phy(void);
void board_read_serial(char out_serial[BOARD_SERIAL_LEN + 1U]);
uint32_t board_read_config_word(void);

void board_led_green_set(bool on);
void board_led_red_set(bool on);

void board_srst_set(bool assert_low);
bool board_srst_get(void);
uint32_t board_get_uptime_ms(void);
void board_delay_ms(uint32_t ms);
void board_delay_us(uint32_t us);

/* Shared little-endian wire serialization helpers */
static inline uint16_t read_u16le(const uint8_t *src)
{
    return (uint16_t)src[0] | ((uint16_t)src[1] << 8U);
}

static inline uint32_t read_u32le(const uint8_t *src)
{
    return (uint32_t)src[0] | ((uint32_t)src[1] << 8U) | ((uint32_t)src[2] << 16U) | ((uint32_t)src[3] << 24U);
}

static inline void write_u16le(uint8_t *dst, uint16_t val)
{
    dst[0] = (uint8_t)(val & 0xFFU);
    dst[1] = (uint8_t)((val >> 8U) & 0xFFU);
}

static inline void write_u32le(uint8_t *dst, uint32_t val)
{
    dst[0] = (uint8_t)(val & 0xFFU);
    dst[1] = (uint8_t)((val >> 8U) & 0xFFU);
    dst[2] = (uint8_t)((val >> 16U) & 0xFFU);
    dst[3] = (uint8_t)((val >> 24U) & 0xFFU);
}

static inline void write_i32le(uint8_t *dst, int32_t val)
{
    write_u32le(dst, (uint32_t)val);
}

#endif /* BOARD_LP_XDS110ET_H */
