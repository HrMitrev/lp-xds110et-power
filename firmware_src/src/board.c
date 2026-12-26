/*
 * board.c - LP-XDS110ET Board Support Package implementation (libopencm3).
 *
 * Configures system clock, GPIO peripherals, board hardware ID detection,
 * USB3300 ULPI PHY presence detection, status LEDs, target nSRST, and safe
 * default states for the EnergyTrace analog front-end switches.
 */

#include <string.h>

#include <libopencm3/cm3/cortex.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/cm3/systick.h>
#include <libopencm3/msp432/e4/flash.h>
#include <libopencm3/msp432/e4/gpio.h>
#include <libopencm3/msp432/e4/systemcontrol.h>

#include "board_lp_xds110et.h"

typedef struct {
    uint32_t sys_clock_hz;
    uint32_t flash_size_bytes;
    uint32_t config_flash_addr;
    uint16_t hw_version;
    bool has_ulpi_phy;
    volatile uint32_t uptime_ms;
} board_state_t;

static board_state_t s_board = {
    .config_flash_addr = 0x000FC000U,
};

void sys_tick_handler(void)
{
    s_board.uptime_ms++;
}

static void board_init_systick(void)
{
    systick_set_clocksource(STK_CSR_CLKSOURCE_AHB);
    systick_set_reload((s_board.sys_clock_hz / 1000U) - 1U);
    systick_clear();
    systick_interrupt_enable();
    systick_counter_enable();
    cm_enable_interrupts();
}

static void board_init_leds(void)
{
    sysctl_periph_enable_and_wait(BOARD_LED_PORT_PERIPH);
    gpio_mode_setup(BOARD_LED_PORT_BASE, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, BOARD_LED_ALL_PINS);
    gpio_set_output_options(
        BOARD_LED_PORT_BASE, GPIO_OTYPE_PP, GPIO_DRIVE_8MA, GPIO_SLEW_CTL_DISABLE, BOARD_LED_ALL_PINS);
    board_led_green_set(false);
    board_led_red_set(false);
}

static void board_detect_ulpi_phy(void)
{
    /*
     * Probe USB3300-EZK presence on PP2 (USBNXT): configure with weak pull-up.
     * An idle USB3300 actively drives USBNXT LOW; unpopulated boards read HIGH.
     */
    gpio_mode_setup(BOARD_ULPI_DATA_HI_BASE, GPIO_MODE_INPUT, GPIO_PUPD_PULLUP, BOARD_ULPI_NXT_PIN);
    board_delay_us(10U);

    uint8_t nxt_val = gpio_get(BOARD_ULPI_DATA_HI_BASE, BOARD_ULPI_NXT_PIN);
    s_board.has_ulpi_phy = (nxt_val == 0U);
}

static void board_detect_hw_version(void)
{
    gpio_mode_setup(BOARD_HWID_PORT_BASE, GPIO_MODE_INPUT, GPIO_PUPD_PULLUP, BOARD_HWID_PINS);
    board_delay_us(10U);

    uint32_t strap_nibble = ((uint32_t)gpio_get(BOARD_HWID_PORT_BASE, BOARD_HWID_PINS) >> 4U) & 0x0FU;
    s_board.hw_version = (uint16_t)(0x20U | strap_nibble);
}

static void board_init_safe_defaults(void)
{
    /* Release target nSRST (PA6) high with weak pull-up */
    gpio_mode_setup(BOARD_JTAG_PORT_BASE, GPIO_MODE_OUTPUT, GPIO_PUPD_PULLUP, BOARD_TARGET_SRST_PIN);
    gpio_set_output_options(
        BOARD_JTAG_PORT_BASE, GPIO_OTYPE_PP, GPIO_DRIVE_8MA, GPIO_SLEW_CTL_DISABLE, BOARD_TARGET_SRST_PIN);
    board_srst_set(false);

    /* Set TMS level-shifter direction (PC5) high (output) as default */
    gpio_mode_setup(BOARD_TMS_DIR_PORT_BASE, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, BOARD_TMS_DIR_PIN);
    gpio_set_output_options(
        BOARD_TMS_DIR_PORT_BASE, GPIO_OTYPE_PP, GPIO_DRIVE_8MA, GPIO_SLEW_CTL_DISABLE, BOARD_TMS_DIR_PIN);
    gpio_set(BOARD_TMS_DIR_PORT_BASE, BOARD_TMS_DIR_PIN);

    /*
     * Safe defaults for EnergyTrace HDR analog front-end:
     *   - PM0 (ET_BYPASS)    = LOW  (1 ohm shunt bypassed; low-impedance supply)
     *   - PM1 (ET_CALIBRATE) = LOW  (target LP_VDD connected, cal bank disconnected)
     *   - PM2 (ADS START)    = LOW  (ADC idle)
     *   - PM4/PM5/PC6 (CAL)  = LOW  (all calibration resistors disconnected)
     *   - PN3 (ADS nRESET)   = HIGH (ADC held out of reset)
     */
    const uint8_t et_portm_pins =
        BOARD_ET_BYPASS_PIN | BOARD_ET_CALIBRATE_PIN | BOARD_ET_ADC_START_PIN | BOARD_ET_CAL0_PIN | BOARD_ET_CAL1_PIN;
    gpio_mode_setup(BOARD_ET_SW_PORT_BASE, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, et_portm_pins);
    gpio_clear(BOARD_ET_SW_PORT_BASE, et_portm_pins);

    gpio_mode_setup(BOARD_ET_CAL2_PORT_BASE, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, BOARD_ET_CAL2_PIN);
    gpio_clear(BOARD_ET_CAL2_PORT_BASE, BOARD_ET_CAL2_PIN);

    gpio_mode_setup(BOARD_ET_RESET_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, BOARD_ET_ADC_NRESET_PIN);
    gpio_set(BOARD_ET_RESET_PORT, BOARD_ET_ADC_NRESET_PIN);
}

void board_init(void)
{
    s_board.sys_clock_hz =
        sysctl_clock_setup_pll(SYSCTL_OSC_MOSC, SYSCTL_XTAL_16MHZ, SYSCTL_VCO_480MHZ, BOARD_SYS_CLOCK_HZ);

    s_board.flash_size_bytes = flash_get_size();
    uint32_t sector_size = flash_get_sector_size();
    if (s_board.flash_size_bytes > sector_size) {
        s_board.config_flash_addr = s_board.flash_size_bytes - sector_size;
    }

    board_init_leds();

    /* Enable all GPIO ports used on LP-XDS110ET */
    static const enum msp432_periph gpio_periphs[] = {
        PERIPH_GPIOA,
        PERIPH_GPIOB,
        PERIPH_GPIOC,
        PERIPH_GPIOE,
        PERIPH_GPIOF,
        PERIPH_GPIOJ,
        PERIPH_GPIOK,
        PERIPH_GPIOL,
        PERIPH_GPIOM,
        PERIPH_GPION,
        PERIPH_GPIOP,
        PERIPH_GPIOQ,
    };

    for (uint32_t i = 0U; i < (sizeof(gpio_periphs) / sizeof(gpio_periphs[0])); i++) {
        sysctl_periph_enable_and_wait(gpio_periphs[i]);
    }

    board_detect_ulpi_phy();
    board_detect_hw_version();
    board_init_safe_defaults();
    board_init_systick();
}

uint32_t board_get_sys_clock_hz(void)
{
    return s_board.sys_clock_hz;
}

uint32_t board_get_flash_size_bytes(void)
{
    return s_board.flash_size_bytes;
}

uint16_t board_get_hw_version(void)
{
    return s_board.hw_version;
}

bool board_has_ulpi_phy(void)
{
    return s_board.has_ulpi_phy;
}

void board_read_serial(char out_serial[BOARD_SERIAL_LEN + 1U])
{
    const char *flash_serial = (const char *)s_board.config_flash_addr;
    bool valid = true;

    for (uint32_t i = 0U; i < BOARD_SERIAL_LEN; i++) {
        uint8_t ch = (uint8_t)flash_serial[i];
        if ((ch < 0x20U) || (ch > 0x7EU)) {
            valid = false;
            break;
        }
        out_serial[i] = (char)ch;
    }

    if (!valid) {
        memcpy(out_serial, "NOserial", BOARD_SERIAL_LEN);
    }
    out_serial[BOARD_SERIAL_LEN] = '\0';
}

uint32_t board_read_config_word(void)
{
    const uint32_t *config_word_ptr = (const uint32_t *)(s_board.config_flash_addr + BOARD_CONFIG_WORD_OFFSET);
    uint32_t word = *config_word_ptr;

    if ((word & 0xFFFF0000U) != 0xAA550000U) {
        return BOARD_CONFIG_STD;
    }
    return word;
}

void board_led_green_set(bool on)
{
    gpio_write_pins(BOARD_LED_PORT_BASE, BOARD_LED_GREEN_PIN, on ? BOARD_LED_GREEN_PIN : 0U);
}

void board_led_red_set(bool on)
{
    gpio_write_pins(BOARD_LED_PORT_BASE, BOARD_LED_RED_PIN, on ? BOARD_LED_RED_PIN : 0U);
}

void board_srst_set(bool assert_low)
{
    gpio_write_pins(BOARD_JTAG_PORT_BASE, BOARD_TARGET_SRST_PIN, assert_low ? 0U : BOARD_TARGET_SRST_PIN);
}

bool board_srst_get(void)
{
    return gpio_get(BOARD_JTAG_PORT_BASE, BOARD_TARGET_SRST_PIN) == 0U;
}

uint32_t board_get_uptime_ms(void)
{
    return s_board.uptime_ms;
}

void board_delay_ms(uint32_t ms)
{
    /* sysctl_delay executes 3 CPU cycles per iteration */
    uint32_t cycles_per_ms = s_board.sys_clock_hz / 3000U;
    while (ms > 0U) {
        sysctl_delay(cycles_per_ms);
        ms--;
    }
}

void board_delay_us(uint32_t us)
{
    uint32_t cycles_per_us = s_board.sys_clock_hz / 3000000U;
    if ((us > 0U) && (cycles_per_us > 0U)) {
        sysctl_delay(us * cycles_per_us);
    }
}
