/*
 * swd.c - ARM ADIv5.2 Serial Wire Debug (SWD) bit-bang engine for LP-XDS110ET.
 *
 * Uses libopencm3 MSP432E4 bit-masked GPIO_DATA() writes and GPIO_DIR() for
 * high-speed single-instruction SWCLK/SWDIO toggling (up to ~10 MHz) with
 * calibrated cycle pacing for exact SWCLK frequency control.
 */

#include "swd.h"

#include <stddef.h>

#include <libopencm3/cm3/cortex.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/msp432/e4/gpio.h>

#include "board_lp_xds110et.h"

/* Bit-masked MSP432E4 GPIO data register lvalues (single-instruction access) */
#define SWD_DATA_TCK     (GPIO_DATA(BOARD_JTAG_PORT_BASE)[BOARD_JTAG_TCK_PIN])
#define SWD_DATA_TMS     (GPIO_DATA(BOARD_JTAG_PORT_BASE)[BOARD_JTAG_TMS_PIN])
#define SWD_DATA_TCK_TMS (GPIO_DATA(BOARD_JTAG_PORT_BASE)[BOARD_JTAG_TCK_PIN | BOARD_JTAG_TMS_PIN])
#define SWD_DATA_TMS_DIR (GPIO_DATA(BOARD_TMS_DIR_PORT_BASE)[BOARD_TMS_DIR_PIN])

/* Fixed loop + GPIO overhead per SWCLK half-cycle at 120 MHz (-O2 fast path) */
#define SWD_GPIO_OVERHEAD_CYCLES 6U
#define SWD_DELAY_LOOP_CYCLES    4U
#define SWD_DEFAULT_CLOCK_HZ     1000000U

typedef struct {
    uint32_t half_loops;
    uint8_t turnaround;
    bool data_phase;
    uint8_t idle_cycles;
} swd_state_t;

static swd_state_t s_swd = {
    .half_loops = 13U,
    .turnaround = 1U,
    .data_phase = false,
    .idle_cycles = 0U,
};

static inline __attribute__((always_inline)) void swd_delay_half(uint32_t loops)
{
    for (uint32_t i = 0U; i < loops; i++) {
        cm_nop();
    }
}

static inline __attribute__((always_inline)) uint32_t swd_parity32(uint32_t val)
{
    val ^= val >> 16U;
    val ^= val >> 8U;
    val ^= val >> 4U;
    val &= 0x0FU;
    return (0x6996U >> val) & 1U;
}

static inline __attribute__((always_inline)) void swd_clk_low(void)
{
    SWD_DATA_TCK = 0U;
}

static inline __attribute__((always_inline)) void swd_dio_write(uint32_t bit)
{
    SWD_DATA_TMS = (bit != 0U) ? BOARD_JTAG_TMS_PIN : 0U;
}

static inline __attribute__((always_inline)) void swd_dio_dir_out(void)
{
    /* Switch U10 TMS_DIR HIGH (A->B) BEFORE enabling MCU output on PA3 */
    SWD_DATA_TMS_DIR = BOARD_TMS_DIR_PIN;
    GPIO_DIR(BOARD_JTAG_PORT_BASE) |= BOARD_JTAG_TMS_PIN;
}

static inline __attribute__((always_inline)) void swd_dio_dir_in(void)
{
    /* Release PA3 to input BEFORE switching U10 TMS_DIR LOW (B->A) */
    GPIO_DIR(BOARD_JTAG_PORT_BASE) &= ~BOARD_JTAG_TMS_PIN;
    SWD_DATA_TMS_DIR = 0U;
}

static inline __attribute__((always_inline)) void swd_write_bit(uint32_t bit, uint32_t loops)
{
    uint32_t dio = (bit != 0U) ? BOARD_JTAG_TMS_PIN : 0U;
    SWD_DATA_TCK_TMS = dio;
    swd_delay_half(loops);
    SWD_DATA_TCK_TMS = dio | BOARD_JTAG_TCK_PIN;
    swd_delay_half(loops);
}

static inline __attribute__((always_inline)) uint32_t swd_read_bit(uint32_t loops)
{
    SWD_DATA_TCK = 0U;
    if (loops == 0U) {
        /* ~30 ns settling margin for U10 level shifter & target T_do at max speed */
        cm_nop();
        cm_nop();
        cm_nop();
    } else {
        swd_delay_half(loops);
    }
    uint32_t bit = (SWD_DATA_TMS != 0U) ? 1U : 0U;
    SWD_DATA_TCK = BOARD_JTAG_TCK_PIN;
    swd_delay_half(loops);
    return bit;
}

static inline __attribute__((always_inline)) void swd_clock_cycle(uint32_t loops)
{
    SWD_DATA_TCK = 0U;
    swd_delay_half(loops);
    SWD_DATA_TCK = BOARD_JTAG_TCK_PIN;
    swd_delay_half(loops);
}

/* ---- Public API ---- */

void swd_init(void)
{
    /* Enable Cortex-M4 DWT cycle counter */
    (void)dwt_enable_cycle_counter();

    s_swd.turnaround = 1U;
    s_swd.data_phase = false;
    s_swd.idle_cycles = 0U;
    swd_set_clock_hz(SWD_DEFAULT_CLOCK_HZ);
    swd_disconnect();
}

void swd_connect(void)
{
    /* Switch U10 TMS_DIR HIGH (A->B) before driving PA3 (SWDIO) as output */
    gpio_set(BOARD_TMS_DIR_PORT_BASE, BOARD_TMS_DIR_PIN);

    const uint8_t out_pins = BOARD_JTAG_TCK_PIN | BOARD_JTAG_TMS_PIN | BOARD_JTAG_TDI_PIN;
    /* Idle SWCLK LOW per ARM ADIv5 SWD spec (also prevents latching BOOT0=1 on STM32G0) */
    gpio_write_pins(BOARD_JTAG_PORT_BASE, out_pins, BOARD_JTAG_TMS_PIN | BOARD_JTAG_TDI_PIN);
    gpio_mode_setup(BOARD_JTAG_PORT_BASE, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, out_pins);
    gpio_set_output_options(BOARD_JTAG_PORT_BASE, GPIO_OTYPE_PP, GPIO_DRIVE_8MA, GPIO_SLEW_CTL_DISABLE, out_pins);

    gpio_mode_setup(BOARD_JTAG_PORT_BASE, GPIO_MODE_INPUT, GPIO_PUPD_PULLUP, BOARD_JTAG_TDO_PIN);
}

void swd_disconnect(void)
{
    const uint8_t jtag_pins = BOARD_JTAG_TCK_PIN | BOARD_JTAG_TMS_PIN | BOARD_JTAG_TDO_PIN | BOARD_JTAG_TDI_PIN;

    /* Put PA2..PA5 into high-Z input BEFORE switching U10 TMS_DIR LOW (B->A) */
    gpio_mode_setup(BOARD_JTAG_PORT_BASE, GPIO_MODE_INPUT, GPIO_PUPD_NONE, jtag_pins);
    gpio_clear(BOARD_TMS_DIR_PORT_BASE, BOARD_TMS_DIR_PIN);

    board_srst_set(false);
}

void swd_set_clock_hz(uint32_t clock_hz)
{
    if (clock_hz == 0U) {
        return;
    }

    uint32_t sys_clk = board_get_sys_clock_hz();
    uint32_t half_cycles = sys_clk / (2U * clock_hz);
    if (half_cycles > SWD_GPIO_OVERHEAD_CYCLES) {
        s_swd.half_loops = (half_cycles - SWD_GPIO_OVERHEAD_CYCLES) / SWD_DELAY_LOOP_CYCLES;
    } else {
        s_swd.half_loops = 0U;
    }
}

void swd_configure(uint8_t turnaround_cycles, bool data_phase, uint8_t idle_cycles)
{
    if ((turnaround_cycles >= 1U) && (turnaround_cycles <= 4U)) {
        s_swd.turnaround = turnaround_cycles;
    }
    s_swd.data_phase = data_phase;
    s_swd.idle_cycles = idle_cycles;
}

uint8_t swd_pins_read(void)
{
    const uint8_t read_mask =
        BOARD_JTAG_TCK_PIN | BOARD_JTAG_TMS_PIN | BOARD_JTAG_TDO_PIN | BOARD_JTAG_TDI_PIN | BOARD_TARGET_SRST_PIN;
    uint8_t raw = gpio_get(BOARD_JTAG_PORT_BASE, read_mask);
    uint8_t pins = 0U;

    if ((raw & BOARD_JTAG_TCK_PIN) != 0U) {
        pins |= SWD_PIN_SWCLK_TCK;
    }
    if ((raw & BOARD_JTAG_TMS_PIN) != 0U) {
        pins |= SWD_PIN_SWDIO_TMS;
    }
    if ((raw & BOARD_JTAG_TDI_PIN) != 0U) {
        pins |= SWD_PIN_TDI;
    }
    if ((raw & BOARD_JTAG_TDO_PIN) != 0U) {
        pins |= SWD_PIN_TDO;
    }
    if ((raw & BOARD_TARGET_SRST_PIN) != 0U) {
        pins |= SWD_PIN_NRESET;
    }
    return pins;
}

void swd_pins_write(uint8_t pin_out, uint8_t pin_sel)
{
    if ((pin_sel & SWD_PIN_SWCLK_TCK) != 0U) {
        gpio_write_pins(
            BOARD_JTAG_PORT_BASE, BOARD_JTAG_TCK_PIN, ((pin_out & SWD_PIN_SWCLK_TCK) != 0U) ? BOARD_JTAG_TCK_PIN : 0U);
    }
    if ((pin_sel & SWD_PIN_SWDIO_TMS) != 0U) {
        swd_dio_dir_out();
        gpio_write_pins(
            BOARD_JTAG_PORT_BASE, BOARD_JTAG_TMS_PIN, ((pin_out & SWD_PIN_SWDIO_TMS) != 0U) ? BOARD_JTAG_TMS_PIN : 0U);
    }
    if ((pin_sel & SWD_PIN_TDI) != 0U) {
        gpio_write_pins(
            BOARD_JTAG_PORT_BASE, BOARD_JTAG_TDI_PIN, ((pin_out & SWD_PIN_TDI) != 0U) ? BOARD_JTAG_TDI_PIN : 0U);
    }
    if ((pin_sel & SWD_PIN_NRESET) != 0U) {
        board_srst_set((pin_out & SWD_PIN_NRESET) == 0U);
    }
}

__attribute__((optimize("O2"))) void swd_sequence(uint32_t bit_count, const uint8_t *data)
{
    uint32_t loops = s_swd.half_loops;
    swd_dio_dir_out();

    uint32_t byte_val = 0U;
    for (uint32_t i = 0U; i < bit_count; i++) {
        if ((i & 7U) == 0U) {
            byte_val = *data++;
        }
        swd_write_bit(byte_val & 1U, loops);
        byte_val >>= 1U;
    }
    swd_clk_low();
}

__attribute__((optimize("O2"))) void swd_idle_cycles(uint32_t count)
{
    uint32_t loops = s_swd.half_loops;
    swd_dio_dir_out();
    for (uint32_t i = 0U; i < count; i++) {
        swd_write_bit(0U, loops);
    }
    swd_clk_low();
    swd_dio_write(0U);
}

__attribute__((optimize("O2"))) uint8_t swd_transfer(uint8_t request, uint32_t *data)
{
    uint32_t loops = s_swd.half_loops;
    uint8_t turnaround = s_swd.turnaround;

    /* 1. Build and transmit 8-bit SWD packet header (LSB first) */
    uint32_t req4 = request & 0x0FU;
    uint32_t parity = swd_parity32(req4);
    uint32_t hdr = 0x81U | (req4 << 1U) | (parity << 5U); /* Start=1, Stop=0, Park=1 */

    swd_dio_dir_out();
    for (uint32_t i = 0U; i < 8U; i++) {
        swd_write_bit(hdr & 1U, loops);
        hdr >>= 1U;
    }

    /* 2. Turnaround: Probe -> Target */
    swd_dio_dir_in();
    for (uint32_t i = 0U; i < turnaround; i++) {
        swd_clock_cycle(loops);
    }

    /* 3. Receive 3-bit ACK (LSB first) */
    uint8_t ack = 0U;
    ack |= (uint8_t)(swd_read_bit(loops) << 0U);
    ack |= (uint8_t)(swd_read_bit(loops) << 1U);
    ack |= (uint8_t)(swd_read_bit(loops) << 2U);

    if (ack == SWD_ACK_OK) {
        if ((request & SWD_REQ_RnW) != 0U) {
            /* 4a. Read 32-bit word + parity bit (LSB first) */
            uint32_t val = 0U;
            if (loops == 0U) {
                for (uint32_t i = 0U; i < 32U; i++) {
                    SWD_DATA_TCK = 0U;
                    cm_nop();
                    cm_nop();
                    cm_nop();
                    uint32_t bit = SWD_DATA_TMS;
                    SWD_DATA_TCK = BOARD_JTAG_TCK_PIN;
                    val = (val >> 1U) | (bit << 28U); /* BOARD_JTAG_TMS_PIN == bit 3 */
                }
            } else {
                for (uint32_t i = 0U; i < 32U; i++) {
                    SWD_DATA_TCK = 0U;
                    swd_delay_half(loops);
                    uint32_t bit = SWD_DATA_TMS;
                    SWD_DATA_TCK = BOARD_JTAG_TCK_PIN;
                    val = (val >> 1U) | (bit << 28U);
                    swd_delay_half(loops);
                }
            }
            uint32_t rx_parity = swd_read_bit(loops);

            /* Turnaround: Target -> Probe */
            for (uint32_t i = 0U; i < turnaround; i++) {
                swd_clock_cycle(loops);
            }
            swd_dio_dir_out();

            if (rx_parity != swd_parity32(val)) {
                ack = SWD_ACK_ERROR;
            }
            if (data != NULL) {
                *data = val;
            }
        } else {
            /* 4b. Turnaround: Target -> Probe, then write 32-bit word + parity */
            for (uint32_t i = 0U; i < turnaround; i++) {
                swd_clock_cycle(loops);
            }
            swd_dio_dir_out();

            uint32_t val = (data != NULL) ? *data : 0U;
            uint32_t tx_parity = swd_parity32(val);
            if (loops == 0U) {
                for (uint32_t i = 0U; i < 32U; i++) {
                    uint32_t dio = (val & 1U) ? BOARD_JTAG_TMS_PIN : 0U;
                    SWD_DATA_TCK_TMS = dio;
                    cm_nop();
                    cm_nop();
                    SWD_DATA_TCK_TMS = dio | BOARD_JTAG_TCK_PIN;
                    val >>= 1U;
                }
            } else {
                for (uint32_t i = 0U; i < 32U; i++) {
                    swd_write_bit(val & 1U, loops);
                    val >>= 1U;
                }
            }
            swd_write_bit(tx_parity, loops);
        }

        /* 5. Append configured idle cycles with SWDIO LOW, then park SWCLK LOW */
        for (uint32_t i = 0U; i < s_swd.idle_cycles; i++) {
            swd_write_bit(0U, loops);
        }
        swd_clk_low();
        swd_dio_write(0U);
        return ack;
    }

    /* Non-OK response (WAIT, FAULT, or protocol error) */
    if ((ack == SWD_ACK_WAIT) || (ack == SWD_ACK_FAULT)) {
        if (s_swd.data_phase && ((request & SWD_REQ_RnW) != 0U)) {
            for (uint32_t i = 0U; i < 33U; i++) {
                swd_clock_cycle(loops);
            }
        }
        for (uint32_t i = 0U; i < turnaround; i++) {
            swd_clock_cycle(loops);
        }
        swd_dio_dir_out();
        if (s_swd.data_phase && ((request & SWD_REQ_RnW) == 0U)) {
            for (uint32_t i = 0U; i < 33U; i++) {
                swd_write_bit(0U, loops);
            }
        }
        swd_clk_low();
        swd_dio_write(0U);
        return ack;
    }

    /* Protocol error (e.g. 0x07 no target): clock out 33 dummy cycles and reclaim SWDIO */
    for (uint32_t i = 0U; i < (33U + turnaround); i++) {
        swd_clock_cycle(loops);
    }
    swd_dio_dir_out();
    swd_clk_low();
    swd_dio_write(0U);
    return ack;
}
