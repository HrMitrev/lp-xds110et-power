/*
 * cdc_uart.c - LP-XDS110ET USB CDC ACM <-> UART0 / UART7 hardware bridge.
 *
 * Uses libopencm3 MSP432E4 UART APIs exclusively:
 *   - UART0 (PA0 = XDS_RX, PA1 = XDS_TX) <-> CDC 0 (App UART, full-duplex)
 *   - UART7 (PC4 = XDS_SWO, RX-only)     <-> CDC 1 (Aux / SWO UART)
 *
 * Interrupts (NVIC_UART0_IRQ, NVIC_UART7_IRQ) run at priority 1 (same as GPIOB,
 * above SSI1/USB0 = 2) because each ISR only drains/fills the 16-byte UART FIFO
 * into local lock-free rings (< 1 us) without touching USB0 or SSI1, preventing
 * high-baud RX FIFO overruns during 256 kS/s EnergyTrace USB transfers.
 */

#include "cdc_uart.h"

#include <stdint.h>

#include <libopencm3/cm3/cortex.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/msp432/e4/gpio.h>
#include <libopencm3/msp432/e4/systemcontrol.h>
#include <libopencm3/msp432/e4/uart.h>

#include "bmp/bmp_mode.h"
#include "board_lp_xds110et.h"
#include "usb/usb_device.h"

/* Power-of-two ring buffer sizes */
#define CDC_UART_RX_RING_SIZE 2048U
#define CDC_UART_TX_RING_SIZE 512U
#define CDC_UART_PUMP_CHUNK   256U

/* Clamped baud bounds safe for 120 MHz UART clock (IBRD <= 25000, HSE <= clk/10) */
#define CDC_UART_DEFAULT_BAUD 115200U
#define CDC_UART_MIN_BAUD     300U
#define CDC_UART_MAX_BAUD     12000000U

/* Same priority as GPIOB (1), above SSI1/USB0 (2); ISRs touch only local rings */
#define CDC_UART_IRQ_PRIO 1U

/*
 * Short (< 1 us) BASEPRI critical section masking priority >= CDC_UART_IRQ_PRIO.
 * Prevents lower-priority SSI1/USB0 (prio 2) from preempting main() while UART0
 * is masked, eliminating hardware RX FIFO overruns at >= 921.6 kbps.
 */
static inline uint32_t uart_crit_enter(void)
{
    uint32_t prev = cm_get_basepri();
    uint32_t mask = BOARD_NVIC_PRIO(CDC_UART_IRQ_PRIO);
    if ((prev == 0U) || (mask < prev)) {
        cm_set_basepri(mask);
    }
    return prev;
}

static inline void uart_crit_exit(uint32_t prev)
{
    cm_set_basepri(prev);
}

typedef struct {
    uint8_t *buf;
    uint32_t mask;
    volatile uint32_t head;
    volatile uint32_t tail;
} uart_ring_t;

typedef struct {
    uint8_t rx_storage[USB_CDC_PORT_COUNT][CDC_UART_RX_RING_SIZE];
    uint8_t tx0_storage[CDC_UART_TX_RING_SIZE];
    uart_ring_t rx_rings[USB_CDC_PORT_COUNT];
    uart_ring_t tx0_ring;
} cdc_uart_state_t;

static cdc_uart_state_t s_uart;

static const uint32_t k_uart_bases[USB_CDC_PORT_COUNT] = {BOARD_APP_UART_BASE, BOARD_AUX_UART_BASE};
static const uint8_t k_uart_irqs[USB_CDC_PORT_COUNT] = {NVIC_UART0_IRQ, NVIC_UART7_IRQ};

/* ---- Lock-Free Single-Byte / Block Ring Helpers ---- */

static inline uint32_t uart_ring_used(const uart_ring_t *ring)
{
    return (ring->head - ring->tail) & ring->mask;
}

static inline uint32_t uart_ring_free(const uart_ring_t *ring)
{
    return ring->mask - uart_ring_used(ring);
}

static inline void uart_ring_reset(uart_ring_t *ring)
{
    ring->head = 0U;
    ring->tail = 0U;
}

static inline void uart_ring_discard(uart_ring_t *ring)
{
    /* Consumer-only update: safe while producer ISR updates head */
    ring->tail = ring->head;
}

static inline void uart_ring_push_byte(uart_ring_t *ring, uint8_t byte)
{
    uint32_t next_head = (ring->head + 1U) & ring->mask;
    if (next_head != ring->tail) {
        ring->buf[ring->head] = byte;
        ring->head = next_head;
    }
}

static inline uint8_t uart_ring_pop_byte(uart_ring_t *ring)
{
    uint8_t byte = ring->buf[ring->tail];
    ring->tail = (ring->tail + 1U) & ring->mask;
    return byte;
}

static uint32_t uart_ring_pop_chunk(uart_ring_t *ring, uint8_t *dst, uint32_t max_len)
{
    uint32_t avail = uart_ring_used(ring);
    if (avail > max_len) {
        avail = max_len;
    }
    for (uint32_t i = 0U; i < avail; i++) {
        dst[i] = uart_ring_pop_byte(ring);
    }
    return avail;
}

/* ---- UART Hardware Configuration ---- */

static enum uart_parity cdc_coding_to_parity(uint8_t parity)
{
    switch (parity) {
    case 1U:
        return UART_PARITY_ODD;
    case 2U:
        return UART_PARITY_EVEN;
    case 3U:
        return UART_PARITY_ONE;
    case 4U:
        return UART_PARITY_ZERO;
    case 0U:
    default:
        return UART_PARITY_NONE;
    }
}

static uint32_t cdc_clamp_baud(uint32_t baud)
{
    if (baud == 0U) {
        return CDC_UART_DEFAULT_BAUD;
    }
    if (baud < CDC_UART_MIN_BAUD) {
        return CDC_UART_MIN_BAUD;
    }
    if (baud > CDC_UART_MAX_BAUD) {
        return CDC_UART_MAX_BAUD;
    }
    return baud;
}

static void uart0_tx_fill_fifo(void)
{
    while ((uart_ring_used(&s_uart.tx0_ring) > 0U) && !uart_is_tx_fifo_full(BOARD_APP_UART_BASE)) {
        uint8_t ch = uart_ring_pop_byte(&s_uart.tx0_ring);
        uart_send(BOARD_APP_UART_BASE, ch);
    }
}

static void cdc_uart_apply_line_coding(uint8_t port, const usb_cdc_line_coding_t *coding)
{
    if (port >= USB_CDC_PORT_COUNT) {
        return;
    }

    uint32_t base = k_uart_bases[port];
    uint8_t irqn = k_uart_irqs[port];
    uint32_t baud = cdc_clamp_baud(coding->baud_rate);
    uint8_t databits = ((coding->data_bits >= 5U) && (coding->data_bits <= 8U)) ? coding->data_bits : 8U;
    uint8_t stopbits = (coding->stop_bits == 2U) ? 2U : 1U;
    enum uart_parity parity = cdc_coding_to_parity(coding->parity);

    nvic_disable_irq(irqn);

    uart_config(base, board_get_sys_clock_hz(), baud, databits, stopbits, parity);
    uart_set_fifo_trigger_levels(base, UART_FIFO_RX_2_8, UART_FIFO_TX_2_8);
    uart_set_tx_int_eot(base, false);
    uart_clear_rx_errors(base);
    uart_clear_interrupt_flags(base, UART_INT_RX | UART_INT_RT | UART_INT_TX);
    uart_enable_interrupts(base, UART_INT_RX | UART_INT_RT);

    if (port == USB_CDC_PORT_APP) {
        uart0_tx_fill_fifo();
        if (uart_ring_used(&s_uart.tx0_ring) > 0U) {
            uart_enable_interrupts(base, UART_INT_TX);
        }
    }

    nvic_enable_irq(irqn);
}

/* ---- UART Interrupt Handlers ---- */

static void uart_rx_drain_isr(uint32_t base, uart_ring_t *rx_ring)
{
    while (!uart_is_rx_fifo_empty(base)) {
        uart_ring_push_byte(rx_ring, uart_recv(base));
    }

    if (uart_get_rx_errors(base) != 0U) {
        uart_clear_rx_errors(base);
    }
}

void uart0_isr(void)
{
    uint32_t status = uart_get_interrupt_status(BOARD_APP_UART_BASE, true);
    uart_clear_interrupt_flags(BOARD_APP_UART_BASE, status);

    if ((status & (UART_INT_RX | UART_INT_RT)) != 0U) {
        uart_rx_drain_isr(BOARD_APP_UART_BASE, &s_uart.rx_rings[USB_CDC_PORT_APP]);
    }

    if ((status & UART_INT_TX) != 0U) {
        uart0_tx_fill_fifo();
        if (uart_ring_used(&s_uart.tx0_ring) == 0U) {
            uart_disable_interrupts(BOARD_APP_UART_BASE, UART_INT_TX);
        }
    }
}

void uart7_isr(void)
{
    uint32_t status = uart_get_interrupt_status(BOARD_AUX_UART_BASE, true);
    uart_clear_interrupt_flags(BOARD_AUX_UART_BASE, status);

    if ((status & (UART_INT_RX | UART_INT_RT)) != 0U) {
        uart_rx_drain_isr(BOARD_AUX_UART_BASE, &s_uart.rx_rings[USB_CDC_PORT_AUX]);
    }
}

/* ---- Public API ---- */

void cdc_uart_init(void)
{
    for (uint8_t port = 0U; port < USB_CDC_PORT_COUNT; port++) {
        s_uart.rx_rings[port].buf = s_uart.rx_storage[port];
        s_uart.rx_rings[port].mask = CDC_UART_RX_RING_SIZE - 1U;
        uart_ring_reset(&s_uart.rx_rings[port]);
    }
    s_uart.tx0_ring.buf = s_uart.tx0_storage;
    s_uart.tx0_ring.mask = CDC_UART_TX_RING_SIZE - 1U;
    uart_ring_reset(&s_uart.tx0_ring);

    /* Enable UART0 (CDC0 App UART) and UART7 (CDC1 Aux/SWO RX-only) */
    sysctl_periph_reset_pulse(BOARD_APP_UART_PERIPH);
    sysctl_periph_enable_and_wait(BOARD_APP_UART_PERIPH);

    sysctl_periph_reset_pulse(BOARD_AUX_UART_PERIPH);
    sysctl_periph_enable_and_wait(BOARD_AUX_UART_PERIPH);

    /* Configure UART0 pins: PA0 (U0RX) + PA1 (U0TX); weak pull-up on RX */
    gpio_mode_setup(BOARD_APP_UART_PORT_BASE, GPIO_MODE_AF, GPIO_PUPD_PULLUP, BOARD_APP_UART_RX_PIN);
    gpio_mode_setup(BOARD_APP_UART_PORT_BASE, GPIO_MODE_AF, GPIO_PUPD_NONE, BOARD_APP_UART_TX_PIN);
    gpio_set_af(BOARD_APP_UART_PORT_BASE, GPIO_AF_PA0_U0RX, BOARD_APP_UART_RX_PIN | BOARD_APP_UART_TX_PIN);

    /* Configure UART7 pin: PC4 (U7RX only; PC5 is XDS_TMS_DIR and must not be touched) */
    gpio_mode_setup(BOARD_AUX_UART_PORT_BASE, GPIO_MODE_AF, GPIO_PUPD_PULLUP, BOARD_AUX_UART_RX_PIN);
    gpio_set_af(BOARD_AUX_UART_PORT_BASE, GPIO_AF_PC4_U7RX, BOARD_AUX_UART_RX_PIN);

    uart_set_clock_source(BOARD_APP_UART_BASE, UART_CC_CS_SYSCLK);
    uart_set_clock_source(BOARD_AUX_UART_BASE, UART_CC_CS_SYSCLK);

    nvic_set_priority(NVIC_UART0_IRQ, BOARD_NVIC_PRIO(CDC_UART_IRQ_PRIO));
    nvic_set_priority(NVIC_UART7_IRQ, BOARD_NVIC_PRIO(CDC_UART_IRQ_PRIO));
    nvic_clear_pending_irq(NVIC_UART0_IRQ);
    nvic_clear_pending_irq(NVIC_UART7_IRQ);

    usb_cdc_line_coding_t coding;
    for (uint8_t port = 0U; port < USB_CDC_PORT_COUNT; port++) {
        usb_cdc_get_line_coding(port, &coding);
        cdc_uart_apply_line_coding(port, &coding);
    }
}

bool cdc_uart_poll(void)
{
    bool did_work = false;
    uint8_t chunk_buf[CDC_UART_PUMP_CHUNK];

    bool bmp_active = bmp_mode_is_active();
    bool rtt_active = bmp_rtt_is_active();
    uint8_t uart_port_start = rtt_active ? 1U : 0U;
    uint8_t uart_port_limit = bmp_active ? 1U : USB_CDC_PORT_COUNT;

    /* 1. Apply any pending USB CDC SET_LINE_CODING changes (skip ports owned by BMP/RTT) */
    for (uint8_t port = uart_port_start; port < uart_port_limit; port++) {
        usb_cdc_line_coding_t coding;
        if (usb_cdc_take_line_coding(port, &coding)) {
            cdc_uart_apply_line_coding(port, &coding);
            did_work = true;
        }
    }

    if (!usb_device_is_configured()) {
        /* Discard idle UART RX data while USB host is disconnected */
        uart_ring_discard(&s_uart.rx_rings[USB_CDC_PORT_APP]);
        uart_ring_discard(&s_uart.rx_rings[USB_CDC_PORT_AUX]);
        return did_work;
    }

    if (rtt_active) {
        /* Discard idle UART0 RX bytes while CDC0 is owned by BMP RTT */
        uart_ring_discard(&s_uart.rx_rings[USB_CDC_PORT_APP]);
    }
    if (bmp_active) {
        /* Discard idle UART7 RX bytes while CDC1 is owned by BMP GDB server */
        uart_ring_discard(&s_uart.rx_rings[USB_CDC_PORT_AUX]);
    }

    /* 2. Forward UART0 (unless RTT owns CDC0) and UART7 (Normal mode) RX rings -> USB CDC IN */
    for (uint8_t port = uart_port_start; port < uart_port_limit; port++) {
        uint32_t rx_avail = uart_ring_used(&s_uart.rx_rings[port]);
        if (rx_avail == 0U) {
            continue;
        }
        uint32_t usb_space = usb_cdc_tx_space(port);
        if (usb_space == 0U) {
            continue;
        }
        uint32_t to_send = (rx_avail < usb_space) ? rx_avail : usb_space;
        if (to_send > sizeof(chunk_buf)) {
            to_send = sizeof(chunk_buf);
        }
        uint32_t got = uart_ring_pop_chunk(&s_uart.rx_rings[port], chunk_buf, to_send);
        if (got > 0U) {
            (void)usb_cdc_tx_write(port, chunk_buf, got);
            did_work = true;
        }
    }

    /* 3. Forward USB CDC0 OUT -> UART0 TX ring (skipped while BMP RTT owns CDC0) */
    if (!rtt_active) {
        uint32_t cdc0_avail = usb_cdc_rx_available(USB_CDC_PORT_APP);
        uint32_t tx_space = uart_ring_free(&s_uart.tx0_ring);
        if ((cdc0_avail > 0U) && (tx_space > 0U)) {
            uint32_t to_tx = (cdc0_avail < tx_space) ? cdc0_avail : tx_space;
            if (to_tx > sizeof(chunk_buf)) {
                to_tx = sizeof(chunk_buf);
            }
            uint32_t got = usb_cdc_rx_read(USB_CDC_PORT_APP, chunk_buf, to_tx);
            if (got > 0U) {
                for (uint32_t i = 0U; i < got; i++) {
                    uart_ring_push_byte(&s_uart.tx0_ring, chunk_buf[i]);
                }
                uint32_t crit = uart_crit_enter();
                uart0_tx_fill_fifo();
                if (uart_ring_used(&s_uart.tx0_ring) > 0U) {
                    uart_enable_interrupts(BOARD_APP_UART_BASE, UART_INT_TX);
                }
                uart_crit_exit(crit);
                did_work = true;
            }
        }
    }

#if (FW_BMP_GDB_COMPILED == 0)
    /* 4. In Normal mode without BMP auto-detect, drain & discard CDC1 OUT (UART7 is RX-only) */
    if (!bmp_active) {
        uint32_t cdc1_avail = usb_cdc_rx_available(USB_CDC_PORT_AUX);
        if (cdc1_avail > 0U) {
            uint32_t to_drop = (cdc1_avail > sizeof(chunk_buf)) ? sizeof(chunk_buf) : cdc1_avail;
            (void)usb_cdc_rx_read(USB_CDC_PORT_AUX, chunk_buf, to_drop);
            did_work = true;
        }
    }
#endif

    return did_work;
}
