/*
 * dfu_jump.c - Safe re-entry into TI's preserved 16 KiB USB DFU bootloader.
 *
 * Matches the verified teardown sequence from firmware_3.0.0.45.bin
 * (0x00025F58) using libopencm3 Cortex-M and MSP432E4 APIs.
 */

#include "dfu_jump.h"

#include <libopencm3/cm3/cortex.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/cm3/systick.h>
#include <libopencm3/msp432/e4/systemcontrol.h>
#include <libopencm3/msp432/e4/usb.h>

#include "board_lp_xds110et.h"
#include "usb/usb_device.h"

/*
 * Bootloader SVCall vector slot (index 11 = byte offset 0x2C in the preserved
 * bootloader at flash address 0x00000000, provided by msp432e401y.ld).
 */
#define DFU_USB_INTERNAL_CLK_DIV   8U          /* 480 MHz PLL VCO / 8 = 60 MHz */
#define DFU_DOUBLE_RESET_MAGIC     0x44465521U /* "DFU!" */
#define DFU_DOUBLE_RESET_WINDOW_MS 400U

extern const uint32_t __dfu_bootloader_entry_vec;

__attribute__((section(".noinit"))) static volatile uint32_t g_dfu_reset_cookie;

void dfu_failsafe_check(void)
{
    if (g_dfu_reset_cookie == DFU_DOUBLE_RESET_MAGIC) {
        g_dfu_reset_cookie = 0U;
        dfu_jump_enter();
    }

    /* Arm the double-reset window briefly while indicating boot on both LEDs */
    g_dfu_reset_cookie = DFU_DOUBLE_RESET_MAGIC;
    board_led_green_set(true);
    board_led_red_set(true);
    board_delay_ms(DFU_DOUBLE_RESET_WINDOW_MS);
    g_dfu_reset_cookie = 0U;
    board_led_green_set(false);
    board_led_red_set(false);
}

void dfu_jump_enter(void)
{
    board_led_green_set(false);
    board_led_red_set(false);
    usb_device_disconnect();

    cm_disable_interrupts();
    systick_interrupt_disable();
    systick_counter_disable();

    /* Disable and clear pending state on all external NVIC interrupts */
    for (uint8_t irq = 0U; irq < NVIC_IRQ_COUNT; irq++) {
        nvic_disable_irq(irq);
        nvic_clear_pending_irq(irq);
    }

    /* Reset USB0 and restore internal 60 MHz clock expected by the DFU bootloader */
    sysctl_periph_reset_pulse(PERIPH_USB0);
    sysctl_periph_enable_and_wait(PERIPH_USB0);
    usb_clock_enable(DFU_USB_INTERNAL_CLK_DIV, USB_CLOCK_INTERNAL);

    /* Hold detached for ~1 second so the USB host detects disconnect cleanly */
    board_delay_ms(1000U);

    cm_enable_interrupts();

    /* Branch to TI Flash DFU bootloader re-entry vector at 0x0000002C */
    void (*bootloader_enter)(void) = (void (*)(void))__dfu_bootloader_entry_vec;
    bootloader_enter();

    while (1) {
    }
}
