/*
 * bmp_shim.c - Minimal C glue between Rust bmp::mode/platform/tap and upstream
 * Black Magic Debug (TAP dispatch tables, TRY/CATCH exception frame, _fstat).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/stat.h>

#include "command.h"
#include "exception.h"
#include "gdb_if.h"
#include "gdb_main.h"
#include "gdb_packet.h"
#include "general.h"
#include "jtagtap.h"
#include "morse.h"
#include "platform.h"
#ifdef ENABLE_RTT
#include "rtt.h"
#include "rtt_if.h"
#endif
#include "swd.h"
#include "target.h"

/* Rust callbacks exported by src/bmp/mode.rs and src/bmp/tap.rs */
extern bool bmp_mode_is_active(void);
extern void bmp_mode_background_poll(void);

extern void bmp_rust_swd_init(void);
extern uint32_t bmp_rust_swd_seq_in(size_t clock_cycles);
extern bool bmp_rust_swd_seq_in_parity(uint32_t *ret, size_t clock_cycles);
extern void bmp_rust_swd_seq_out(uint32_t tms_states, size_t clock_cycles);
extern void bmp_rust_swd_seq_out_parity(uint32_t tms_states, size_t clock_cycles);

extern void bmp_rust_jtag_init(void);
extern bool bmp_rust_jtag_next(const bool tms, const bool tdi);
extern void bmp_rust_jtag_tms_seq(uint32_t tms_states, size_t clock_cycles);
extern void bmp_rust_jtag_tdi_tdo_seq(
    uint8_t *data_out, const bool final_tms, const uint8_t *data_in, size_t clock_cycles);
extern void bmp_rust_jtag_tdi_seq(const bool final_tms, const uint8_t *data_in, size_t clock_cycles);
extern void bmp_rust_jtag_cycle(const bool tms, const bool tdi, const size_t clock_cycles);

/* Required external dispatch tables populated for upstream BMP swd.h / jtagtap.h */
swd_proc_s swd_proc;
jtag_proc_s jtag_proc;

void swdptap_init(void)
{
    bmp_rust_swd_init();
    swd_proc.seq_in = bmp_rust_swd_seq_in;
    swd_proc.seq_in_parity = bmp_rust_swd_seq_in_parity;
    swd_proc.seq_out = bmp_rust_swd_seq_out;
    swd_proc.seq_out_parity = bmp_rust_swd_seq_out_parity;
}

static void bmp_jtag_reset(void)
{
    jtagtap_soft_reset();
}

void jtagtap_init(void)
{
    bmp_rust_jtag_init();
    jtag_proc.jtagtap_reset = bmp_jtag_reset;
    jtag_proc.jtagtap_next = bmp_rust_jtag_next;
    jtag_proc.jtagtap_tms_seq = bmp_rust_jtag_tms_seq;
    jtag_proc.jtagtap_tdi_tdo_seq = bmp_rust_jtag_tdi_tdo_seq;
    jtag_proc.jtagtap_tdi_seq = bmp_rust_jtag_tdi_seq;
    jtag_proc.jtagtap_cycle = bmp_rust_jtag_cycle;
    jtag_proc.tap_idle_cycles = 1U;
}

void bmp_core_init(void)
{
    platform_init();
    (void)gdb_if_init();
#ifdef ENABLE_RTT
    (void)rtt_if_init();
#endif
    swdptap_init();
    jtagtap_init();
}

void bmp_core_on_exit(void)
{
    if (cur_target != NULL) {
        target_list_free();
        cur_target = NULL;
    }
    gdb_target_running = false;
    gdb_set_noackmode(false);
#ifdef ENABLE_RTT
    rtt_enabled = false;
    rtt_found = false;
#endif
}

bool bmp_core_rtt_enabled(void)
{
#ifdef ENABLE_RTT
    return rtt_enabled;
#else
    return false;
#endif
}

bool bmp_core_target_active(void)
{
    return (cur_target != NULL) || gdb_target_running;
}

bool bmp_core_target_running(void)
{
    return gdb_target_running;
}

static void bmp_gdb_poll_step_inner(void)
{
    SET_IDLE_STATE(false);
    while (gdb_target_running && (cur_target != NULL)) {
        gdb_poll_target();
        bmp_mode_background_poll();

        if (!bmp_mode_is_active()) {
            target_list_free();
            gdb_target_running = false;
            return;
        }
        if (!gdb_target_running || (cur_target == NULL)) {
            break;
        }

        char c = gdb_if_getchar_to(0U);
        if ((c == '\x03') || (c == '\x04')) {
            target_halt_request(cur_target);
        }
#ifdef ENABLE_RTT
        else if (rtt_enabled) {
            poll_rtt(cur_target);
        }
#endif
        platform_pace_poll();
    }

    if (!bmp_mode_is_active()) {
        return;
    }

    SET_IDLE_STATE(true);
    const gdb_packet_s *const packet = gdb_packet_receive();
    if (!bmp_mode_is_active()) {
        return;
    }
    if ((packet->data[0] != '\x04') || (cur_target != NULL)) {
        SET_IDLE_STATE(false);
    }
    gdb_main(packet);
}

void bmp_core_poll_step(void)
{
    TRY(EXCEPTION_ALL)
    {
        bmp_gdb_poll_step_inner();
    }
    CATCH()
    {
    default:
        gdb_put_packet_error(0xffU);
        target_list_free();
        gdb_outf("Uncaught exception: %s\n", exception_frame.msg);
        morse("TARGET LOST.", true);
        break;
    }
}

/* Uses newlib's exact sizeof(struct stat) */
__attribute__((used)) int _fstat(int file, struct stat *st)
{
    (void)file;
    memset(st, 0, sizeof(*st));
    return 0;
}

__attribute__((weak)) void __aeabi_unwind_cpp_pr0(void)
{
}

__attribute__((weak)) void __aeabi_unwind_cpp_pr1(void)
{
}
