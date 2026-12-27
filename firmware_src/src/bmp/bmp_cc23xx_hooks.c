/*
 * bmp_cc23xx_hooks.c - Linker `--wrap` hooks wiring TI CC23xx support into
 * unmodified upstream Black Magic Debug (`adiv5.c` and `cortexm.c`).
 *
 * Linked with:
 *   --wrap=adiv5_dp_init
 *   --wrap=adi_configure_ap
 *   --wrap=lpc55_dmap_probe
 *   --wrap=mspm0_probe
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "general.h"
#include "adiv5.h"
#include "exception.h"
#include "jep106.h"
#include "target.h"
#include "target_internal.h"
#include "target_probe.h"

/* Upstream symbols renamed by linker `--wrap` */
extern void __real_adiv5_dp_init(adiv5_debug_port_s *dp);
extern bool __real_adi_configure_ap(adiv5_access_port_s *ap);
extern bool __real_lpc55_dmap_probe(adiv5_access_port_s *ap);
extern bool __real_mspm0_probe(target_s *target);

/* TI CC23xx hooks implemented in cc23xx.c */
void cc23xx_dp_prepare(adiv5_debug_port_s *dp);
bool cc23xx_cfg_ap_probe(adiv5_access_port_s *ap);
bool cc23xx_probe(target_s *target);

typedef struct {
    adiv5_debug_port_s *active_dp;
    bool dp_prepared;
    bool rescue_matched;
    void (*orig_abort)(adiv5_debug_port_s *dp, uint32_t abort);
    uint32_t (*orig_error)(adiv5_debug_port_s *dp, bool clear);
} bmp_cc23xx_dp_state_t;

static bmp_cc23xx_dp_state_t s_cc23xx_dp_state;

static void bmp_cc23xx_nop_abort(adiv5_debug_port_s *const dp, const uint32_t abort)
{
    (void)dp;
    (void)abort;
}

static uint32_t bmp_cc23xx_nop_error(adiv5_debug_port_s *const dp, const bool clear)
{
    (void)dp;
    (void)clear;
    return 0U;
}

__attribute__((used)) void __wrap_adiv5_dp_init(adiv5_debug_port_s *const dp)
{
    s_cc23xx_dp_state.active_dp = dp;
    s_cc23xx_dp_state.dp_prepared = false;
    s_cc23xx_dp_state.rescue_matched = false;
    s_cc23xx_dp_state.orig_abort = NULL;
    s_cc23xx_dp_state.orig_error = NULL;

    bool caught = false;
    uint32_t exc_type = 0U;
    const char *exc_msg = NULL;

    TRY(EXCEPTION_ALL)
    {
        __real_adiv5_dp_init(dp);
    }
    CATCH()
    {
    default:
        caught = true;
        exc_type = exception_frame.type;
        exc_msg = exception_frame.msg;
        break;
    }

    if (s_cc23xx_dp_state.rescue_matched) {
        /* Rescue target holds a ref on probe_ap -> dp, so dp is still live */
        dp->abort = s_cc23xx_dp_state.orig_abort;
        dp->error = s_cc23xx_dp_state.orig_error;
    }

    s_cc23xx_dp_state.active_dp = NULL;
    s_cc23xx_dp_state.dp_prepared = false;
    s_cc23xx_dp_state.rescue_matched = false;
    s_cc23xx_dp_state.orig_abort = NULL;
    s_cc23xx_dp_state.orig_error = NULL;

    if (caught) {
        raise_exception(exc_type, exc_msg);
    }
}

__attribute__((used)) bool __wrap_adi_configure_ap(adiv5_access_port_s *const ap)
{
    if (ap->dp == s_cc23xx_dp_state.active_dp) {
        if (s_cc23xx_dp_state.rescue_matched) {
            /* Stop AP enumeration without further SWD traffic so CC23xx stays in SACI mode */
            return false;
        }

        if (!s_cc23xx_dp_state.dp_prepared && (ap->apsel == 0U) && (ap->dp->version < 3U) &&
            (ap->dp->target_designer_code == JEP106_MANUFACTURER_TEXAS)) {
            s_cc23xx_dp_state.dp_prepared = true;
            cc23xx_dp_prepare(ap->dp);
        }
    }

    return __real_adi_configure_ap(ap);
}

__attribute__((used)) bool __wrap_lpc55_dmap_probe(adiv5_access_port_s *const ap)
{
    if (__real_lpc55_dmap_probe(ap)) {
        return true;
    }

    if ((ap->dp == s_cc23xx_dp_state.active_dp) && cc23xx_cfg_ap_probe(ap)) {
        /* Silence sticky-error clears during the remaining skipped AP loop iterations */
        s_cc23xx_dp_state.orig_abort = ap->dp->abort;
        s_cc23xx_dp_state.orig_error = ap->dp->error;
        ap->dp->abort = bmp_cc23xx_nop_abort;
        ap->dp->error = bmp_cc23xx_nop_error;
        s_cc23xx_dp_state.rescue_matched = true;
        return true;
    }

    return false;
}

__attribute__((used)) bool __wrap_mspm0_probe(target_s *const target)
{
    if (__real_mspm0_probe(target)) {
        return true;
    }

    target_check_error(target);
    DEBUG_TARGET("Calling cc23xx_probe\n");
    return cc23xx_probe(target);
}
