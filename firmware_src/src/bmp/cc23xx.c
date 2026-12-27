/*
 * This file is part of the Black Magic Debug project.
 *
 * Copyright (C) 2026 1bitsquared <info@1bitsquared.com>
 * Written by Hristo Mitrev <hr.mitrev-at-gmail-dot-com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "general.h"
#include "target_internal.h"
#include "ti_cc_common.h"
#include "gdb_packet.h"
#include "cortexm.h"
#include "target.h"
#include "cortex.h"
#include "adiv5.h"

#define CC23XX_CORTEXM_REG_R3   0x03U
#define CC23XX_CORTEXM_REG_PC   0x0fU
#define PMCTL_BASE              0x40000000U
#define PMCTL_O_RSTCTL          0x0000002cU
#define PMCTL_RSTCTL_SYSRST_SET 0x00000001U
#define CC23XX_FCFG_BASE        0x4e000000U
#define CC23XX_FCFG_UUID_OFFS   0x50U

static const cc2xxx_part_s cc23xx_parts[] = {
    {.name = "0R22E0RKP", .device_id = 0xbb8402fU, .part_id = 0x809e2ddaU, .flash_kb = 256U, .ram_kb = 36U},
    {.name = "0R21E0RGE", .device_id = 0xbb8502fU, .part_id = 0x80a0f9ecU, .flash_kb = 512U, .ram_kb = 36U},
    {.name = "0R52E0RGE", .device_id = 0xbb8402fU, .part_id = 0x80012ddaU, .flash_kb = 512U, .ram_kb = 36U},
    {.name = "0R52E0RKP", .device_id = 0xbb8402fU, .part_id = 0x803b2ddaU, .flash_kb = 512U, .ram_kb = 36U},
    {.name = "0R53E0RKP", .device_id = 0xbbae02fU, .part_id = 0x804d1a96U, .flash_kb = 512U, .ram_kb = 64U},
    {.name = "0R53E0YBG", .device_id = 0xbbae02fU, .part_id = 0x802a1a96U, .flash_kb = 512U, .ram_kb = 64U},
    {.name = "1R10E0RKP", .device_id = 0xbbcc02fU, .part_id = 0x803299b5U, .flash_kb = 1024, .ram_kb = 96U},
    {.name = "1R10E0xxx", .device_id = 0xbbcc02fU, .part_id = 0x80d999b5U, .flash_kb = 1024, .ram_kb = 96U},
    {.name = "1R10E0RSL", .device_id = 0xbbcc02fU, .part_id = 0x801899b5U, .flash_kb = 1024, .ram_kb = 96U},
};

static ti_cc_priv_s *cc23xx_allocate_priv_init(target_s *target, const cc2xxx_part_s *part, adiv5_debug_port_s *dp);
static void cc23xx_add_flash(target_s *target, target_addr_t start, size_t length, size_t sector_size);
static bool cc23xx_exit_saci_authenticate(ti_cc_priv_s *priv, bool halt, const char *password);
static inline void cc23xx_halt_write_reg(target_s *target, uint32_t reg, uint32_t val);
static bool cc23xx_mass_erase(target_s *target, platform_timeout_s *print_progess);
static const cc2xxx_part_s *cc23xx_get_part_by_dev_part_id(uint64_t dev_part_id);
static uint64_t cc23xx_mem32_read64(target_s *target, target_addr_t addr);
static void cc23xx_reset_primitive(ti_cc_priv_s *priv);
static bool cc23xx_enter_flash_mode(target_s *target);
static bool cc23xx_exit_flash_mode(target_s *target);
static void cc23xx_rescue_detatch(target_s *target);
static bool cc23xx_rescue_attach(target_s *target);
static void cc23xx_detach(target_s *target);
static bool cc23xx_attach(target_s *target);
static void cc23xx_reset(target_s *target);

static bool cc23xx_cmd_uid(target_s *target, int argc, const char **argv);

const command_s cc23xx_cmd_list[] = {
    {"uid", cc23xx_cmd_uid, "Print chip UUID"},
    {"pass", ti_cc_cmd_pass, "Change the debug auth password"},
    {NULL, NULL, NULL},
};

const command_s cc23xx_rescue_cmd[] = {
    {"pass", ti_cc_cmd_pass, "Change the debug auth password"},
    {NULL, NULL, NULL},
};

bool cc23xx_probe(target_s *const target)
{
    /* return early if not CM0P */
    const uint32_t partno = target->cpuid & CORTEX_CPUID_PARTNO_MASK;
    if (partno != CORTEX_M0P) {
        return false;
    }

    /* Look up part in the table */
    adiv5_debug_port_s *const dp = cortex_ap(target)->dp;
    const uint64_t dev_part_id = cc2xxx_get_dev_part_id(dp);
    const cc2xxx_part_s *part = cc23xx_get_part_by_dev_part_id(dev_part_id);
    if (part == NULL) {
        return false;
    }

    ti_cc_priv_s *priv = cc23xx_allocate_priv_init(target, part, dp);
    if (priv == NULL) {
        return false;
    }
    target->target_storage = priv;

    /* DUPED_AP quirk only matters if AHB-AP is present */
    dp->quirks |= ADIV5_DP_QUIRK_DUPED_AP;

    (void)snprintf(priv->driver_name, CC_DRIVER_NAME_LEN, "CC234%sR %" PRIu16 "KiB Flash %" PRIu16 "KiB RAM",
        part->name, part->flash_kb, part->ram_kb);
    target->driver = priv->driver_name;
    target->reset = cc23xx_reset;
    target->detach = cc23xx_detach;
    target->attach = cc23xx_attach;
    target->mass_erase = cc23xx_mass_erase;
    target->enter_flash_mode = cc23xx_enter_flash_mode;
    target->exit_flash_mode = cc23xx_exit_flash_mode;

    target_add_ram32(target, TI_CC_SRAM_BASE, part->ram_kb * 1024U);
    cc23xx_add_flash(target, TI_CC_FLASH_BASE_MAIN, part->flash_kb * 1024U, TI_CC_MAIN_FLASH_SECTOR_SIZE);
    cc23xx_add_flash(target, TI_CC_FLASH_BASE_CCFG, TI_CC_CCFG_FLASH_SECTOR_SIZE, TI_CC_CCFG_FLASH_SECTOR_SIZE);

    /* back up the CCFG sector */
    target_mem32_read(target, priv->ccfg_sector, TI_CC_FLASH_BASE_CCFG, TI_CC_CCFG_FLASH_SECTOR_SIZE);
    priv->ccfg_flash_flags = 0U;
    if (!target_check_error(target)) {
        /* if we could read the CCFG sector, check the CRCs and update the ccfg_empty flag */
        cc2xxx_handle_ccfg(target->target_storage);
    }

    priv->uuid = cc23xx_mem32_read64(target, CC23XX_FCFG_BASE + CC23XX_FCFG_UUID_OFFS);
    target_add_commands(target, cc23xx_cmd_list, target->driver);

    if (!priv->ccfg_empty) {
        priv->main_empty = true;
        /*
		 * read the first 8 bytes of each Nth sector,
		 * if any of them is not 0xff, then the main flash is not empty
		 */
        const uint8_t nth_sector = 8U;
        const size_t flash_end = TI_CC_FLASH_BASE_MAIN + (part->flash_kb * 1024U);
        for (size_t i = TI_CC_FLASH_BASE_MAIN; i < (flash_end - 8U); i += (TI_CC_MAIN_FLASH_SECTOR_SIZE * nth_sector)) {
            uint64_t read_temp = cc23xx_mem32_read64(target, i);
            if (read_temp != 0xffffffffffffffffULL) {
                priv->main_empty = false;
                DEBUG_TARGET("CC23XX flash not erased at 0x%" PRIu32 "\n", (uint32_t)i);
                break;
            }
        }
    }

    return true;
}

bool cc23xx_cfg_ap_probe(adiv5_access_port_s *const probe_ap)
{
    if (probe_ap->apsel != TI_CC_CFG_AP || probe_ap->idr != TI_CC_CFG_AP_IDR)
        return false;

    probe_ap->apsel = TI_CC_SEC_AP;
    uint32_t sec_idr = adiv5_ap_read(probe_ap, ADIV5_AP_IDR);
    probe_ap->apsel = TI_CC_AHB_AP;
    uint32_t ahb_idr = adiv5_ap_read(probe_ap, ADIV5_AP_IDR);
    /* after we have read the IDRs, we can set the apsel back to CFG-AP */
    probe_ap->apsel = TI_CC_CFG_AP;
    if (ahb_idr != 0U || sec_idr != TI_CC_SEC_AP_IDR)
        return false;

    target_s *const target = target_new();
    if (!target)
        return false;

    /* Look up part in the table */
    adiv5_debug_port_s *const dp = probe_ap->dp;
    const uint64_t dev_part_id = cc2xxx_get_dev_part_id(dp);
    const cc2xxx_part_s *part = cc23xx_get_part_by_dev_part_id(dev_part_id);
    if (!part)
        return false;

    target->target_storage = cc23xx_allocate_priv_init(NULL, part, dp);
    if (target->target_storage == NULL)
        return false;

    /*
	 * this driver is only used to initially load firmware on
	 * blank targets, or targets with invalid CCFG sector, where we cannot access the AHB-AP.
	 * Once the firmware is loaded, the target is expected to be re-probed..
	 */
    target->driver = "CC SACI Rescue (load firmware + valid CCFG)";
    target->regs_size = 0U;
    target->attach = cc23xx_rescue_attach;
    target->detach = cc23xx_rescue_detatch;
    target->enter_flash_mode = cc23xx_enter_flash_mode;

    cc23xx_add_flash(target, TI_CC_FLASH_BASE_MAIN, part->flash_kb * 1024U, TI_CC_MAIN_FLASH_SECTOR_SIZE);
    cc23xx_add_flash(target, TI_CC_FLASH_BASE_CCFG, TI_CC_CCFG_FLASH_SECTOR_SIZE, TI_CC_CCFG_FLASH_SECTOR_SIZE);

    adiv5_ap_ref(probe_ap);
    target->priv = probe_ap;
    target->priv_free = (void (*)(void *))adiv5_ap_unref;

    target_add_commands(target, cc23xx_rescue_cmd, target->driver);

    return true;
}

static bool cc23xx_cmd_uid(target_s *target, int argc, const char **argv)
{
    (void)argc;
    (void)argv;
    ti_cc_priv_s *priv = target->target_storage;
    uint32_t uuid_low = (uint32_t)(priv->uuid >> 0U);
    uint32_t uuid_high = (uint32_t)(priv->uuid >> 32U);
    gdb_outf("UUID: high:%" PRIu32 " low:%" PRIu32 "\n", uuid_high, uuid_low);
    return true;
}

static inline void cc23xx_pulse_nrst(void)
{
    platform_nrst_set_val(true);
    platform_delay(1U);
    platform_nrst_set_val(false);

    /*
	 * it is very important to add some delay after releasing the reset line.
	 * otherwise reading from the AP registers will lead to an exception
	 */
    platform_delay(10U);
}

static void cc23xx_aircr_reset_ignore_error(target_s *target)
{
    TRY(EXCEPTION_ERROR)
    {
        target_mem32_write32(target, CORTEXM_AIRCR, CORTEXM_AIRCR_VECTKEY | CORTEXM_AIRCR_SYSRESETREQ);
    }
    CATCH()
    {
    default:
        break;
    }
}

static void cc23xx_reset_primitive(ti_cc_priv_s *priv)
{
    uint8_t boot_status = ti_cc_check_boot_status(priv);
    if (boot_status == BOOTSTA_BOOT_ENTERED_SACI) {
        ti_cc_reset(priv, false);
    } else {
        if (priv->target != NULL) {
            cc23xx_aircr_reset_ignore_error(priv->target);
        } else {
            /* this is a fallback in case we use the SACI rescue driver */
            cc23xx_pulse_nrst();
        }
    }

    cc2xxx_extended_reset_primitive(priv);

    if (priv->target != NULL && !priv->stay_in_saci_after_reset && !priv->ccfg_empty) {
#ifndef DEBUG_TARGET_IS_NOOP
        const uint32_t auth_ret =
#endif
            ti_cc_submit_auth(priv, priv->cc_password);
#ifndef DEBUG_TARGET_IS_NOOP
        const bool halt_ret =
#endif
            ti_cc_exit_saci_halt(priv, TI_CC_SACI_EXIT_SACI_HALT_TIMEOUT);
        DEBUG_TARGET("auth ret 0x%08" PRIx32 " halt ret:%" PRIu16 "\n", auth_ret, halt_ret);
        /*
		 * after ti_cc_exit_saci_halt() we have to clear the breakpoints
		 */
        cortexm_attach(priv->target);
        cc23xx_halt_write_reg(priv->target, CC23XX_CORTEXM_REG_R3, 0x00000000U);
    } else {
        DEBUG_TARGET("staying in SACI after reset\n");
    }
}

static void cc23xx_reset(target_s *target)
{
    ti_cc_priv_s *priv = target->target_storage;
    cc23xx_reset_primitive(priv);
}

static ti_cc_priv_s *cc23xx_allocate_priv_init(
    target_s *const target, const cc2xxx_part_s *part, adiv5_debug_port_s *dp)
{
    const size_t priv_size = sizeof(ti_cc_priv_s) + TI_CC_CCFG_FLASH_SECTOR_SIZE;
    DEBUG_TARGET("CC23XX allocate priv size: %" PRIu32 "\n", (uint32_t)priv_size);

    ti_cc_priv_s *priv = calloc(1U, priv_size);
    if (priv == NULL) {
        return NULL;
    }

    ti_cc_priv_s priv_init = {
        .dp = dp,
        .part = part,
        .target = target,
        .ccfg_empty = true, /* assume that ccfg is empty at startup */
        .main_empty = true,
        .cc_password = ti_cc_password,
    };

    /* we want to ignore the const qualifier of dp and part, only once after malloc */
    memcpy(priv, &priv_init, sizeof(priv_init));

    return priv;
}

static const cc2xxx_part_s *cc23xx_get_part_by_dev_part_id(uint64_t dev_part_id)
{
    for (size_t i = 0U; i < ARRAY_LENGTH(cc23xx_parts); ++i) {
        const uint64_t table_dev_part_id = ((uint64_t)(cc23xx_parts[i].device_id) << 32U) | cc23xx_parts[i].part_id;
        if (table_dev_part_id == dev_part_id)
            return &cc23xx_parts[i];
    }

    DEBUG_ERROR("Unknown CC IC 0x%08" PRIx32 "%08" PRIx32 "\n", (uint32_t)(dev_part_id >> 32U), (uint32_t)dev_part_id);
    return NULL;
}

static bool cc23xx_exit_saci_authenticate(ti_cc_priv_s *priv, bool halt, const char *const password)
{
    if (ti_cc_check_boot_status(priv) != BOOTSTA_BOOT_ENTERED_SACI) {
        priv->stay_in_saci_after_reset = true;
        cc23xx_reset_primitive(priv);
    }

    const char *const pwd = password != NULL ? password : priv->cc_password;
    uint32_t auth_ret = ti_cc_submit_auth(priv, pwd);
    if (auth_ret != SCR_SUCCESS) {
        DEBUG_ERROR("exit SACI auth failed 0x%08" PRIx32 "\n", auth_ret);
    }

    bool (*exit_saci)(ti_cc_priv_s *priv, uint32_t timeout_ms);
    exit_saci = halt == TI_CC_HALT_AFTER_AUTH ? ti_cc_exit_saci_halt : ti_cc_exit_saci_run;
    if (exit_saci(priv, TI_CC_SACI_EXIT_SACI_HALT_TIMEOUT) != SCR_SUCCESS) {
        DEBUG_ERROR("exit SACI %s err\n", (halt == TI_CC_HALT_AFTER_AUTH) ? "halt" : "run");
        return false;
    }

    if (halt == TI_CC_HALT_AFTER_AUTH && priv->target != NULL) {
        cc23xx_halt_write_reg(priv->target, CC23XX_CORTEXM_REG_R3, 0x00000000U);
    }

    return true;
}

static void cc23xx_rescue_detatch(target_s *target)
{
    ti_cc_priv_s *priv = target->target_storage;
    if (!priv->ccfg_empty && ti_cc_verify_ccfg(priv, NULL, TI_CC_VERIFY_QUICK) == SCR_SUCCESS) {
        bool auth_success = cc23xx_exit_saci_authenticate(priv, TI_CC_RUN_AFTER_AUTH, priv->cc_password);
        (void)auth_success;
        DEBUG_TARGET("Auth %s..\n", auth_success ? "success" : "failed");
        return;
    }

    const char *const msg = "ERROR CC23XX incorrect CCFG sector\n";
    DEBUG_ERROR(msg);
    gdb_outf(msg);
}

static bool cc23xx_rescue_attach(target_s *target)
{
    ti_cc_priv_s *priv = target->target_storage;
    priv->stay_in_saci_after_reset = true;
    cc23xx_reset_primitive(priv);
    return true;
}

static inline bool cc23xx_halt(target_s *target)
{
    target_halt_request(target);

    platform_timeout_s timeout;
    platform_timeout_set(&timeout, 250);
    target_halt_reason_e reason = TARGET_HALT_RUNNING;
    while (!platform_timeout_is_expired(&timeout) && reason == TARGET_HALT_RUNNING)
        reason = target_halt_poll(target, NULL);
    /* If we did not succeed, we must abort at this point. */
    if (reason == TARGET_HALT_FAULT || reason == TARGET_HALT_ERROR)
        return false;

    return true;
}

static inline void cc23xx_halt_write_reg(target_s *target, const uint32_t reg, const uint32_t val)
{
    cc23xx_halt(target);
    target_mem32_write32(target, CORTEXM_DCRDR, val);
    target_mem32_write32(target, CORTEXM_DCRSR, CORTEXM_DCRSR_REGWnR | reg);
}

static void cc23xx_detach(target_s *target)
{
    ti_cc_priv_s *priv = target->target_storage;
    uint8_t boot_status = ti_cc_check_boot_status(priv);
    if (boot_status == BOOTSTA_BOOT_ENTERED_SACI && !priv->ccfg_empty && !priv->chip_erased) {
        cc23xx_exit_saci_authenticate(priv, TI_CC_HALT_AFTER_AUTH, priv->cc_password);
    }
    if (boot_status == BOOTSTA_BLDR_WAITLOOP_DBGPROBE || boot_status == BOOTSTA_APP_WAITLOOP_DBGPROBE) {
        cc23xx_halt_write_reg(target, CC23XX_CORTEXM_REG_R3, 0x00000000U);
    }

    /*
	 * resume the target only if we have a valid CCFG and the main flash is not empty
	 * otherwise exception may be thrown.
	 */
    if (!(priv->ccfg_empty || priv->chip_erased || priv->main_empty))
        cortexm_detach(target);
}

static bool cc23xx_attach(target_s *target)
{
    ti_cc_priv_s *priv = target->target_storage;
    uint8_t boot_status = ti_cc_check_boot_status(priv);
    /* if we are in SACI, we will attempt to exit into normal mode */
    if (boot_status == BOOTSTA_BOOT_ENTERED_SACI) {
        priv->stay_in_saci_after_reset = false;
        cc23xx_reset_primitive(priv);
        /* the reset primitive invokes attach */
        return true;
    }

    return cortexm_attach(target);
}

static bool cc23xx_exit_flash_mode(target_s *target)
{
    ti_cc_priv_s *priv = target->target_storage;
    if (priv->chip_erased == true || priv->main_empty == true) {
        return true;
    }
    if (priv->ccfg_empty == true) {
        /* write the saved CCFG back as we cannot boot without a valid CCFG.. */
        ti_cc_write_flash_page(priv, priv->ccfg_sector, TI_CC_FLASH_BASE_CCFG, TI_CC_CCFG_FLASH_SECTOR_SIZE);
    }

    priv->stay_in_saci_after_reset = false;
    cc23xx_reset_primitive(priv);

    uint8_t boot_status = ti_cc_check_boot_status(priv);
    if (boot_status == BOOTSTA_BLDR_WAITLOOP_DBGPROBE || boot_status == BOOTSTA_APP_WAITLOOP_DBGPROBE) {
        uint32_t demcr = target_mem32_read32(target, CORTEXM_DEMCR);
        target_mem32_write32(target, CORTEXM_DEMCR, demcr | CORTEXM_DEMCR_VC_CORERESET);
        return true;
    }

    return false;
}

static bool cc23xx_enter_flash_mode(target_s *target)
{
    ti_cc_priv_s *priv = target->target_storage;
    priv->stay_in_saci_after_reset = true;
    cc23xx_reset_primitive(priv);
    /* to prepare for flash operations, NoOP command must be sent */
    return ti_cc_noop(priv) == SCR_SUCCESS;
}

static bool cc23xx_mass_erase_primitive(ti_cc_priv_s *priv)
{
    /* skip if we have erased before */
    if (!priv->chip_erased) {
        ti_cc_noop(priv);
        uint32_t ret = ti_cc_saci_erase(priv);
        (void)ret;
        DEBUG_TARGET("CC23XX mass erase: 0x%08" PRIx32 "\n", ret);
    }
    return priv->chip_erased;
}

static bool cc23xx_mass_erase(target_s *target, platform_timeout_s *print_progess)
{
    (void)print_progess;
    ti_cc_priv_s *priv = target->target_storage;
    bool erase_success = cc23xx_mass_erase_primitive(priv);
    gdb_outf("%s\n", erase_success ? "success" : "failed");
    return erase_success;
}

static bool cc23xx_flash_mass_erase(target_flash_s *flash, platform_timeout_s *print_progess)
{
    (void)print_progess;
    ti_cc_priv_s *priv = flash->t->target_storage;
    bool erase_success = cc23xx_mass_erase_primitive(priv);
    gdb_outf("%s\n", erase_success ? "success" : "failed");
    return erase_success;
}

static bool cc23xx_flash_erase(target_flash_s *flash, target_addr_t addr, size_t len)
{
    (void)len;
    ti_cc_priv_s *priv = flash->t->target_storage;

    if (addr == TI_CC_FLASH_BASE_CCFG) {
        /* do not do mass erase if we are erasing the CCFG sector,
		 * as it will erase the entire flash 
		 * CCFG should always be programmed last */
        DEBUG_TARGET("CC23XX skip CCFG mass erase\n");
        return true;
    }

    /* It seems that the CC23xx SACI interface supports only mass erase */
    return cc23xx_mass_erase_primitive(priv);
}

static bool cc23xx_flash_write(target_flash_s *flash, target_addr_t dest, const void *src, size_t len)
{
    ti_cc_priv_s *priv = flash->t->target_storage;
    uint32_t ret = ti_cc_write_flash_page(priv, src, dest, len);
    if (ret == SCR_SUCCESS) {
        return true;
    }

    DEBUG_ERROR("CC23XX flash write failed: 0x%08" PRIx32 "\n", ret);

    return false;
}

static void cc23xx_add_flash(target_s *const target, target_addr_t start, size_t length, size_t sector_size)
{
    target_flash_s *const flash = calloc(1U, sizeof(*flash));
    if (!flash) {
        return;
    }
    flash->start = start;
    flash->length = length;
    flash->blocksize = sector_size;
    flash->writesize = sector_size;
    flash->erased = 0xffU;
    flash->erase = cc23xx_flash_erase;
    if (start != TI_CC_FLASH_BASE_CCFG) {
        flash->mass_erase = cc23xx_flash_mass_erase;
    }
    flash->write = cc23xx_flash_write;
    target_add_flash(target, flash);
}

static uint64_t cc23xx_mem32_read64(target_s *target, target_addr_t addr)
{
    uint64_t result = 0U;
    target_mem32_read(target, &result, addr, sizeof(result));
    return result;
}

void cc23xx_dp_prepare(adiv5_debug_port_s *const dp)
{
    /*
	 * if SWD CLK line is pulsed during startup of CC23xx,
	 * the device will enter a debug state where the DP is accessible but AHB-AP is blocked
	 * to exit this SACI(SEC-AP Command Interface) mode, a command needs to be sent via the SEC-AP
	 */

    adiv5_swd_clear_error(dp, true);

    DEBUG_TARGET("CC23XX DP targetsel: 0x%08" PRIx32 "\n", dp->targetsel);

    adiv5_access_port_s ap = {.dp = dp, .apsel = TI_CC_SEC_AP};
    uint32_t sec_idr = adiv5_ap_read(&ap, ADIV5_AP_IDR);
    ap.apsel = TI_CC_CFG_AP;
    uint32_t cfg_idr = adiv5_ap_read(&ap, ADIV5_AP_IDR);

    /* Check it's the CC23xx's SEC-AP and CFG-AP IDs */
    if (sec_idr != TI_CC_SEC_AP_IDR || cfg_idr != TI_CC_CFG_AP_IDR) {
        return;
    }

    ap.apsel = TI_CC_AHB_AP;
    uint32_t ahb_idr = adiv5_ap_read(&ap, ADIV5_AP_IDR);
    if (ahb_idr != 0U) {
        DEBUG_TARGET("CC23XX no need to exit SACI AHB IDR is 0x%08" PRIx32 "\n", ap.idr);
        return;
    }

    /* Set up dummy Access Ports on the stack */
    ti_cc_priv_s priv = {
        .cc_password = ti_cc_password,
        .target = NULL,
        .dp = dp,
    };

    uint8_t boot_status = ti_cc_check_boot_status(&priv);

    if (boot_status != BOOTSTA_BOOT_ENTERED_SACI) {
        cc23xx_pulse_nrst();
        cc2xxx_extended_reset_primitive(&priv);
        boot_status = ti_cc_check_boot_status(&priv);
    }

    if (boot_status == BOOTSTA_BOOT_ENTERED_SACI) {
        ti_cc_reset(&priv, false);
        ti_cc_submit_auth(&priv, priv.cc_password);
        ti_cc_exit_saci_halt(&priv, 50U);
    }
}

/* EOF */
