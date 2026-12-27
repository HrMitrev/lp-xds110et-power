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

/* general.h has to be the first in the include chain! */
#include "general.h"
#include <string.h>
#include <stdarg.h>
#include <stdint.h>
#include <target_internal.h>

#include "ti_cc_common.h"
#include "buffer_utils.h"
#include "gdb_packet.h"

/*
 * we need the password to survive between the rescue driver and the main driver,
 * so we allocate it outside the target private storage
 */
char ti_cc_password[CC_DEBUG_PASSWORD_LEN] = TI_CC_PASSWORD;

static const uint8_t saci_cmd_len_words[SACI_CMD_MAX] = {
    0U,                                   /* 0x00 is reserved for future use or not disclosed */
    1U,                                   /* 0x01 No operation */
    1U,                                   /* 0x02 Get test ID */
    1U,                                   /* 0x03 Get die ID */
    1U,                                   /* 0x04 Get non-read-protected CCFG user record */
    1U,                                   /* 0x05 Request password ID for debug auth */
    SACI_DEBUG_SUBMIT_AUTH_CMD_LEN_WORDS, /* 0x06 Submit debug authentication password */
    1U,                                   /* 0x07 Exit SACI, halt at bootloader/app entry */
    1U,                                   /* 0x08 Exit SACI, enter shutdown mode */
    SACI_FLASH_ERASE_CHIP_CMD_LEN_WORDS,  /* 0x09 Erase CCFG and all MAIN sectors (requires key) */
    0U,
    0U,                                           /* 0x0a and 0x0b are RFU or not disclosed */
    SACI_FLASH_PROG_CCFG_SECTOR_CMD_LEN_WORDS,    /* 0x0c Program CCFG sector (requires key) */
    SACI_FLASH_PROG_USER_REC_CMD_LEN_WORDS,       /* 0x0d Program user record in CCFG (requires key) */
    SACI_FLASH_PROG_MAIN_SECTOR_CMD_LEN_WORDS,    /* 0x0e Program part of one MAIN sector (requires key) */
    SACI_FLASH_PROG_MAIN_PIPELINED_CMD_LEN_WORDS, /* 0x0f Program one or more whole MAIN sectors (requires key) */
    SACI_FLASH_VERIFY_MAIN_SECTORS_CMD_LEN_WORDS, /* 0x10 Verify range of MAIN sectors */
    SACI_FLASH_VERIFY_CCFG_SECTOR_CMD_LEN_WORDS,  /* 0x11 Verify CCFG sector */
    SACI_LIFECYCLE_INCR_STATE_CMD_LEN_WORDS,      /* 0x12 Increment device lifecycle state */
    SACI_LIFECYCLE_REQ_FIRST_BDAY_CMD_LEN_WORDS,  /* 0x13 Request first birthday lifecycle */
    SACI_BLDR_APP_RESET_DEVICE_CMD_LEN_WORDS,     /* 0x14 Reset the device */
    1U,                                           /* 0x15 Exit SACI and run bootloader/application */
    1U,                                           /* 0x16 Request flashless test mode */
    1U,                                           /* 0x17 Request flashless tools client mode */
    0U,                                           /* 0x18 Verify FCFG sector (cmd struct not provided) */
    0U,                                           /* 0x19 is reserved for future use or not disclosed */
    SACI_FLASH_PROG_SCFG_SECTOR_CMD_LEN_WORDS,    /* 0x1a Program SCFG sector */
    SACI_FLASH_VERIFY_SCFG_SECTOR_CMD_LEN_WORDS,  /* 0x1b Verify SCFG sector */
};

static inline uint32_t adiv5_dp_read_ignore_errors(adiv5_debug_port_s *const dp, uint16_t addr)
{
    uint32_t result = adiv5_dp_low_access(dp, ADIV5_LOW_READ, addr, 0U);
    if (addr & ADIV5_APnDP) {
        result = adiv5_dp_low_access(dp, ADIV5_LOW_READ, ADIV5_DP_RDBUFF, 0U);
    }

    if (dp->fault == SWD_ACK_NO_RESPONSE) {
        dp->error(dp, true);
        return 0U;
    }

    return result;
}

/*
 * Read data from AP
 */
static inline uint32_t ti_cc_read_from_ap(adiv5_debug_port_s *const dp, uint8_t apsel, uint16_t reg)
{
    adiv5_dp_recoverable_access(dp, ADIV5_LOW_WRITE, ADIV5_DP_SELECT, ((uint32_t)apsel << 24U) | (reg & 0xf0U));
    return adiv5_dp_read(dp, reg);
}

/*
 * Write data to AP
 */
static inline void ti_cc_write_to_ap(adiv5_debug_port_s *const dp, uint8_t apsel, uint16_t reg, uint32_t value)
{
    adiv5_dp_recoverable_access(dp, ADIV5_LOW_WRITE, ADIV5_DP_SELECT, ((uint32_t)apsel << 24U) | (reg & 0xf0U));
    adiv5_dp_write(dp, reg, value);
}

static inline uint32_t ti_cc_bulk_write_to_ap(
    adiv5_debug_port_s *const dp, uint8_t apsel, uint16_t reg, const uint32_t *const data, uint16_t count)
{
    if (data == NULL || count > TI_CC_MAIN_FLASH_SECTOR_SIZE) {
        DEBUG_ERROR("bulk_write_to_ap: failed, invalid parameters\n");
        return UINT32_MAX;
    }

    for (uint16_t word = 0U; word < count; word++) {
        ti_cc_write_to_ap(dp, apsel, reg, data[word]);
    }

    return adiv5_dp_error(dp);
}

/*
 * Send data words
 */
static inline bool ti_cc_saci_send_tx_words(ti_cc_priv_s *priv, const uint32_t *tx_data, uint32_t length)
{
    if (ti_cc_bulk_write_to_ap(priv->dp, TI_CC_SEC_AP, TI_CC_SEC_AP_TXD, tx_data, length) != 0U) {
        DEBUG_ERROR("saci send tx words failed\n");
        return true;
    }

    return SCR_SUCCESS;
}

/*
 * Calculate CRC as per the polynomial mentioned in
 * CC2340R5/CC2745R10 TRM section 9.2(SWCU193A – APRIL 2023 – REVISED AUGUST 2024)
 */
static uint32_t ti_cc_calculate_crc(const uint8_t *data_ptr, uint16_t length, uint16_t zero_pad_len)
{
    if (data_ptr == NULL) {
        DEBUG_ERROR("ti_cc_calculate_crc: data_ptr is NULL\n");
        return 0U;
    }

    /* The LUT is build by selecting every 16th entry in the precalculated CRC32 table that has 256 entries. */
    static const uint32_t crc_rand32_lut[] = {0x00000000U, 0x1db71064U, 0x3b6e20c8U, 0x26d930acU,  //
        0x76dc4190U, 0x6b6b51f4U, 0x4db26158U, 0x5005713cU, 0xedb88320U, 0xf00f9344U, 0xd6d6a3e8U, //
        0xcb61b38cU, 0x9b64c2b0U, 0x86d3d2d4U, 0xa00ae278U, 0xbdbdf21cU};                          //

    uint32_t acc = 0xffffffffU;

    for (size_t i = 0U; i < (length + zero_pad_len); ++i) {
        const uint8_t data = (i < length) ? data_ptr[i] : 0U;
        uint8_t index = (acc & 0x0fU) ^ (data & 0x0fU);
        acc = (acc >> 4U) ^ crc_rand32_lut[index];
        index = (acc & 0x0fU) ^ (data >> 4U);
        acc = (acc >> 4U) ^ crc_rand32_lut[index];
    }

    return (acc ^ 0xffffffffU);
}

/*
 * Wait until SEC_AP TXD_FULL flag clears (device has consumed the last word)
 */
static uint32_t ti_cc_wait_tx_data_clear(ti_cc_priv_s *priv, uint32_t timeout_ms)
{
    platform_timeout_s timeout;
    platform_timeout_set(&timeout, timeout_ms);
    uint32_t txctl = TI_CC_SACI_TXCTL_TXD_FULL;

    do {
        txctl = ti_cc_read_from_ap(priv->dp, TI_CC_SEC_AP, TI_CC_SEC_AP_TXCTL);
    } while ((txctl & TI_CC_SACI_TXCTL_TXD_FULL) && !platform_timeout_is_expired(&timeout));

    if ((txctl & TI_CC_SACI_TXCTL_TXD_FULL) == TI_CC_SACI_TXCTL_TXD_FULL) {
        DEBUG_ERROR("ti_cc_wait_tx_data_clear: timeout, TXCTL=0x%" PRIx32 "\n", txctl);
        return txctl;
    }
    const uint32_t dp_error = adiv5_dp_error(priv->dp);
    if (dp_error != 0U) {
        DEBUG_ERROR("ti_cc_wait_tx_data_clear: dp error END\n");
        return dp_error;
    }

    return dp_error;
}

/*
 * Wait until SEC_AP RXD_FULL flag is set (device has placed a response word)
 */
static uint32_t ti_cc_wait_rx_data_ready(ti_cc_priv_s *priv, uint32_t timeout_ms)
{
    platform_timeout_s timeout;
    platform_timeout_set(&timeout, timeout_ms);
    uint32_t rxctl = 0U;
    do {
        rxctl = ti_cc_read_from_ap(priv->dp, TI_CC_SEC_AP, TI_CC_SEC_AP_RXCTL);
    } while (((rxctl & TI_CC_SACI_RXCTL_RXD_FULL) != TI_CC_SACI_RXCTL_RXD_FULL) &&
        platform_timeout_is_expired(&timeout) == false);

    if ((rxctl & TI_CC_SACI_RXCTL_RXD_FULL) != TI_CC_SACI_RXCTL_RXD_FULL) {
        DEBUG_ERROR("ti_cc_wait_rx_data_ready: timeout, RXCTL=0x%" PRIx32 "\n", rxctl);
        return true;
    }

    return adiv5_dp_error(priv->dp);
}

/*
 * Update the first word of the command with required details
 */
void ti_cc_update_cmd_word(ti_cc_priv_s *priv, uint8_t cmd_id, saci_param_t *cmd, uint16_t cmd_specific)
{
    cmd->common.cmd.cmd_id = cmd_id;
    cmd->common.cmd.resp_seq_num = priv->saci_resp_seq_num;
    cmd->common.cmd.cmd_specific = cmd_specific;
    priv->saci_resp_seq_num++;
}

/*
 * Send a SACI command over the SEC_AP interface
 */
bool ti_cc_saci_send_cmd(ti_cc_priv_s *priv, const saci_param_t *tx_cmd)
{
    /* first clear any previous error */
    (void)adiv5_dp_error(priv->dp);

    if (tx_cmd == NULL || tx_cmd->common.cmd.cmd_id >= SACI_CMD_MAX) {
        return true;
    }

    if (ti_cc_wait_tx_data_clear(priv, TI_CC_SACI_TXD_FULL_CHECK_TIMEOUT) != TI_CC_SACI_TXCTL_TXD_CLEAR) {
        DEBUG_ERROR("Failed to send command, TXD_FULL did not clear\n");
        return true;
    }

    const uint8_t cmd_length = saci_cmd_len_words[tx_cmd->common.cmd.cmd_id];

    ti_cc_write_to_ap(priv->dp, TI_CC_SEC_AP, TI_CC_SEC_AP_TXCTL, TI_CC_SACI_TXCTRL_CMD_START);
    for (uint32_t word = 0U; word < cmd_length; word++) {
        if (word == 1U) {
            /* the first word is the command + parameter, after it, we
			 * have to clear TXCTL to indicate that only data is to follow */
            ti_cc_wait_tx_data_clear(priv, TI_CC_SACI_TXD_FULL_CHECK_TIMEOUT);
            ti_cc_write_to_ap(priv->dp, TI_CC_SEC_AP, TI_CC_SEC_AP_TXCTL, TI_CC_SACI_TXCTL_TXD_CLEAR);
        }
        ti_cc_write_to_ap(priv->dp, TI_CC_SEC_AP, TI_CC_SEC_AP_TXD, ((const uint32_t *)tx_cmd)[word]);
    }

    const uint32_t dp_error = adiv5_dp_error(priv->dp);

    if (dp_error != 0U) {
        /* it is crucial to check for error, as the
		 * following reads in wait_tx_data_clear may
		 * break the interface until reboot of the chip */
        DEBUG_ERROR("saci_send_cmd: dp error END\n");
        return true;
    }

    if (ti_cc_wait_tx_data_clear(priv, TI_CC_SACI_TXD_FULL_CHECK_TIMEOUT) != TI_CC_SACI_TXCTL_TXD_CLEAR) {
        DEBUG_ERROR("saci_send_cmd: clear fail END\n");
        return true;
    }

    return dp_error;
}

static saci_simple_resp_t ti_cc_saci_read_simple_response(ti_cc_priv_s *priv)
{
    saci_simple_resp_t resp = {
        .s_cmd_id = 0U,
        .s_resp_seq_num = 0U,
        .s_data_word_count = 0U,
        .s_result = SCR_CMD_FAILED,
    };

    if (ti_cc_wait_rx_data_ready(priv, TI_CC_SACI_RXD_READY_CHECK_TIMEOUT) != false) {
        DEBUG_ERROR("Failed to read response, RXD_FULL did not set\n");
        return resp;
    }

    uint32_t raw_resp_data = ti_cc_read_from_ap(priv->dp, TI_CC_SEC_AP, TI_CC_SEC_AP_RXD);
    write_le4((uint8_t *)&resp, 0U, raw_resp_data);

    if (resp.s_data_word_count > 0U) {
        DEBUG_ERROR("not a simple response -> has %u additional words\n", resp.s_data_word_count);
        return (saci_simple_resp_t){
            .s_result = 0xffU, .s_cmd_id = 0xffU, .s_resp_seq_num = 0xffU, .s_data_word_count = 0xffU};
    }

    if (adiv5_dp_error(priv->dp) != 0U) {
        return (saci_simple_resp_t){
            .s_result = 0xffU, .s_cmd_id = 0xffU, .s_resp_seq_num = 0xffU, .s_data_word_count = 0xffU};
    }

    priv->last_response_code = resp.s_result;
    return resp;
}

/*
 * Check RXD status flag through Sec-AP interface to understand if the device
 * had data to be sent to the host and read from RXD
 */
static uint32_t ti_cc_saci_read_response(ti_cc_priv_s *priv, saci_resp_t *cmd_resp)
{
    if (cmd_resp == NULL) {
        DEBUG_ERROR("cmd_resp is NULL\n");
        priv->last_response_code = EXTN_NULL_PARAMETER;
        goto return_early_error;
    }

    memset(cmd_resp, 0U, sizeof(cmd_resp[0U]));
    cmd_resp->result = SCR_CMD_FAILED;

    for (uint8_t resp_word_idx = 0U, resp_additional_len = 0U; resp_word_idx <= resp_additional_len; ++resp_word_idx) {
        size_t resp_byte_idx = resp_word_idx * 4U;
        if (resp_byte_idx > (sizeof(saci_resp_t) - 4U)) {
            DEBUG_ERROR("Response buffer overflow\n");
            priv->last_response_code = EXTN_RESP_OVERFLOW;
            goto return_early_error;
        }
        if (ti_cc_wait_rx_data_ready(priv, TI_CC_SACI_RXD_READY_CHECK_TIMEOUT) != SCR_SUCCESS) {
            DEBUG_ERROR("Failed to read response, RXD_FULL did not set\n");
            priv->last_response_code = EXTN_RXDATA_TIMEOUT;
            goto return_early_error;
        }
        uint32_t raw_resp_data = ti_cc_read_from_ap(priv->dp, TI_CC_SEC_AP, TI_CC_SEC_AP_RXD);
        write_le4((uint8_t *)cmd_resp, resp_byte_idx, raw_resp_data);
        resp_additional_len = cmd_resp->data_word_count;
    }

    priv->last_response_code = cmd_resp->result;
return_early_error:
    return priv->last_response_code;
}

uint64_t cc2xxx_get_dev_part_id(adiv5_debug_port_s *const dp)
{
    /* Read DEVICE_ID and PART_ID from CFG_AP */
    const uint32_t device_id_raw = ti_cc_read_from_ap(dp, TI_CC_CFG_AP, TI_CC_CFG_AP_DEVICE_ID);
    const uint32_t part_id = ti_cc_read_from_ap(dp, TI_CC_CFG_AP, TI_CC_CFG_AP_PART_ID);
    const uint32_t device_id = device_id_raw & 0x0fffffffU;

    uint64_t dev_part_id = ((uint64_t)device_id << 32U) | part_id;

    return dev_part_id;
}

static bool ti_cc_wait_power_up_aps(adiv5_debug_port_s *const dp)
{
    /* this should be called after reset, to request power up of the APs */

    platform_timeout_s timeout;
    platform_timeout_set(&timeout, 250U);

    const uint32_t ctrlstat_req =
        ADIV5_DP_CTRLSTAT_CSYSPWRUPREQ | ADIV5_DP_CTRLSTAT_CDBGPWRUPREQ | ADIV5_DP_CTRLSTAT_CDBGRSTREQ;

    /* Wait for acknowledge */
    uint32_t status = 0U;
    while (status != (ADIV5_DP_CTRLSTAT_CSYSPWRUPACK | ADIV5_DP_CTRLSTAT_CDBGPWRUPACK)) {
        /* Write request for system and debug power up */
        adiv5_dp_write(dp, ADIV5_DP_CTRLSTAT, ctrlstat_req);
        platform_delay(15U);
        /* the initial read will cause dp->fault == SWD_ACK_NO_RESPONSE and return 0 */
        status = adiv5_dp_read_ignore_errors(dp, ADIV5_DP_CTRLSTAT);
        status &= (ADIV5_DP_CTRLSTAT_CSYSPWRUPACK | ADIV5_DP_CTRLSTAT_CDBGPWRUPACK);
        if (status == (ADIV5_DP_CTRLSTAT_CSYSPWRUPACK | ADIV5_DP_CTRLSTAT_CDBGPWRUPACK))
            break;
        if (platform_timeout_is_expired(&timeout)) {
            DEBUG_WARN("adiv5: power-up failed\n");
            return (bool)SCR_CMD_FAILED;
        }
    }

    return SCR_SUCCESS;
}

/*
 * Check the boot status of the CC device
 */
uint8_t ti_cc_check_boot_status(ti_cc_priv_s *priv)
{
    uint32_t result;
    uint8_t bootsta;

    /*
	************************************************
	** BOOTSTA[6] ** BOOTSTA[7] ****** mode *********
	**      0           0           In boot code    *
	**      0           1           In boot loader  *
	**      1           1           In application  *
	************************************************
	*/

    /* if we attempt to read immediately after reset, an exception may be thrown */
    result = ti_cc_read_from_ap(priv->dp, TI_CC_CFG_AP, TI_CC_CFG_AP_DEVICE_STATUS);

    /* CFG-AP: DEVICESTATUS:BOOTSTA (bit 15:8 in the DEVICESTATUS register in CFG-AP) */
    bootsta = (uint8_t)((result >> 8) & 0xff);
    DEBUG_INFO("bootsta - 0x%" PRIx32 " lifecycle - 0x%" PRIx32 " swdsel - 0x%" PRIx32 " msb 16bit - 0x%" PRIx32 "\n",
        (result >> 8) & 0xff, (result) & 0xff, (result >> 16) & 0x1, (result >> 16) & 0xffff);

    switch ((bootsta & BOOTSTA_MODE_M)) {
    case BOOTSTA_MODE_BOOT:
        DEBUG_INFO("Device is in BOOT CODE\n");
        break;
    case BOOTSTA_MODE_BLDR:
        DEBUG_INFO("Device is in BOOT LOADER\n");
        break;
    case BOOTSTA_MODE_APP:
        DEBUG_INFO("Device is in APPLICATION\n");
        break;
    default:
        DEBUG_ERROR("Unknown boot status\n");
    }

    return bootsta;
}

/*
 * Verify the CCFG sector of the CC device
 */
uint32_t ti_cc_verify_ccfg(ti_cc_priv_s *priv, const void *buffer, bool quick_check)
{
    if (buffer != NULL) {
        memcpy(priv->ccfg_sector, buffer, TI_CC_CCFG_FLASH_SECTOR_SIZE);
        priv->ccfg_flash_flags = 0U;
        cc2xxx_handle_ccfg(priv);
    }

    uint8_t ccfg_flash_valid_flags = (BOOT_CRC_VALID_FLAG | CENTRAL_CRC_VALID_FLAG | DEBUG_CRC_VALID_FLAG);
    if ((priv->ccfg_flash_flags & USERDATA_EMPTY_FLAG) != USERDATA_EMPTY_FLAG) {
        ccfg_flash_valid_flags |= USERDATA_CRC_VALID_FLAG;
    }

    if ((priv->ccfg_flash_flags & ccfg_flash_valid_flags) == ccfg_flash_valid_flags &&
        quick_check == TI_CC_VERIFY_QUICK) {
        DEBUG_INFO("CCFG sector is valid (quick_check == true)\n");
        return SCR_SUCCESS;
    }

    /*
	 * quick_check == TI_CC_VERIFY_VERBOSE :
	 * therefore we have to verify the CCFG sector by sending a SACI command to the device
	 */

    saci_param_t cmd;
    ti_cc_update_cmd_word(priv, SACI_CMD_FLASH_VERIFY_CCFG_SECTOR, &cmd, 0U);
    cmd.flash_verify_ccfg_sector.exp_boot_config_crc32 = priv->ccfg_boot_crc32;
    cmd.flash_verify_ccfg_sector.exp_central_crc32 = priv->ccfg_central_crc32;
    cmd.flash_verify_ccfg_sector.exp_userrec_crc32 = priv->ccfg_userdata_crc32;
    cmd.flash_verify_ccfg_sector.exp_debug_cfg_crc32 = priv->ccfg_debug_crc32;

    cmd.flash_verify_ccfg_sector.ccfg_verify_options |=
        ((priv->ccfg_flash_flags & USERDATA_EMPTY_FLAG) == USERDATA_EMPTY_FLAG) ? CCFG_VERIFY_OPTION_SKIP_USER_REC : 0U;
    cmd.flash_verify_ccfg_sector.ccfg_verify_options |= CCFG_VERIFY_OPTION_CRC_CHECK;
    cmd.flash_verify_ccfg_sector.ccfg_verify_options &= ~CCFG_VERIFY_OPTION_BLANK_CHECK;

    if (ti_cc_saci_send_cmd(priv, &cmd) != false) {
        DEBUG_ERROR("Failed to send CCFG verify command\n");
        return true;
    }

    return ti_cc_saci_read_simple_response(priv).s_result;
}

bool ti_cc_exit_saci_run(ti_cc_priv_s *priv, uint32_t timeout_ms)
{
    uint8_t bootsta;
    saci_param_t cmd;
    ti_cc_update_cmd_word(priv, SACI_CMD_BLDR_APP_EXIT_SACI_RUN, &cmd, 0U);

    /*
	 * this will efectively cause reset of the chip
	 * (Every time we exit SACI, all SRAM is cleared and reset is issued)
	 */
    if (ti_cc_saci_send_cmd(priv, &cmd) != false) {
        DEBUG_ERROR("Failed to send Exit SACI Run command\n");
        return true;
    }

    cc2xxx_extended_reset_primitive(priv);

    platform_timeout_s timeout;
    platform_timeout_set(&timeout, timeout_ms);
    do {
        platform_delay(10U);
        bootsta = ti_cc_check_boot_status(priv);
        if (bootsta >= BOOTSTA_BLDR_STARTED && bootsta < BOOTSTA_BLDR_COMPLETE) {
            DEBUG_INFO("running in BL 0x%02" PRIx16 "\n", bootsta);
            break;
        }
    } while (bootsta > BOOTSTA_APP_WAITLOOP_DBGPROBE && platform_timeout_is_expired(&timeout) == false);

    if (platform_timeout_is_expired(&timeout)) {
        DEBUG_ERROR("Failed to Exit SACI RUN\n");
        return true;
    }

    return (adiv5_dp_error(priv->dp) != 0U);
}

bool ti_cc_exit_saci_halt(ti_cc_priv_s *priv, uint32_t timeout_ms)
{
    uint8_t bootsta;
    saci_param_t cmd;
    ti_cc_update_cmd_word(priv, SACI_CMD_DEBUG_EXIT_SACI_HALT, &cmd, 0U);

    /*
	 * this will efectively cause reset of the chip
	 * (Every time we exit SACI, all SRAM is cleared and reset is issued)
	 */
    if (ti_cc_saci_send_cmd(priv, &cmd) != false) {
        DEBUG_ERROR("Failed to send Exit SACI Run command\n");
        goto return_failure;
    }

    cc2xxx_extended_reset_primitive(priv);

    platform_timeout_s timeout;
    platform_timeout_set(&timeout, timeout_ms);
    do {
        platform_delay(10U);
        bootsta = ti_cc_check_boot_status(priv);
        if (bootsta == BOOTSTA_BLDR_WAITLOOP_DBGPROBE) {
            DEBUG_INFO("halted in the booloader\n");
            goto return_success;
        }
    } while (bootsta != BOOTSTA_APP_WAITLOOP_DBGPROBE && platform_timeout_is_expired(&timeout) == false);

    if (platform_timeout_is_expired(&timeout)) {
        DEBUG_ERROR("Failed to Exit SACI and HALT\n");
        goto return_failure;
    }

    DEBUG_INFO("halted in the app\n");

return_success:
    return SCR_SUCCESS;
return_failure:
    return (bool)SCR_CMD_FAILED;
}

bool ti_cc_exit_saci_shutdown(ti_cc_priv_s *priv)
{
    saci_param_t cmd;
    ti_cc_update_cmd_word(priv, SACI_CMD_DEBUG_EXIT_SACI_SHUTDOWN, &cmd, 0U);

    if (ti_cc_saci_send_cmd(priv, &cmd) != false) {
        DEBUG_ERROR("Failed to send Exit SACI Run command\n");
        return SCR_CMD_FAILED;
    }

    return SCR_SUCCESS;
}

uint64_t ti_cc_req_pwd_id(ti_cc_priv_s *priv)
{
    saci_param_t cmd;
    ti_cc_update_cmd_word(priv, SACI_CMD_DEBUG_REQ_PWD_ID, &cmd, 0U);

    if (ti_cc_saci_send_cmd(priv, &cmd) != false) {
        DEBUG_ERROR("Failed to send SACI debug_req_pwd_id command\n");
        return UINT64_MAX;
    }

    saci_resp_t cmd_resp;
    if (ti_cc_saci_read_response(priv, &cmd_resp) != SCR_SUCCESS) {
        return UINT64_MAX;
    }

    uint64_t pwd_id = read_le8((uint8_t *)cmd_resp.debug_req_pwdid, 0U);

    if (pwd_id == 0U) {
        DEBUG_INFO("no password is required\n");
    } else {
        DEBUG_INFO("password required: 0x%08" PRIx32 "%08" PRIx32 "\n", (uint32_t)(pwd_id >> 32U), (uint32_t)pwd_id);
    }

    return pwd_id;
}

uint32_t ti_cc_noop(ti_cc_priv_s *priv)
{
    saci_param_t cmd;
    ti_cc_update_cmd_word(priv, SACI_CMD_MISC_NO_OPERATION, &cmd, 0U);

    if (ti_cc_saci_send_cmd(priv, &cmd) != false) {
        DEBUG_ERROR("Failed to send SACI noop command\n");
        return true;
    }

    return ti_cc_saci_read_simple_response(priv).s_result;
}

void cc2xxx_extended_reset_primitive(ti_cc_priv_s *priv)
{
    /* now power up the APs */
    ti_cc_wait_power_up_aps(priv->dp);
}

uint32_t ti_cc_reset(ti_cc_priv_s *priv, bool wait_swd_disconnect)
{
    uint32_t ret = UINT32_MAX;
    saci_param_t cmd;
    ti_cc_update_cmd_word(priv, SACI_CMD_BLDR_APP_RESET_DEVICE, &cmd, wait_swd_disconnect);
    DEBUG_INFO("wait_swd_disconnect=0x%" PRIx16 "\n", cmd.bldr_app_reset_device.wait_swd_disconnect);

    ti_cc_wait_tx_data_clear(priv, TI_CC_SACI_TXD_FULL_CHECK_TIMEOUT);
    ti_cc_write_to_ap(priv->dp, TI_CC_SEC_AP, TI_CC_SEC_AP_TXCTL, TI_CC_SACI_TXCTRL_CMD_START);
    ti_cc_write_to_ap(priv->dp, TI_CC_SEC_AP, TI_CC_SEC_AP_TXD, *(uint32_t *)&cmd);

    if (wait_swd_disconnect == false) {
        /* just wait for the device to reset and be ready again */
        cc2xxx_extended_reset_primitive(priv);
        return SCR_SUCCESS;
    }

    /* for now SWD disconnect procedure is not known */
    return SCR_CMD_FAILED;

    /*
	 * or else ..
	 * if we set the wait_swd_disconnect flag, the device will not reset until
	 * SWD is disnonnected, so we can check the response
	 */
    uint32_t txctl = ti_cc_wait_tx_data_clear(priv, 20U);
    if (txctl != TI_CC_SACI_TXCTL_TXD_CLEAR) {
        DEBUG_INFO("tx not clear after reset TXCTL=0x%" PRIx32 "\n", txctl);
    }

    ret = ti_cc_saci_read_simple_response(priv).s_result;
    DEBUG_INFO("reset response=0x%" PRIx32 "\n", ret);

    uint8_t bootsta;
    platform_timeout_s timeout;
    platform_timeout_set(&timeout, TI_CC_SACI_SOFT_RESET_TIMEOUT);
    do {
        platform_delay(10U);
        bootsta = ti_cc_check_boot_status(priv);
    } while (bootsta != BOOTSTA_BOOT_WAIT_SWD_DISCONNECT && platform_timeout_is_expired(&timeout) == false);

    if (platform_timeout_is_expired(&timeout)) {
        DEBUG_ERROR("Failed to reboot past SACI\n");
        ret |= ((uint32_t)SCR_CMD_FAILED << 16U);
    } else {
        DEBUG_INFO("reset response=0x%" PRIx32 " now do a very long wait..\n", ret);
        /* unfortunately, so far I don't know what is expected, so SWD is considered disconnected.. */
        /* adiv5_dp_write(priv->dp, ADIV5_DP_CTRLSTAT, 0U); */
        platform_delay(2000U);
    }

    cc2xxx_extended_reset_primitive(priv);
    return ret;
}

/*
 * Erase command - ccfg and main
 */
uint32_t ti_cc_saci_erase(ti_cc_priv_s *priv)
{
    uint8_t bootsta = ti_cc_check_boot_status(priv);
    if (bootsta != BOOTSTA_BOOT_ENTERED_SACI) {
        DEBUG_ERROR("Erase Failure, not in SACI\n");
        return true;
    }

    saci_param_t cmd;
    ti_cc_update_cmd_word(priv, SACI_CMD_FLASH_ERASE_CHIP, &cmd, 0U);
    cmd.flash_erase_chip.retain_main_sectors = false;
    cmd.flash_erase_chip.key = TI_CC_FLASH_KEY;
    if (ti_cc_saci_send_cmd(priv, &cmd) != false) {
        DEBUG_ERROR("Erase Command Failure\n");
        return true;
    }

    saci_resp_t cmd_resp;
    uint32_t resp = ti_cc_saci_read_response(priv, &cmd_resp);
    DEBUG_INFO("Erase retained sectors: %" PRIx32 " %" PRIx32 " %" PRIx32 "\n", cmd_resp.flash_erase_chip_retain[0U],
        cmd_resp.flash_erase_chip_retain[1U], cmd_resp.flash_erase_chip_retain[2U]);

    if (resp != SCR_SUCCESS) {
        DEBUG_ERROR("Erase Command Response Failure\n");
        return resp;
    }

    priv->chip_erased = true;
    /* if the erase was successful, main flash and ccfg are empty */
    priv->ccfg_empty = true;
    priv->main_empty = true;

    return SCR_SUCCESS;
}

void cc2xxx_handle_ccfg(ti_cc_priv_s *priv)
{
    priv->ccfg_flash_flags = 0U;

    uint8_t *boot_crc_start = (priv->ccfg_sector + BOOT_CCFG_START_IDX);
    priv->ccfg_boot_crc32 = ti_cc_calculate_crc(boot_crc_start, BOOT_CCFG_CRC_LEN, 0U);
    uint8_t *central_crc_start = (priv->ccfg_sector + CENTRAL_CCFG_START_IDX);
    priv->ccfg_central_crc32 = ti_cc_calculate_crc(central_crc_start, CENTRAL_CCFG_CRC_LEN, 0U);
    uint8_t *debug_crc_start = (priv->ccfg_sector + DEBUG_CCFG_START_IDX);
    priv->ccfg_debug_crc32 = ti_cc_calculate_crc(debug_crc_start, DEBUG_CCFG_CRC_LEN, 0U);
    uint8_t *userdata_crc_start = (priv->ccfg_sector + USERDATA_CCFG_START_IDX);
    priv->ccfg_userdata_crc32 = ti_cc_calculate_crc(userdata_crc_start, USERDATA_CCFG_CRC_LEN, 0U);

    DEBUG_INFO("CC23XX boot crc32: 0x%08" PRIx32 "\n", priv->ccfg_boot_crc32);
    DEBUG_INFO("CC23XX central crc32: 0x%08" PRIx32 "\n", priv->ccfg_central_crc32);
    DEBUG_INFO("CC23XX userdata crc32: 0x%08" PRIx32 "\n", priv->ccfg_userdata_crc32);
    DEBUG_INFO("CC23XX debug crc32: 0x%08" PRIx32 "\n", priv->ccfg_debug_crc32);

    uint32_t boot_crc_value = read_le4(boot_crc_start, BOOT_CCFG_CRC_LEN);
    if (priv->ccfg_boot_crc32 != boot_crc_value) {
        DEBUG_ERROR("CC23XX boot crc32 is invalid\n");
        DEBUG_INFO("CC23XX written boot crc32: 0x%08" PRIx32 "\n", boot_crc_value);
    } else {
        priv->ccfg_flash_flags |= BOOT_CRC_VALID_FLAG;
        /* if the boot crc is valid, we can assume that the ccfg is not empty */
        priv->ccfg_empty = false;
    }

    uint32_t central_crc_value = read_le4(central_crc_start, CENTRAL_CCFG_CRC_LEN);
    if (priv->ccfg_central_crc32 != central_crc_value) {
        DEBUG_INFO("CC23XX central crc32 may be invalid\n");
    } else {
        priv->ccfg_flash_flags |= CENTRAL_CRC_VALID_FLAG;
    }

    uint32_t debug_crc_value = read_le4(debug_crc_start, DEBUG_CCFG_CRC_LEN);
    if (priv->ccfg_debug_crc32 != debug_crc_value) {
        DEBUG_ERROR("CC23XX debug crc32 is invalid\n");
    } else {
        priv->ccfg_flash_flags |= DEBUG_CRC_VALID_FLAG;
    }

    uint32_t userdata_crc_value = read_le4(userdata_crc_start, USERDATA_CCFG_CRC_LEN);
    if (userdata_crc_value == 0xffffffffU || priv->ccfg_userdata_crc32 == 0x8f05a5bfU) {
        DEBUG_INFO("CC23XX userdata crc: 0x%08" PRIx32 "\n", userdata_crc_value);
        DEBUG_INFO("CC23XX userdata is empty\n");
        priv->ccfg_flash_flags |= USERDATA_EMPTY_FLAG;
        priv->ccfg_userdata_crc32 = userdata_crc_value;
    } else if (priv->ccfg_userdata_crc32 != *(uint32_t *)(userdata_crc_start + USERDATA_CCFG_CRC_LEN)) {
        DEBUG_ERROR("CC23XX userdata crc32 is invalid\n");
    } else {
        priv->ccfg_flash_flags |= USERDATA_CRC_VALID_FLAG;
    }
}

/*
 * Program CCFG
 */
static uint32_t ti_cc_write_ccfg(ti_cc_priv_s *priv, const uint8_t *buffer)
{
    /* ti_cc_verify_ccfg() will copy the buffer into priv->ccfg_sector and calculate the new CRCs */
    uint32_t verify_resp_code = ti_cc_verify_ccfg(priv, buffer, TI_CC_VERIFY_VERBOSE);
    if (verify_resp_code == SCR_SUCCESS) {
        /*
		 * the verbose verification will calculate the CRCs of the buffer and
		 * compare them to the corresponding actual CRCs in the CCFG sector
		 * if they match, return SUCCESS and skip the programming step
		 */
        DEBUG_INFO("CCFG early verify success\n");
        return SCR_SUCCESS;
    }

    saci_param_t cmd;
    ti_cc_update_cmd_word(priv, SACI_CMD_FLASH_PROG_CCFG_SECTOR, &cmd, 0U);
    cmd.flash_prog_ccfg_sector.key = TI_CC_FLASH_KEY;
    cmd.flash_prog_ccfg_sector.skip_user_rec = 1U;

    if (ti_cc_saci_send_cmd(priv, &cmd) != false) {
        DEBUG_ERROR("CCFG Cmd Fail\n");
        return true;
    }

    if (ti_cc_saci_send_tx_words(priv, (const uint32_t *)buffer, TI_CC_CCFG_SECTOR_SIZE_WORDS) != SCR_SUCCESS) {
        DEBUG_ERROR("CCFG Tx Fail\n");
        return true;
    }

    uint16_t flash_resp_code = ti_cc_saci_read_simple_response(priv).s_result;
    if (flash_resp_code == SCR_NOT_ALLOWED) {
        DEBUG_INFO("Error: you may need to do mass erase first\n");
    }

    return flash_resp_code;
}

uint32_t ti_cc_verify_main(ti_cc_priv_s *priv, const void *buffer, uint32_t base, uint16_t byte_count)
{
    saci_param_t cmd;
    if (buffer == NULL || byte_count == 0U) {
        ti_cc_update_cmd_word(priv, SACI_CMD_FLASH_VERIFY_MAIN_SECTORS, &cmd, FLASH_VERIFY_BLANK_CHECK);
        cmd.flash_verify_main_sectors.byte_count = TI_CC_MAIN_FLASH_SECTOR_SIZE;
        cmd.flash_verify_main_sectors.expected_crc32 = 0U;
    } else {
        ti_cc_update_cmd_word(priv, SACI_CMD_FLASH_VERIFY_MAIN_SECTORS, &cmd, FLASH_VERIFY_CRC32);
        cmd.flash_verify_main_sectors.byte_count = byte_count;
        cmd.flash_verify_main_sectors.expected_crc32 = ti_cc_calculate_crc(buffer, byte_count, 0U);
    }
    cmd.flash_verify_main_sectors.first_sector_addr = base;

    if (ti_cc_saci_send_cmd(priv, &cmd) != false) {
        DEBUG_ERROR("Send verify cmd failed\n");
        return SCR_CMD_FAILED;
    }

    saci_simple_resp_t resp = ti_cc_saci_read_simple_response(priv);
    DEBUG_INFO("%s verify resp: 0x%02" PRIx16 " \n",
        cmd.flash_verify_main_sectors.blank_check == FLASH_VERIFY_CRC32 ? "CRC32" : "Blank", resp.s_result);

    if (resp.s_result != SCR_SUCCESS) {
        DEBUG_ERROR("Verify Command Response Failure\n");
    }

    return resp.s_result;
}

/*
 * Program Main Flash
 */
static uint32_t ti_cc_write_main(ti_cc_priv_s *priv, const void *buffer, uint32_t base, uint16_t byte_count)
{
    saci_param_t cmd;
    ti_cc_update_cmd_word(priv, SACI_CMD_FLASH_PROG_MAIN_SECTOR, &cmd, byte_count);
    cmd.flash_prog_main_sector.first_byte_addr = base;
    cmd.flash_prog_main_sector.key = TI_CC_FLASH_KEY;

    if (ti_cc_saci_send_cmd(priv, &cmd) != false) {
        DEBUG_ERROR("Send Main Flash cmd failed\n");
        return SCR_CMD_FAILED;
    }

    uint32_t word_count = (byte_count / sizeof(uint32_t));
    if (ti_cc_saci_send_tx_words(priv, (const uint32_t *)buffer, word_count) != SCR_SUCCESS) {
        DEBUG_ERROR("Main Flash data send failed\n");
        return EXTN_MAIN_PROG_FAIL;
    }

    return ti_cc_saci_read_simple_response(priv).s_result;
}

uint32_t ti_cc_write_flash_page(ti_cc_priv_s *priv, const void *const buffer, uint32_t base, uint16_t byte_count)
{
#ifdef TI_CC_EXTRA_DEBUG_RETURN_CODES
    /* these checks are not really needed because the flash layer guarantees them */
    if (byte_count > TI_CC_MAIN_FLASH_SECTOR_SIZE || byte_count == 0U) {
        return SCR_INVALID_SIZE_PARAM;
    }
    if (base % TI_CC_MAIN_FLASH_SECTOR_SIZE != 0U) {
        return SCR_INVALID_ADDRESS_PARAM;
    }
    if (base > TI_CC_FLASH_BASE_CCFG) {
        return EXTN_CCFG_OVER_LIMIT;
    } else if (base > TI_CC_FLASH_BASE_MAIN + (priv->part->flash_kb * 1024U)) {
        return EXTN_BASE_OVER_LIMIT;
    }
    if (byte_count % sizeof(uint32_t) != 0U) {
        return EXTN_UNALIGNED_SIZE;
    }
#endif

    /* be sure the following funcitons are called with correct parameters:
	 * ti_cc_write_ccfg() - buffer must be TI_CC_CCFG_FLASH_SECTOR_SIZE bytes long
	 * ti_cc_write_main() - buffer must be aligned to 4 bytes
	 * ti_cc_write_main() - base must be >= TI_CC_FLASH_BASE_MAIN and < TI_CC_FLASH_BASE_MAIN + flash_size
	 */
    uint32_t resp;
    switch (base) {
    case TI_CC_FLASH_BASE_CCFG:
        resp = ti_cc_write_ccfg(priv, buffer);
        bool quick_verify = (resp == SCR_SUCCESS) ? TI_CC_VERIFY_QUICK : TI_CC_VERIFY_VERBOSE;
        resp |= (ti_cc_verify_ccfg(priv, NULL, quick_verify) << 16U);
        break;
    default:
        priv->main_empty = false;
        priv->chip_erased = false;
        resp = ti_cc_write_main(priv, buffer, base, byte_count);
        if (priv->programming_verify_main == true) {
            resp |= (ti_cc_verify_main(priv, buffer, base, byte_count) << 16U);
        }
    }

    return resp;
}

uint32_t ti_cc_submit_auth(ti_cc_priv_s *priv, const char *const password)
{
    saci_param_debug_submit_auth_t debug_submit_auth;
    memset(&debug_submit_auth, 0U, sizeof(debug_submit_auth));
    ti_cc_update_cmd_word(priv, SACI_CMD_DEBUG_SUBMIT_AUTH, (saci_param_t *)&debug_submit_auth, 0U);

    int ret = snprintf((char *)debug_submit_auth.pwd, CC_DEBUG_PASSWORD_LEN, "%s", password);

    debug_submit_auth.word_count = ((ret + 3U) / 4U);

    if (ret < 0 || debug_submit_auth.word_count < 3U || debug_submit_auth.word_count > CC_DEBUG_PASSWORD_WORDS) {
        /* the password should be at least 3 words as per the TRM section 8.3.2.2.2 */
        DEBUG_ERROR("Submit Auth - password invalid len\n");
        return UINT32_MAX;
    }

    if (ti_cc_saci_send_cmd(priv, (saci_param_t *)&debug_submit_auth) != false) {
        DEBUG_ERROR("Submit Auth cmd failed\n");
        return true;
    }

    return ti_cc_saci_read_simple_response(priv).s_result;
}

bool ti_cc_cmd_pass(target_s *target, int argc, const char **argv)
{
    (void)target;

    if (argc >= 2) {
        const size_t uargc = (size_t)argc;
        size_t len = CC_DEBUG_PASSWORD_LEN;
        for (size_t i = 1U; (i < uargc) && (len >= 2U); i++) {
            const size_t offset = CC_DEBUG_PASSWORD_LEN - len;
            len -= 1U; /* for a space character */
            int ret = snprintf(ti_cc_password + offset, len, "%s", argv[i]);
            const size_t uret = (size_t)ret;
            if (ret > 0 && uret < len) {
                len -= uret;
                const char space = i + 1U < uargc ? ' ' : '\0';
                ti_cc_password[offset + uret] = space;
            } else {
                gdb_outf("Password too long\n");
                ti_cc_password[CC_DEBUG_PASSWORD_LEN - 1U] = '\0';
                break;
            }
        }
    } else {
        gdb_outf("usage:\n mon pass <password>\n");
    }

    gdb_outf("Current password: <%s>\n", ti_cc_password);
    return true;
}

/* EOF */
