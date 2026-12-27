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

#ifndef TI_CC_COMMON_H
#define TI_CC_COMMON_H

#include <stdbool.h>
#include <assert.h>
#include "adiv5.h"

#define TI_CC_SEC_AP_IDR 0x002e0000U /* CC23xx SEC-AP IDR value */
#define TI_CC_CFG_AP_IDR 0x002e0001U /* CC23xx CFG-AP IDR value */
#define TI_CC_AHB_AP     0U          /* Standard Cortex-M MEM-AP */
#define TI_CC_CFG_AP     1U          /* Config AP - device identification and status */
#define TI_CC_SEC_AP     2U          /* Security AP - SACI bootloader interface */

#define TI_CC_CFG_AP_REG(reg)      ADIV5_AP_REG(reg)
#define TI_CC_SEC_AP_REG(reg)      ADIV5_AP_REG(reg)
#define TI_CC_CFG_AP_DEVICE_ID     TI_CC_CFG_AP_REG(0x000U)
#define TI_CC_CFG_AP_PART_ID       TI_CC_CFG_AP_REG(0x004U)
#define TI_CC_CFG_AP_DEVICE_STATUS TI_CC_CFG_AP_REG(0x00cU)
#define TI_CC_SEC_AP_TXD           TI_CC_SEC_AP_REG(0x00U)
#define TI_CC_SEC_AP_TXCTL         TI_CC_SEC_AP_REG(0x04U)
#define TI_CC_SEC_AP_RXD           TI_CC_SEC_AP_REG(0x08U)
#define TI_CC_SEC_AP_RXCTL         TI_CC_SEC_AP_REG(0x0cU)
#define TI_CC_SEC_AP_SPEC_AUTH     TI_CC_SEC_AP_REG(0x100U)
#define TI_CC_SEC_AP_DBGCTL        TI_CC_SEC_AP_REG(0x11cU)

#define TI_CC_RESET_TO_SACI false
#define TI_CC_RESET_TO_APP  true

#define TI_CC_HALT_AFTER_AUTH true
#define TI_CC_RUN_AFTER_AUTH  false

#define TI_CC_VERIFY_QUICK   true
#define TI_CC_VERIFY_VERBOSE false

#ifdef CC_PASSWORD
#define Q(x)           #x
#define QUOTE(x)       Q(x)
#define TI_CC_PASSWORD QUOTE(CC_PASSWORD)
#else
//the password should be at least 9 characters long
#define TI_CC_PASSWORD "012345678"
#endif

/* Flash region base addresses */
#define TI_CC_FLASH_BASE_MAIN 0x00000000U
#define TI_CC_FLASH_BASE_CCFG 0x4e020000U
#define TI_CC_FLASH_BASE_SCFG 0x4e040000U
#define TI_CC_SRAM_BASE       0x20000000U

/* Magic key used by Flash Commands */
#define TI_CC_FLASH_KEY 0xb7e3a08f

// Size of one MAIN flash sector, in number of words (32-bit)
#define TI_CC_MAIN_SECTOR_SIZE_WORDS 512U
// Size of one SCFG flash sector, in number of words (32-bit)
#define TI_CC_SCFG_SECTOR_SIZE_WORDS 256U
// Size of one MAIN flash sector, in bytes
#define TI_CC_MAIN_FLASH_SECTOR_SIZE 2048U

#define TI_CC_CCFG_FLASH_SECTOR_SIZE 2048U
#define TI_CC_CCFG_SECTOR_SIZE_WORDS 512U

#define CC_DEBUG_PASSWORD_LEN   64U
#define CC_DEBUG_PASSWORD_WORDS ((CC_DEBUG_PASSWORD_LEN + 3U) / sizeof(uint32_t))
/* the current longest driver name will not exceed 40 bytes */
#define CC_DRIVER_NAME_LEN 46U

#define SACI_CCFG_USER_REC_SIZE  128U
#define SACI_CCFG_USER_REC_WORDS ((SACI_CCFG_USER_REC_SIZE + 3U) / sizeof(uint32_t))

#define TI_CC_SACI_TXD_FULL_CHECK_TIMEOUT  1000U
#define TI_CC_SACI_RXD_READY_CHECK_TIMEOUT 3000U
#define TI_CC_SACI_EXIT_SACI_HALT_TIMEOUT  1500U
#define TI_CC_SACI_SOFT_RESET_TIMEOUT      500U

//SACI Tx Flags
#define TI_CC_SACI_TXCTL_TXD_CLEAR (0U << 0U)
#define TI_CC_SACI_TXCTL_TXD_FULL  (1U << 0U)
//we write this bit at first word of the command
#define TI_CC_SACI_TXCTRL_CMD_START (1U << 1U)

//SACI Rx Flags
#define TI_CC_SACI_RXCTL_RXD_FULL    (1U << 0U)
#define TI_CC_SACI_RXCTL_CMD_ABORT   (1U << 1U)
#define TI_CC_SACI_RXCTL_CMD_WORKING (1U << 2U)
#define TI_CC_SACI_RXCTL_CMD_ERROR   (1U << 3U)

//*****************************************************************************
//Boot status definitions (available through PMCTL::BOOTSTA or CFGAP::DEVICESTATUS bits 15:8)
//*****************************************************************************
#define BOOTSTA_MODE_M    0xc0U
#define BOOTSTA_MODE_BOOT 0x00U
#define BOOTSTA_MODE_BLDR 0x80U
#define BOOTSTA_MODE_APP  0xc0U

//Boot state reset value
#define BOOTSTA_BOOT_RESET (BOOTSTA_MODE_BOOT | 0x00)
//Starting normal cold boot
#define BOOTSTA_BOOT_COLD_BOOT (BOOTSTA_MODE_BOOT | 0x01)
//SRAM repair sequence completed
#define BOOTSTA_BOOT_SRAM_REP_DONE (BOOTSTA_MODE_BOOT | 0x02)
//Boot code has started applying general trims
#define BOOTSTA_BOOT_GENERAL_TRIMS (BOOTSTA_MODE_BOOT | 0x03)
//Halt-in-boot into SACI indication
#define BOOTSTA_BOOT_ENTERED_SACI (BOOTSTA_MODE_BOOT | 0x20)
//Waiting for SWD disconnection before device reset
#define BOOTSTA_BOOT_WAIT_SWD_DISCONNECT (BOOTSTA_MODE_BOOT | 0x36)
//Never entered SACI, SACI timed out, or exit from SACI was requested
#define BOOTSTA_BOOT_EXITED_SACI (BOOTSTA_MODE_BOOT | 0x37)
//Waiting for debug-probe (flashless modes)
#define BOOTSTA_BOOT_WAITLOOP_DBGPROBE (BOOTSTA_MODE_BOOT | 0x38)
//SRAM repair failed
#define BOOTSTA_BOOT_FAIL_SRAM_REPAIR (BOOTSTA_MODE_BOOT | 0x3e)
//Fault handler called during boot (before serial bootloader entered)
#define BOOTSTA_BOOT_FAULT_HANDLER (BOOTSTA_MODE_BOOT | 0x3f)

//Boot sequence completed
#define BOOTSTA_BOOT_COMPLETE (BOOTSTA_MODE_BLDR | 0x00)
//Waiting for debug-probe to connect
#define BOOTSTA_BLDR_WAITLOOP_DBGPROBE (BOOTSTA_MODE_BLDR | 0x01U)
//Bootloader has started
#define BOOTSTA_BLDR_STARTED (BOOTSTA_MODE_BLDR | 0x3aU)
//Bootloader is idle, waiting for a CMD
#define BOOTSTA_BLDR_CMD_IDLE (BOOTSTA_MODE_BLDR | 0x3bU)
//Bootloader has begun processing a CMD
#define BOOTSTA_BLDR_CMD_PROCESSING (BOOTSTA_MODE_BLDR | 0x3cU)
//Bootloader was not started from device boot context
#define BOOTSTA_BLDR_FAIL_EXECUTION_CONTEXT (BOOTSTA_MODE_BLDR | 0x3dU)
//Boot ran past transferring control to application (should never happen)
#define BOOTSTA_BLDR_FAIL_APPTRANSFER (BOOTSTA_MODE_BLDR | 0x3eU)
//Fault handler called during serial bootloader execution
#define BOOTSTA_BLDR_FAULT_HANDLER (BOOTSTA_MODE_BLDR | 0x3fU)

//ROM serial bootloader complete
#define BOOTSTA_BLDR_COMPLETE (BOOTSTA_MODE_APP | 0x00U)
//Waiting for debug-probe to connect
#define BOOTSTA_APP_WAITLOOP_DBGPROBE (BOOTSTA_MODE_APP | 0x01U)
//No application entry-point defined in CCFG (should never happen)
#define BOOTSTA_APP_FAIL_NOAPP (BOOTSTA_MODE_APP | 0x3dU)
//Serial bootloader ran past transferring control to application (should never happen)
#define BOOTSTA_APP_FAIL_APPTRANSFER (BOOTSTA_MODE_APP | 0x3eU)
//Fault handler called after ROM serial bootloader completed
#define BOOTSTA_APP_FAULT_HANDLER (BOOTSTA_MODE_APP | 0x3fU)

typedef enum saci_cmd {
    /*                                           0x00 is reserved for future use or not disclosed */
    SACI_CMD_MISC_NO_OPERATION = 0x01,        /* No operation */
    SACI_CMD_GET_TEST_ID = 0x02,              /* Get test ID */
    SACI_CMD_GET_DIE_ID = 0x03,               /* Get die ID */
    SACI_CMD_GET_CCFG_USER_REC = 0x04,        /* Get non-read-protected CCFG user record */
    SACI_CMD_DEBUG_REQ_PWD_ID = 0x05,         /* Request password ID for debug auth */
    SACI_CMD_DEBUG_SUBMIT_AUTH = 0x06,        /* Submit debug authentication password */
    SACI_CMD_DEBUG_EXIT_SACI_HALT = 0x07,     /* Exit SACI, halt at bootloader/app entry */
    SACI_CMD_DEBUG_EXIT_SACI_SHUTDOWN = 0x08, /* Exit SACI, enter shutdown mode */
    SACI_CMD_FLASH_ERASE_CHIP = 0x09,         /* Erase CCFG and all MAIN sectors (requires key) */
    /*                                            0x0a is RFU or not disclosed */
    /*                                            0x0b is RFU or not disclosed */
    SACI_CMD_FLASH_PROG_CCFG_SECTOR = 0x0c,    /* Program CCFG sector (requires key) */
    SACI_CMD_FLASH_PROG_CCFG_USER_REC = 0x0d,  /* Program user record in CCFG (requires key) */
    SACI_CMD_FLASH_PROG_MAIN_SECTOR = 0x0e,    /* Program part of one MAIN sector (requires key) */
    SACI_CMD_FLASH_PROG_MAIN_PIPELINED = 0x0f, /* Program one or more whole MAIN sectors (requires key) */
    SACI_CMD_FLASH_VERIFY_MAIN_SECTORS = 0x10, /* Verify range of MAIN sectors */
    SACI_CMD_FLASH_VERIFY_CCFG_SECTOR = 0x11,  /* Verify CCFG sector */
    SACI_CMD_LIFECYCLE_INCR_STATE = 0x12,      /* Increment device lifecycle state */
    SACI_CMD_LIFECYCLE_REQ_FIRST_BDAY = 0x13,  /* Request first birthday lifecycle */
    SACI_CMD_BLDR_APP_RESET_DEVICE = 0x14,     /* Reset the device */
    SACI_CMD_BLDR_APP_EXIT_SACI_RUN = 0x15,    /* Exit SACI and run bootloader/application */
    SACI_CMD_MODE_REQ_FLASHLESS_TEST = 0x16,   /* Request flashless test mode */
    SACI_CMD_MODE_REQ_TOOLS_CLIENT = 0x17,     /* Request flashless tools client mode */
    SACI_CMD_FLASH_VERIFY_FCFG_SECTOR = 0x18,  /* Verify FCFG sector */
    /*                                            0x19 is reserved for future use or not disclosed */
    SACI_CMD_FLASH_PROG_SCFG_SECTOR = 0x1a,   /* Program SCFG sector */
    SACI_CMD_FLASH_VERIFY_SCFG_SECTOR = 0x1b, /* Verify SCFG sector */
    SACI_CMD_MAX = 0x1c,                      /* Max command ID */
} saci_cmd_e;

//SACI command result
typedef enum saci_cmd_result {
    SCR_SUCCESS = 0x00,                    //Command executed successfully
    SCR_INVALID_CMD_ID = 0x80,             //Invalid command ID
    SCR_INVALID_ADDRESS_PARAM = 0x81,      //Invalid address parameter
    SCR_INVALID_SIZE_PARAM = 0x82,         //Invalid size parameter
    SCR_INVALID_KEY_PARAM = 0x83,          //Invalid key parameter
    SCR_FLASH_FSM_ERROR = 0x84,            //Flash hardware FSM error
    SCR_PARAM_BUFFER_OVERFLOW = 0x85,      //Parameter data buffer overflow (host must slow down)
    SCR_NOT_ALLOWED = 0x86,                //Command is not allowed due to restrictions
    SCR_CRC32_MISMATCH = 0x87,             //Calculated CRC32 does not match expected CRC32
    SCR_INVALID_PWD_PARAM = 0x88,          //Invalid password parameter
    SCR_BLANK_CHECK_FAILED = 0x89,         //Blank check detected one or more flash bits that were zero
    SCR_INVALID_DBG_AUTH_LVL_PARAM = 0x8a, //Invalid auth level parameter
    SCR_INVALID_DBG_AUTH_CONFIG = 0x8b,    //Invalid auth configuration
    SCR_CHALLENGE_RSP_VERIFY_FAIL = 0x8c,  //Challenge response verification failed
    SCR_KEY_HASH_MISMATCH = 0x8d,          //Calculated key hash does not match provided the expected key hash
    SCR_HSM_BOOT_FAILED = 0x8e,            //HSM failed to boot
    SCR_HSM_FW_HDR_INVALID = 0x8f,         //HSM FW update failed due to invalid HDR contents
    SCR_HSM_FW_VER_INVALID = 0x90,         //HSM FW update failed due to invalid version number (anti-rollback)
    SCR_HSM_FW_CRYPTO_FAIL = 0x91,         //HSM FW update failed during either signature verification or decryption
    SCR_CMD_FAILED = 0xff,                 //Unspecified command failure
} saci_cmd_result_e;

typedef enum cmd_sw_extended_return {
    /* 0x00 - success,
	 * 0x80-0x91 - reserved for saci_cmd_result_e
	 * 0xff - reserved for saci_cmd_result_e
	 * available return codes are 0x01-0x7f, 0x92-0xfe
	 */
    EXTN_MAIN_PROG_FAIL = 0x01U,
    EXTN_UNALIGNED_SIZE = 0x02U,
    EXTN_BASE_OVER_LIMIT = 0x03U,
    EXTN_CCFG_OVER_LIMIT = 0x04U,
    EXTN_NULL_PARAMETER = 0x05U,
    EXTN_RESP_OVERFLOW = 0x06U,
    EXTN_RXDATA_TIMEOUT = 0x07U,
} cmd_extn_return_e;

typedef union ti_cc_common_err {
    saci_cmd_result_e hw_saci_err; //SACI HW command return code
    cmd_extn_return_e sw_err;      //Software driver extended return code
} ti_cc_common_err_e;

/* ─── SACI packed command parameter structures ────────────────────────────── */
typedef union saci_param_common {
    struct cmd {
        uint8_t cmd_id;
        uint8_t resp_seq_num;
        uint16_t cmd_specific;
    } cmd;

    uint32_t val;
} saci_param_common_t;

static_assert(sizeof(saci_param_common_t) == 4U, "saci struct size unexpected");

typedef struct saci_param_bldr_app_reset_device {
    uint8_t cmd_id;
    uint8_t resp_seq_num;
    uint16_t wait_swd_disconnect;
} saci_param_bldr_app_reset_device_t;

#define SACI_BLDR_APP_RESET_DEVICE_CMD_LEN_WORDS 1U
static_assert(sizeof(saci_param_bldr_app_reset_device_t) == (SACI_BLDR_APP_RESET_DEVICE_CMD_LEN_WORDS * 4U),
    "saci struct size unexpected");

typedef struct saci_param_flash_erase_chip {
    uint8_t cmd_id;
    uint8_t resp_seq_num;
    uint16_t retain_main_sectors;
    uint32_t key;
} saci_param_flash_erase_chip_t;

#define SACI_FLASH_ERASE_CHIP_CMD_LEN_WORDS 2U
static_assert(sizeof(saci_param_flash_erase_chip_t) == (SACI_FLASH_ERASE_CHIP_CMD_LEN_WORDS * 4U), //
    "saci struct size unexpected");

typedef struct saci_param_flash_prog_ccfg_sector {
    uint8_t cmd_id;
    uint8_t resp_seq_num;
    uint16_t skip_user_rec;
    uint32_t key;
} saci_param_flash_prog_ccfg_sector_t;

#define SACI_FLASH_PROG_CCFG_SECTOR_CMD_LEN_WORDS 2U
static_assert(sizeof(saci_param_flash_prog_ccfg_sector_t) == (SACI_FLASH_PROG_CCFG_SECTOR_CMD_LEN_WORDS * 4U),
    "saci struct size unexpected");

typedef struct saci_param_flash_prog_scfg_sector {
    uint8_t cmd_id;
    uint8_t resp_seq_num;
    uint16_t byte_count;
    uint32_t key;
} saci_param_flash_prog_scfg_sector_t;

#define SACI_FLASH_PROG_SCFG_SECTOR_CMD_LEN_WORDS 2U
static_assert(sizeof(saci_param_flash_prog_scfg_sector_t) == (SACI_FLASH_PROG_SCFG_SECTOR_CMD_LEN_WORDS * 4U),
    "saci struct size unexpected");

typedef struct saci_param_flash_verify_scfg_sector {
    uint8_t cmd_id;
    uint8_t resp_seq_num;
    uint16_t check_exp_crc;
    uint32_t expected_crc32;
} saci_param_flash_verify_scfg_sector_t;

#define SACI_FLASH_VERIFY_SCFG_SECTOR_CMD_LEN_WORDS 2U
static_assert(sizeof(saci_param_flash_verify_scfg_sector_t) == (SACI_FLASH_VERIFY_SCFG_SECTOR_CMD_LEN_WORDS * 4U),
    "saci struct size unexpected");

typedef struct saci_param_flash_prog_main_sector {
    uint8_t cmd_id;
    uint8_t resp_seq_num;
    uint16_t byte_count;
    uint32_t key;
    uint32_t first_byte_addr;
} saci_param_flash_prog_main_sector_t;

#define SACI_FLASH_PROG_MAIN_SECTOR_CMD_LEN_WORDS 3U
static_assert(sizeof(saci_param_flash_prog_main_sector_t) == (SACI_FLASH_PROG_MAIN_SECTOR_CMD_LEN_WORDS * 4U),
    "saci struct size unexpected");

typedef struct saci_param_flash_prog_main_pipelined {
    uint8_t cmd_id;
    uint8_t resp_seq_num;
    uint16_t reserved0;
    uint32_t key;
    uint32_t first_sector_addr;
} saci_param_flash_prog_main_pipelined_t;

#define SACI_FLASH_PROG_MAIN_PIPELINED_CMD_LEN_WORDS 3U
static_assert(sizeof(saci_param_flash_prog_main_pipelined_t) == (SACI_FLASH_PROG_MAIN_PIPELINED_CMD_LEN_WORDS * 4U),
    "saci struct size unexpected");

#define FLASH_VERIFY_BLANK_CHECK (1U << 15U)
#define FLASH_VERIFY_CRC32       (0U)

typedef struct saci_param_flash_verify_main_sectors {
    uint8_t cmd_id;
    uint8_t resp_seq_num;
    uint16_t blank_check; //please set either to 0 or FLASH_VERIFY_BLANK_CHECK
    uint32_t first_sector_addr;
    uint32_t byte_count;
    uint32_t expected_crc32;
} saci_param_flash_verify_main_sectors_t;

#define SACI_FLASH_VERIFY_MAIN_SECTORS_CMD_LEN_WORDS 4U
static_assert(sizeof(saci_param_flash_verify_main_sectors_t) == (SACI_FLASH_VERIFY_MAIN_SECTORS_CMD_LEN_WORDS * 4U),
    "saci struct size unexpected");

#define CCFG_VERIFY_OPTION_BLANK_CHECK   (1U << 15U)
#define CCFG_VERIFY_OPTION_CRC_CHECK     (1U << 0U)
#define CCFG_VERIFY_OPTION_SKIP_USER_REC (1U << 1U)

typedef struct saci_param_flash_verify_ccfg_sector {
    uint8_t cmd_id;
    uint8_t resp_seq_num;
    uint16_t ccfg_verify_options; //please use CCFG_VERIFY_OPTION_*
    uint32_t exp_boot_config_crc32;
    uint32_t exp_central_crc32;
    uint32_t exp_userrec_crc32;
    uint32_t exp_debug_cfg_crc32;
} saci_param_flash_verify_ccfg_sector_t;

#define SACI_FLASH_VERIFY_CCFG_SECTOR_CMD_LEN_WORDS 5U
static_assert(sizeof(saci_param_flash_verify_ccfg_sector_t) == (SACI_FLASH_VERIFY_CCFG_SECTOR_CMD_LEN_WORDS * 4U),
    "saci struct size unexpected");

typedef struct saci_param_lifecycle_incr_state {
    uint8_t cmd_id;
    uint8_t resp_seq_num;
    uint16_t new_state;
    uint32_t pwd[4];
} saci_param_lifecycle_incr_state_t;

#define SACI_LIFECYCLE_INCR_STATE_CMD_LEN_WORDS 5U
static_assert(sizeof(saci_param_lifecycle_incr_state_t) == (SACI_LIFECYCLE_INCR_STATE_CMD_LEN_WORDS * 4U),
    "saci struct size unexpected");

typedef struct saci_param_lifecycle_req_first_bday {
    uint8_t cmd_id;
    uint8_t resp_seq_num;
    uint16_t reserved0;
    uint32_t first_bday_pwd[8];
} saci_param_lifecycle_req_first_bday_t;

#define SACI_LIFECYCLE_REQ_FIRST_BDAY_CMD_LEN_WORDS 9U
static_assert(sizeof(saci_param_lifecycle_req_first_bday_t) == (SACI_LIFECYCLE_REQ_FIRST_BDAY_CMD_LEN_WORDS * 4U),
    "saci struct size unexpected");

typedef struct saci_param_debug_submit_auth {
    uint8_t cmd_id;
    uint8_t resp_seq_num;
    uint16_t word_count;
    uint32_t pwd[CC_DEBUG_PASSWORD_WORDS];
} saci_param_debug_submit_auth_t;

#define SACI_DEBUG_SUBMIT_AUTH_CMD_LEN_WORDS (1U + CC_DEBUG_PASSWORD_WORDS)
static_assert(sizeof(saci_param_debug_submit_auth_t) == (SACI_DEBUG_SUBMIT_AUTH_CMD_LEN_WORDS * 4U),
    "saci struct size unexpected");

typedef struct saci_param_flash_prog_user_rec {
    uint8_t cmd_id;
    uint8_t resp_seq_num;
    uint16_t reserved0;
    uint32_t key;
    uint8_t data[SACI_CCFG_USER_REC_SIZE]; /* max CCFG user record size */
} saci_param_flash_prog_user_rec_t;

#define SACI_FLASH_PROG_USER_REC_CMD_LEN_WORDS (2U + (SACI_CCFG_USER_REC_WORDS))
static_assert(sizeof(saci_param_flash_prog_user_rec_t) == (SACI_FLASH_PROG_USER_REC_CMD_LEN_WORDS * 4U),
    "saci struct size unexpected");

/* Union of all SACI command parameter variants */
typedef union saci_param {
    //slightly larger than the rest of the params, so we will not include it in the union
    //saci_param_lifecycle_req_first_bday_t life_cycle_first_bday;
    //do not include this param as it uses drastically more memory than the rest
    //saci_param_flash_prog_user_rec_t flash_prog_ccfg_user_rec;
    //do not include this param as it uses drastically more memory than the rest
    //saci_param_debug_submit_auth_t debug_submit_auth;
    saci_param_flash_prog_main_pipelined_t flash_prog_main_pipelined;
    saci_param_flash_verify_main_sectors_t flash_verify_main_sectors;
    saci_param_flash_verify_ccfg_sector_t flash_verify_ccfg_sector;
    saci_param_flash_verify_scfg_sector_t flash_verify_scfg_sector;
    saci_param_flash_prog_ccfg_sector_t flash_prog_ccfg_sector;
    saci_param_flash_prog_scfg_sector_t flash_prog_scfg_sector;
    saci_param_flash_prog_main_sector_t flash_prog_main_sector;
    saci_param_bldr_app_reset_device_t bldr_app_reset_device;
    saci_param_lifecycle_incr_state_t life_cycle_incr_state;
    saci_param_flash_erase_chip_t flash_erase_chip;
    saci_param_common_t common;
} saci_param_t;

static_assert(sizeof(saci_param_t) == 20U, "saci struct size unexpected");

/* SACI command response header */
typedef struct saci_simple_resp {
    uint8_t s_cmd_id; // Command ID
    /*
	 * Optional sequence number, copied from the first command parameter word,
	 * incr. by 1 per sector for SC_FLASH_PROG_MAIN_PIPELINED
	 */
    uint8_t s_resp_seq_num;
    uint8_t s_result;          //Command result
    uint8_t s_data_word_count; //Size of additional response data, in number of 32-bit words
} saci_simple_resp_t;

static_assert(sizeof(saci_simple_resp_t) == 4U, "saci struct size unexpected");

#define SACI_ERASE_CHIP_RETAIN_WORD_CNT 3U
#define SACI_DEBUG_REQ_PWDID_WORD_CNT   2U
#define SACI_GET_TEST_ID_WORD_CNT       4U
#define DEBUG_REQ_KEY_ID_WORD_CNT       2U
#define MISC_GET_DIE_ID_WORD_CNT        4U

/* SACI command response header */
typedef struct saci_resp {
    uint8_t cmd_id;          //Command ID
    uint8_t resp_seq_num;    // Optional
    uint8_t result;          //Command result
    uint8_t data_word_count; //Size of additional response data, in number of 32-bit words

    union {
        uint32_t status_flag; //SC_GET_SECBOOT_HSMFWUPDATE_STATUS - 32-bit status flag
        uint32_t debug_request_key_id[DEBUG_REQ_KEY_ID_WORD_CNT]; //SC_DEBUG_REQ_KEY_ID - 64-bit debug request key ID
        uint32_t debug_req_pwdid[SACI_DEBUG_REQ_PWDID_WORD_CNT];  //SC_DEBUG_REQ_PWD_ID - 64-bit debug password ID
        uint32_t misc_get_test_id[SACI_GET_TEST_ID_WORD_CNT];     //SC_MISC_GET_TEST_ID - Up to 128-bit die ID
        uint32_t misc_get_die_id[MISC_GET_DIE_ID_WORD_CNT];       //SC_MISC_GET_DIE_ID  - 128-bit die ID
        /* SC_FLASH_ERASE_CHIP - When retaining MAIN sectors, bit-vectors indicating retained sectors */
        uint32_t flash_erase_chip_retain[SACI_ERASE_CHIP_RETAIN_WORD_CNT];
    };
} saci_resp_t;

static_assert(sizeof(saci_resp_t) == 20U, "saci struct size unexpected");

typedef struct saci_get_user_rec_resp {
    uint8_t cmd_id;          //Command ID
    uint8_t resp_seq_num;    // Optional
    uint8_t result;          //Command result
    uint8_t data_word_count; //Size of additional response data, in number of 32-bit words
    /* SC_MISC_GET_CCFG_USER_REC - Up to 128 bytes of non-read protected CCFG user record (whole number of 16 bytes) */
    uint8_t misc_get_ccfg_userrec[SACI_CCFG_USER_REC_SIZE];
} saci_get_user_rec_resp_t;

static_assert(sizeof(saci_get_user_rec_resp_t) == 132U, "saci struct size unexpected");

/*
 * CCFG sector data structure definition can be found here -
 * https://github.com/TexasInstruments/simplelink-lowpower-f3-sdk/blob/68ca0215/source/ti/devices/cc23x0r5/inc/hw_ccfg.h#L43
 * This structure defines the CCFG section.
 */

/* CCFG CRC Fields */
#define BOOT_CCFG_START_IDX     (0x0U)
#define CENTRAL_CCFG_START_IDX  (0x10U)
#define USERDATA_CCFG_START_IDX (0x750U)
#define DEBUG_CCFG_START_IDX    (0x7d0U)

/* CCFG CRC Fields length */
#define BOOT_CCFG_CRC_LEN     (0x0cU)
#define CENTRAL_CCFG_CRC_LEN  (0x73cU)
#define USERDATA_CCFG_CRC_LEN (31U * 4U)
#define DEBUG_CCFG_CRC_LEN    (0x2cU)

#define SCFG_BYTE_COUNT (0xe4U)
#define SCFG_DATA_WORDS (SCFG_BYTE_COUNT / 4U)

/* start + middle + end = 2048 bytes */
#define CCFG_SECTOR_START_BYTES         (64U)
#define CCFG_HWINITCPYLIST_MIDDLE_BYTES (1804U)
#define CCFG_SECTOR_END_BYTES           (180U)

#define BOOT_CRC_VALID_FLAG     (0x1U << 0U)
#define CENTRAL_CRC_VALID_FLAG  (0x1U << 1U)
#define DEBUG_CRC_VALID_FLAG    (0x1U << 2U)
#define USERDATA_CRC_VALID_FLAG (0x1U << 3U)
#define USERDATA_EMPTY_FLAG     (0x1U << 4U)

/*
 * Part table - (device_id & 0x0fffffff), part_id, flash KB, RAM KB, name
 */
typedef struct cc2xxx_part {
    const uint32_t device_id; /* masked - & 0x0fffffff */
    const uint32_t part_id;
    const char *name;
    const uint16_t flash_kb;
    const uint16_t ram_kb;
} cc2xxx_part_s;

/*
 * Per-target private data stored in target->target_storage
 */
typedef struct ti_cc_priv {
    uint64_t uuid; /* 64-bit unique identifier */
    char *const cc_password;
    adiv5_debug_port_s *const dp;
    const cc2xxx_part_s *const part;
    target_s *const target; /* Pointer to target structure */
    uint32_t ccfg_boot_crc32;
    uint32_t ccfg_central_crc32;
    uint32_t ccfg_userdata_crc32;
    uint32_t ccfg_debug_crc32;
    uint16_t last_response_code;
    uint8_t ccfg_flash_flags;
    uint8_t saci_resp_seq_num;
    bool ccfg_empty;  /* CCFG page is empty */
    bool main_empty;  /* Main bank is empty */
    bool chip_erased; /* even though, the main flash may be empty, we have to always erase. */
    bool stay_in_saci_after_reset;
    bool programming_verify_main;
    char driver_name[CC_DRIVER_NAME_LEN];
    uint8_t ccfg_sector[];
} ti_cc_priv_s;

uint32_t ti_cc_write_flash_page(ti_cc_priv_s *priv, const void *buffer, uint32_t base, uint16_t byte_count);
uint32_t ti_cc_verify_main(ti_cc_priv_s *priv, const void *buffer, uint32_t base, uint16_t byte_count);
uint32_t ti_cc_verify_ccfg(ti_cc_priv_s *priv, const void *buffer, bool quick_check);
bool ti_cc_cmd_pass(target_s *target, int argc, const char **argv);
uint32_t ti_cc_submit_auth(ti_cc_priv_s *priv, const char *password);
uint32_t ti_cc_reset(ti_cc_priv_s *priv, bool wait_swd_disconnect);
bool ti_cc_exit_saci_halt(ti_cc_priv_s *priv, uint32_t timeout_ms);
bool ti_cc_exit_saci_run(ti_cc_priv_s *priv, uint32_t timeout_ms);
void cc2xxx_extended_reset_primitive(ti_cc_priv_s *priv);
uint64_t cc2xxx_get_dev_part_id(adiv5_debug_port_s *dp);
uint8_t ti_cc_check_boot_status(ti_cc_priv_s *priv);
uint32_t ti_cc_saci_erase(ti_cc_priv_s *priv);
uint64_t ti_cc_req_pwd_id(ti_cc_priv_s *priv);
void cc2xxx_handle_ccfg(ti_cc_priv_s *priv);
uint32_t ti_cc_noop(ti_cc_priv_s *priv);

extern char ti_cc_password[];

#endif /* TI_CC_COMMON_H */
