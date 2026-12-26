//! USB 2.1 High-Speed composite, BOS, and Microsoft OS 2.0 WinUSB descriptors.
//!
//! Exposes VID:PID `0x0451:0xBEF3` with the XDS110 7-interface layout plus
//! CMSIS-DAP v2 (WinUSB Bulk) on Interface 5:
//!   - Interface 0/1: CDC0 Application UART (`INT 0x81`, `OUT 0x01`, `IN 0x82`)
//!   - Interface 2:   Vendor Bulk Debug/CMD (`OUT 0x02`, `IN 0x83`)
//!   - Interface 3/4: CDC1 Aux/SWO UART (`INT 0x84`, `OUT 0x04`, `IN 0x85`)
//!   - Interface 5:   Vendor Bulk CMSIS-DAP v2 WinUSB (`OUT 0x05`, `IN 0x86`)
//!   - Interface 6:   Vendor Bulk EnergyTrace Data (`OUT 0x06`, `IN 0x87`)

use core::cell::UnsafeCell;

pub const USB_VID_TI: u16 = 0x0451;
pub const USB_PID_XDS110: u16 = 0xBEF3;
pub const USB_BCD_VERSION_2_1: u16 = 0x0210;

// Standard USB descriptor types
pub const DESC_TYPE_DEVICE: u8 = 0x01;
pub const DESC_TYPE_CONFIGURATION: u8 = 0x02;
pub const DESC_TYPE_STRING: u8 = 0x03;
pub const DESC_TYPE_INTERFACE: u8 = 0x04;
pub const DESC_TYPE_ENDPOINT: u8 = 0x05;
pub const DESC_TYPE_DEV_QUALIFIER: u8 = 0x06;
pub const DESC_TYPE_OTHER_SPEED_CFG: u8 = 0x07;
pub const DESC_TYPE_IAD: u8 = 0x0B;
pub const DESC_TYPE_BOS: u8 = 0x0F;
pub const DESC_TYPE_DEV_CAPABILITY: u8 = 0x10;
pub const DESC_TYPE_CS_INTERFACE: u8 = 0x24;

// Microsoft OS 2.0 vendor request constants
pub const MS_OS_20_VENDOR_CODE: u8 = 0x20;
pub const MS_OS_20_DESC_INDEX: u16 = 0x0007;

// Interface indices
pub const IF_CDC0_CTRL: u8 = 0;
pub const IF_CDC0_DATA: u8 = 1;
pub const IF_XDS_CMD: u8 = 2;
pub const IF_CDC1_CTRL: u8 = 3;
pub const IF_CDC1_DATA: u8 = 4;
pub const IF_CMSIS_DAP: u8 = 5;
pub const IF_ET_DATA: u8 = 6;
pub const NUM_IFACES: u8 = 7;

// Endpoint addresses
pub const EP_ADDR_CDC0_INT: u8 = 0x81;
pub const EP_ADDR_CDC0_OUT: u8 = 0x01;
pub const EP_ADDR_CDC0_IN: u8 = 0x82;
pub const EP_ADDR_CMD_OUT: u8 = 0x02;
pub const EP_ADDR_CMD_IN: u8 = 0x83;
pub const EP_ADDR_CDC1_INT: u8 = 0x84;
pub const EP_ADDR_CDC1_OUT: u8 = 0x04;
pub const EP_ADDR_CDC1_IN: u8 = 0x85;
pub const EP_ADDR_DAP_OUT: u8 = 0x05;
pub const EP_ADDR_DAP_IN: u8 = 0x86;
pub const EP_ADDR_DATA_OUT: u8 = 0x06;
pub const EP_ADDR_DATA_IN: u8 = 0x87;

// Endpoint max packet sizes
pub const EP0_MPS: u16 = 64;
pub const BULK_MPS_HS: u16 = 512;
pub const BULK_MPS_FS: u16 = 64;
pub const CDC_INT_MPS: u16 = 16;
pub const CONFIG_VALUE: u8 = 1;

const CONFIG_DESC_TOTAL_LEN: usize = 210;
const BOS_DESC_TOTAL_LEN: usize = 40;
const MS_OS_20_DESC_LEN: usize = 178;
const MS_OS_20_CFG_SUB_LEN: usize = 168;
const MS_OS_20_FUNC_SUB_LEN: usize = 160;

#[inline(always)]
const fn lo(x: u16) -> u8 {
    (x & 0xFF) as u8
}

#[inline(always)]
const fn hi(x: u16) -> u8 {
    (x >> 8) as u8
}

static DEVICE_DESC: [u8; 18] = [
    18,
    DESC_TYPE_DEVICE,
    lo(USB_BCD_VERSION_2_1),
    hi(USB_BCD_VERSION_2_1),
    0xEF, // Misc / IAD Composite
    0x02, // Common Class
    0x01, // IAD
    EP0_MPS as u8,
    lo(USB_VID_TI),
    hi(USB_VID_TI),
    lo(USB_PID_XDS110),
    hi(USB_PID_XDS110),
    0x00,
    0x01, // bcdDevice 1.00
    1,    // iManufacturer
    2,    // iProduct
    3,    // iSerialNumber
    1,    // bNumConfigurations
];

static DEVICE_QUALIFIER_DESC: [u8; 10] = [
    10,
    DESC_TYPE_DEV_QUALIFIER,
    lo(USB_BCD_VERSION_2_1),
    hi(USB_BCD_VERSION_2_1),
    0xEF,
    0x02,
    0x01,
    EP0_MPS as u8,
    1,
    0,
];

static BOS_DESC: [u8; BOS_DESC_TOTAL_LEN] = [
    // BOS Descriptor Header (5 B)
    5,
    DESC_TYPE_BOS,
    lo(BOS_DESC_TOTAL_LEN as u16),
    hi(BOS_DESC_TOTAL_LEN as u16),
    2,
    // Device Capability 1: USB 2.0 Extension (7 B)
    7,
    DESC_TYPE_DEV_CAPABILITY,
    0x02,
    0x00,
    0x00,
    0x00,
    0x00,
    // Device Capability 2: Microsoft OS 2.0 Platform Capability (28 B)
    28,
    DESC_TYPE_DEV_CAPABILITY,
    0x05,
    0x00,
    // PlatformCapabilityUUID: {D8DD60DF-4589-4CC7-9CD2-659D9E648A9F}
    0xDF,
    0x60,
    0xDD,
    0xD8,
    0x89,
    0x45,
    0xC7,
    0x4C,
    0x9C,
    0xD2,
    0x65,
    0x9D,
    0x9E,
    0x64,
    0x8A,
    0x9F,
    // dwWindowsVersion: 0x06030000 (Windows 8.1+)
    0x00,
    0x00,
    0x03,
    0x06,
    lo(MS_OS_20_DESC_LEN as u16),
    hi(MS_OS_20_DESC_LEN as u16),
    MS_OS_20_VENDOR_CODE,
    0x00,
];

static MS_OS_20_DESC_SET: [u8; MS_OS_20_DESC_LEN] = [
    // Descriptor Set Header (10 B)
    0x0A,
    0x00,
    0x00,
    0x00,
    0x00,
    0x00,
    0x03,
    0x06,
    lo(MS_OS_20_DESC_LEN as u16),
    hi(MS_OS_20_DESC_LEN as u16),
    // Configuration Subset Header (8 B)
    0x08,
    0x00,
    0x01,
    0x00,
    0x00,
    0x00,
    lo(MS_OS_20_CFG_SUB_LEN as u16),
    hi(MS_OS_20_CFG_SUB_LEN as u16),
    // Function Subset Header for Interface 5: CMSIS-DAP v2 (8 B)
    0x08,
    0x00,
    0x02,
    0x00,
    IF_CMSIS_DAP,
    0x00,
    lo(MS_OS_20_FUNC_SUB_LEN as u16),
    hi(MS_OS_20_FUNC_SUB_LEN as u16),
    // Feature Descriptor: Compatible ID = "WINUSB" (20 B)
    0x14,
    0x00,
    0x03,
    0x00,
    b'W',
    b'I',
    b'N',
    b'U',
    b'S',
    b'B',
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    // Feature Descriptor: Registry Property DeviceInterfaceGUIDs (132 B)
    0x84,
    0x00,
    0x04,
    0x00,
    0x07,
    0x00, // REG_MULTI_SZ
    0x2A,
    0x00, // 42 B ("DeviceInterfaceGUIDs\0" UTF-16LE)
    b'D',
    0,
    b'e',
    0,
    b'v',
    0,
    b'i',
    0,
    b'c',
    0,
    b'e',
    0,
    b'I',
    0,
    b'n',
    0,
    b't',
    0,
    b'e',
    0,
    b'r',
    0,
    b'f',
    0,
    b'a',
    0,
    b'c',
    0,
    b'e',
    0,
    b'G',
    0,
    b'U',
    0,
    b'I',
    0,
    b'D',
    0,
    b's',
    0,
    0,
    0,
    0x50,
    0x00, // 80 B ("{CDB3B5AD-293B-4663-AA36-1AAE46463776}\0\0" UTF-16LE)
    b'{',
    0,
    b'C',
    0,
    b'D',
    0,
    b'B',
    0,
    b'3',
    0,
    b'B',
    0,
    b'5',
    0,
    b'A',
    0,
    b'D',
    0,
    b'-',
    0,
    b'2',
    0,
    b'9',
    0,
    b'3',
    0,
    b'B',
    0,
    b'-',
    0,
    b'4',
    0,
    b'6',
    0,
    b'6',
    0,
    b'3',
    0,
    b'-',
    0,
    b'A',
    0,
    b'A',
    0,
    b'3',
    0,
    b'6',
    0,
    b'-',
    0,
    b'1',
    0,
    b'A',
    0,
    b'A',
    0,
    b'E',
    0,
    b'4',
    0,
    b'6',
    0,
    b'4',
    0,
    b'6',
    0,
    b'3',
    0,
    b'7',
    0,
    b'7',
    0,
    b'6',
    0,
    b'}',
    0,
    0,
    0,
    0,
    0,
];

static CONFIG_DESC_TEMPLATE: [u8; CONFIG_DESC_TOTAL_LEN] = [
    // Configuration Descriptor (9 B)
    9,
    DESC_TYPE_CONFIGURATION,
    lo(CONFIG_DESC_TOTAL_LEN as u16),
    hi(CONFIG_DESC_TOTAL_LEN as u16),
    NUM_IFACES,
    CONFIG_VALUE,
    5,    // iConfiguration
    0x80, // bus-powered
    250,  // 500 mA
    // ---- CDC0: Application UART (Interfaces 0 & 1) ----
    8,
    DESC_TYPE_IAD,
    IF_CDC0_CTRL,
    2,
    0x02,
    0x02,
    0x01,
    0,
    9,
    DESC_TYPE_INTERFACE,
    IF_CDC0_CTRL,
    0,
    1,
    0x02,
    0x02,
    0x01,
    0,
    5,
    DESC_TYPE_CS_INTERFACE,
    0x00,
    0x10,
    0x01,
    5,
    DESC_TYPE_CS_INTERFACE,
    0x01,
    0x00,
    IF_CDC0_DATA,
    4,
    DESC_TYPE_CS_INTERFACE,
    0x02,
    0x02,
    5,
    DESC_TYPE_CS_INTERFACE,
    0x06,
    IF_CDC0_CTRL,
    IF_CDC0_DATA,
    7,
    DESC_TYPE_ENDPOINT,
    EP_ADDR_CDC0_INT,
    0x03,
    lo(CDC_INT_MPS),
    hi(CDC_INT_MPS),
    16,
    9,
    DESC_TYPE_INTERFACE,
    IF_CDC0_DATA,
    0,
    2,
    0x0A,
    0x00,
    0x00,
    0,
    7,
    DESC_TYPE_ENDPOINT,
    EP_ADDR_CDC0_OUT,
    0x02,
    lo(BULK_MPS_HS),
    hi(BULK_MPS_HS),
    0,
    7,
    DESC_TYPE_ENDPOINT,
    EP_ADDR_CDC0_IN,
    0x02,
    lo(BULK_MPS_HS),
    hi(BULK_MPS_HS),
    0,
    // ---- Interface 2: XDS110 Debug / Command Bulk Port ----
    9,
    DESC_TYPE_INTERFACE,
    IF_XDS_CMD,
    0,
    2,
    0xFF,
    0x00,
    0x00,
    4,
    7,
    DESC_TYPE_ENDPOINT,
    EP_ADDR_CMD_OUT,
    0x02,
    lo(BULK_MPS_HS),
    hi(BULK_MPS_HS),
    0,
    7,
    DESC_TYPE_ENDPOINT,
    EP_ADDR_CMD_IN,
    0x02,
    lo(BULK_MPS_HS),
    hi(BULK_MPS_HS),
    0,
    // ---- CDC1: Auxiliary / SWO UART / BMP GDB (Interfaces 3 & 4) ----
    8,
    DESC_TYPE_IAD,
    IF_CDC1_CTRL,
    2,
    0x02,
    0x02,
    0x01,
    0,
    9,
    DESC_TYPE_INTERFACE,
    IF_CDC1_CTRL,
    0,
    1,
    0x02,
    0x02,
    0x01,
    0,
    5,
    DESC_TYPE_CS_INTERFACE,
    0x00,
    0x10,
    0x01,
    5,
    DESC_TYPE_CS_INTERFACE,
    0x01,
    0x00,
    IF_CDC1_DATA,
    4,
    DESC_TYPE_CS_INTERFACE,
    0x02,
    0x02,
    5,
    DESC_TYPE_CS_INTERFACE,
    0x06,
    IF_CDC1_CTRL,
    IF_CDC1_DATA,
    7,
    DESC_TYPE_ENDPOINT,
    EP_ADDR_CDC1_INT,
    0x03,
    lo(CDC_INT_MPS),
    hi(CDC_INT_MPS),
    16,
    9,
    DESC_TYPE_INTERFACE,
    IF_CDC1_DATA,
    0,
    2,
    0x0A,
    0x00,
    0x00,
    0,
    7,
    DESC_TYPE_ENDPOINT,
    EP_ADDR_CDC1_OUT,
    0x02,
    lo(BULK_MPS_HS),
    hi(BULK_MPS_HS),
    0,
    7,
    DESC_TYPE_ENDPOINT,
    EP_ADDR_CDC1_IN,
    0x02,
    lo(BULK_MPS_HS),
    hi(BULK_MPS_HS),
    0,
    // ---- Interface 5: CMSIS-DAP v2 WinUSB Bulk ----
    9,
    DESC_TYPE_INTERFACE,
    IF_CMSIS_DAP,
    0,
    2,
    0xFF,
    0x00,
    0x00,
    6, // iInterface: "XDS110 CMSIS-DAP v2"
    7,
    DESC_TYPE_ENDPOINT,
    EP_ADDR_DAP_OUT,
    0x02,
    lo(BULK_MPS_HS),
    hi(BULK_MPS_HS),
    0,
    7,
    DESC_TYPE_ENDPOINT,
    EP_ADDR_DAP_IN,
    0x02,
    lo(BULK_MPS_HS),
    hi(BULK_MPS_HS),
    0,
    // ---- Interface 6: XDS110 EnergyTrace Data Bulk Port ----
    9,
    DESC_TYPE_INTERFACE,
    IF_ET_DATA,
    0,
    2,
    0xFF,
    0x00,
    0x00,
    0,
    7,
    DESC_TYPE_ENDPOINT,
    EP_ADDR_DATA_OUT,
    0x02,
    lo(BULK_MPS_HS),
    hi(BULK_MPS_HS),
    0,
    7,
    DESC_TYPE_ENDPOINT,
    EP_ADDR_DATA_IN,
    0x02,
    lo(BULK_MPS_HS),
    hi(BULK_MPS_HS),
    0,
];

static STR_LANGID: [u8; 4] = [4, DESC_TYPE_STRING, 0x09, 0x04];

struct RuntimeDescriptors {
    config_desc: [u8; CONFIG_DESC_TOTAL_LEN],
    other_speed_desc: [u8; CONFIG_DESC_TOTAL_LEN],
    str_manufacturer: [u8; 64],
    str_product: [u8; 96],
    str_serial: [u8; 32],
    str_ctrl_iface: [u8; 64],
    str_config: [u8; 64],
    str_cmsis: [u8; 64],
}

impl RuntimeDescriptors {
    const fn new() -> Self {
        Self {
            config_desc: [0; CONFIG_DESC_TOTAL_LEN],
            other_speed_desc: [0; CONFIG_DESC_TOTAL_LEN],
            str_manufacturer: [0; 64],
            str_product: [0; 96],
            str_serial: [0; 32],
            str_ctrl_iface: [0; 64],
            str_config: [0; 64],
            str_cmsis: [0; 64],
        }
    }
}

struct DescCell(UnsafeCell<RuntimeDescriptors>);

// SAFETY: Mutated only during `init()` before `USB0` IRQ is enabled and inside
// the `USB0` ISR on bus reset; read only inside the `USB0` ISR for EP0 GET_DESCRIPTOR.
unsafe impl Sync for DescCell {}

static DESC: DescCell = DescCell(UnsafeCell::new(RuntimeDescriptors::new()));

#[inline]
const fn hex_nibble_lower(n: u8) -> u8 {
    match n & 0x0F {
        0..=9 => b'0' + (n & 0x0F),
        v => b'a' + (v - 10),
    }
}

fn encode_utf16le(dst: &mut [u8], ascii: &[u8]) {
    let max_chars = (dst.len().saturating_sub(2)) / 2;
    let len = ascii.len().min(max_chars);
    dst[0] = (2 + len * 2) as u8;
    dst[1] = DESC_TYPE_STRING;
    for (i, &ch) in ascii[..len].iter().enumerate() {
        dst[2 + i * 2] = ch;
        dst[3 + i * 2] = 0;
    }
}

fn patch_bulk_mps(cfg_desc: &mut [u8], bulk_mps: u16) {
    let total_len = cfg_desc.len();
    let mut off = 0usize;
    while off + 2 <= total_len {
        let desc_len = cfg_desc[off] as usize;
        let desc_type = cfg_desc[off + 1];
        if desc_len < 2 || off + desc_len > total_len {
            break;
        }
        if desc_type == DESC_TYPE_ENDPOINT && desc_len >= 7 && (cfg_desc[off + 3] & 0x03) == 0x02 {
            cfg_desc[off + 4] = lo(bulk_mps);
            cfg_desc[off + 5] = hi(bulk_mps);
        }
        off += desc_len;
    }
}

/// Initializes dynamic UTF-16LE product and serial string descriptors.
pub fn init(fw_version: &[u8; 4], serial_ascii: &[u8]) {
    // Format: "XDS110 (XX.XX.XX.XX) OpenFW CMSIS-DAP" (37 bytes)
    let mut product = *b"XDS110 (00.00.00.00) OpenFW CMSIS-DAP";
    let ver = [fw_version[3], fw_version[2], fw_version[1], fw_version[0]];
    for (idx, &byte) in ver.iter().enumerate() {
        let pos = 8 + idx * 3;
        product[pos] = hex_nibble_lower(byte >> 4);
        product[pos + 1] = hex_nibble_lower(byte);
    }

    unsafe {
        let d = &mut *DESC.0.get();
        d.config_desc.copy_from_slice(&CONFIG_DESC_TEMPLATE);
        encode_utf16le(&mut d.str_manufacturer, b"Texas Instruments");
        encode_utf16le(&mut d.str_product, &product);
        encode_utf16le(&mut d.str_serial, serial_ascii);
        encode_utf16le(&mut d.str_ctrl_iface, b"XDS110 Control Interface");
        encode_utf16le(&mut d.str_config, b"XDS110 Configuration");
        encode_utf16le(&mut d.str_cmsis, b"XDS110 CMSIS-DAP v2");
    }

    set_speed(true);
}

/// Patches Bulk endpoint `wMaxPacketSize` fields for HS (512 B) or FS (64 B).
pub fn set_speed(high_speed: bool) {
    let active_mps = if high_speed { BULK_MPS_HS } else { BULK_MPS_FS };
    let other_mps = if high_speed { BULK_MPS_FS } else { BULK_MPS_HS };

    unsafe {
        let d = &mut *DESC.0.get();
        patch_bulk_mps(&mut d.config_desc, active_mps);
        d.other_speed_desc.copy_from_slice(&d.config_desc);
        d.other_speed_desc[1] = DESC_TYPE_OTHER_SPEED_CFG;
        patch_bulk_mps(&mut d.other_speed_desc, other_mps);
    }
}

/// Looks up a standard USB descriptor slice (`Device`, `Config`, `String`, `BOS`, etc.).
///
/// # Safety
/// Must only be called from `USB0` ISR context after [`init`].
pub unsafe fn get(desc_type: u8, desc_index: u8) -> Option<&'static [u8]> {
    let d = unsafe { &*DESC.0.get() };
    match desc_type {
        DESC_TYPE_DEVICE => Some(&DEVICE_DESC),
        DESC_TYPE_CONFIGURATION if desc_index == 0 => Some(&d.config_desc),
        DESC_TYPE_DEV_QUALIFIER => Some(&DEVICE_QUALIFIER_DESC),
        DESC_TYPE_OTHER_SPEED_CFG if desc_index == 0 => Some(&d.other_speed_desc),
        DESC_TYPE_BOS if desc_index == 0 => Some(&BOS_DESC),
        DESC_TYPE_STRING => {
            let s: &'static [u8] = match desc_index {
                0 => &STR_LANGID,
                1 => &d.str_manufacturer,
                2 => &d.str_product,
                3 => &d.str_serial,
                4 => &d.str_ctrl_iface,
                5 => &d.str_config,
                6 => &d.str_cmsis,
                _ => return None,
            };
            let len = (s[0] as usize).min(s.len());
            Some(&s[..len])
        }
        _ => None,
    }
}

/// Returns the Microsoft OS 2.0 Descriptor Set (WinUSB + CMSIS-DAP v2 GUID for IF 5).
#[inline]
pub fn get_ms_os_20() -> &'static [u8] {
    &MS_OS_20_DESC_SET
}
