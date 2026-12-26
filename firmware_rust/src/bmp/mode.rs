//! Runtime Normal/BMP mode manager (Phase 4 baseline; BMP auto-switch added in Phase 7).

pub const PROBE_MODE_NORMAL: u8 = 0x00;
pub const PROBE_MODE_BMP: u8 = 0x01;
pub const PROBE_MODE_QUERY: u8 = 0xFF;

pub const PROBE_MODE_CAP_SWITCH: u8 = 1 << 0;
pub const PROBE_MODE_CAP_GDB_SERVER: u8 = 1 << 1;
pub const PROBE_MODE_CAP_DEFAULT_BMP: u8 = 1 << 2;

#[inline]
pub fn get() -> u8 {
    PROBE_MODE_NORMAL
}

#[inline]
pub fn get_caps() -> u8 {
    0
}

#[inline]
pub fn is_active() -> bool {
    false
}

#[inline]
pub fn rtt_is_active() -> bool {
    false
}

#[inline]
pub fn set(mode: u8) -> i32 {
    if mode == PROBE_MODE_NORMAL {
        0
    } else {
        -122 // XDS_ERR_INVALID_PARAM
    }
}
