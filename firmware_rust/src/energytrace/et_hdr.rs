//! EnergyTrace HDR 256 kS/s engine (Phase 5 stub providing HW info & idle hooks).

pub const ET_HW_TYPE_HDR: u32 = 0x0000_0002;
pub const ET_HW_CAPS_DEFAULT: u8 = 0x07;

#[inline]
pub fn is_running() -> bool {
    false
}

#[inline]
pub fn get_hw_info() -> (i32, u32, u8) {
    (0, ET_HW_TYPE_HDR, ET_HW_CAPS_DEFAULT)
}

#[inline]
pub fn cleanup() -> i32 {
    0
}
