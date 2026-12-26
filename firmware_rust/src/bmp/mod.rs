//! Runtime Normal/BMP mode manager and optional Black Magic Debug C FFI bridge.

pub mod mode;
#[cfg(feature = "bmp")]
pub mod platform;
#[cfg(feature = "bmp")]
pub mod tap;
