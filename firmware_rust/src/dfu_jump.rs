//! Safe re-entry into TI's preserved 16 KiB USB DFU bootloader (`0x0000_0000`).
//!
//! Phase 2: `.uninit` double-reset failsafe cookie and clean USB/NVIC teardown
//! branching to the TI Flash DFU bootloader SVCall entry vector at `0x0000_002C`.
