//! ADS127L01 SPI + uDMA Ch5/Ch24 ping-pong capture and boot calibration cache.
//!
//! Phase 5: `PB4` `nDRDY` -> uDMA Ch 5 -> `SSI1` Mode 1 @ 15 MHz -> uDMA Ch 24
//! ping-pong into a 64 KiB atomic ring buffer with `0x68` framed USB packets.
