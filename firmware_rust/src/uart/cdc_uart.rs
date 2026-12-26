//! `UART0` (`CDC0`, full-duplex up to 2 Mbps) and `UART7` RX (`CDC1`, `PC4`) bridges.
//!
//! Phase 4: Priority-1 NVIC ISRs feeding lock-free SPSC ring buffers to USB CDC.
