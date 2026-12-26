//! Lock-free single-producer / single-consumer (SPSC) ring buffer.
//!
//! Uses `Acquire`/`Release` atomic head/tail indices for zero-copy ISR ↔ main
//! and Prio-0 DMA ↔ Prio-2 USB0 transfers without disabling high-priority ISRs.
