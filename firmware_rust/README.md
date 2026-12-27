# LP-XDS110ET Open-Source Rust Firmware (`MSP432E401Y`)

Clean-room, `#![no_std]` bare-metal Rust port of [`firmware_src/`](../firmware_src/) for the **Texas Instruments LP-XDS110ET** (`MCU101 Rev B`, `MSP432E401YTPDT` @ 120 MHz, `hw_version = 0x23`), built on [`lib-rust-cm`](https://github.com/custom-electronics/lib-rust-cm).

> **Status:** Complete and hardware-verified on LP-XDS110ET (`LS4205CD`) across all 7 phases (pure-Rust Normal mode + optional `--features bmp` Black Magic Debug GDB/RTT server).

## Prerequisites

```bash
rustup target add thumbv7em-none-eabihf
```

## Build & Flash Workflow

```bash
# Pure-Rust firmware (Normal mode: XDS110, CMSIS-DAP v2, EnergyTrace HDR, Dual CDC UART, Aux GPIO)
(cd firmware_rust && cargo build --release)

# Hybrid build with Black Magic Debug GDB/RTT server (boots in Normal mode; auto-switches to BMP on GDB packet)
(cd firmware_rust && cargo build --release --features bmp)

# Hybrid build booting directly in BMP mode
(cd firmware_rust && cargo build --release --features default-bmp-mode)

# Convert ELF -> BIN and flash via xds110-et DFU tool
arm-none-eabi-objcopy -O binary \
  firmware_rust/target/thumbv7em-none-eabihf/release/lp-xds110et-firmware \
  firmware_rust/target/firmware.bin
cargo run --release --manifest-path xds110-et/Cargo.toml -- dfu-flash -r firmware_rust/target/firmware.bin
```

## Module Map (1:1 with `firmware_src/src/`)

| Rust Module | C Reference | Responsibility |
|---|---|---|
| `src/main.rs` | `src/main.c` | Entry point, `.rodata.version`, super-loop, WFI idle |
| `src/board.rs` | `src/board.c`, `board_lp_xds110et.h` | 120 MHz PLL, SysTick 1 kHz, LEDs, HW ID, ULPI detect, nSRST |
| `src/dfu_jump.rs` | `src/dfu_jump.c` | `.uninit` double-reset failsafe & TI DFU re-entry (`0x0000_002C`) |
| `src/ringbuf.rs` | *(inline ring buffers)* | Lock-free atomic SPSC ring buffer (`Acquire`/`Release`) |
| `src/usb/` | `src/usb/usb_{descriptors,device}.c` | USB 2.1 HS composite + BOS/MS OS 2.0 + MUSB ULPI stack |
| `src/protocol/xds_cmd.rs` | `src/protocol/xds_cmd.c` | XDS110 `0x2A` framing & command dispatcher |
| `src/energytrace/et_hdr.rs` | `src/energytrace/et_hdr.c` | ADS127L01 SSI1 + uDMA Ch5/Ch24 ping-pong + boot cal cache |
| `src/uart/cdc_uart.rs` | `src/uart/cdc_uart.c` | `UART0` (CDC0) & `UART7` RX (CDC1) prio-1 ISR bridges |
| `src/gpio/aux_gpio.rs` | `src/gpio/aux_gpio.c` | Target Aux GPIOs (`PF0..PF2`, `U49` `PJ0`/`PJ1`) & LED blink |
| `src/dap/` | `src/dap/{swd,cmsis_dap,xds_swd}.c` | Bit-masked GPIO SWD, CMSIS-DAP v2 WinUSB, XDS110 CMAPI/SACI |
| `src/bmp/` | `src/bmp/{bmp_mode,bmp_platform,bmp_tap}.c` | Runtime Normal/BMP mode manager & optional C BMP FFI bridge |
