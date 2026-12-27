# Makefile for TI MSP432E401Y Firmware (XDS110 / LP-XDS110ET)
#
# Builds bare-metal firmware targeting flash offset 0x4000 (DFU application space)
# using libopencm3 (msp432/e4) with zero TI SDK or CMSIS dependencies.

TARGET     ?= firmware
BUILD_DIR   = build
PYTHON     ?= python

# Verbosity control (use V=1 or VERBOSE=1 for full command lines)
V          ?= 0
VERBOSE    ?= $(V)

ifeq ($(VERBOSE),1)
Q          :=
ECHO       := @:
else
Q          := @
ECHO       := @echo
endif

# Standalone toolchain path (if fetched locally)
TOOLCHAIN_DIR ?= toolchain

ifneq ($(wildcard $(TOOLCHAIN_DIR)/bin/arm-none-eabi-gcc.exe),)
TOOLCHAIN_BIN := $(abspath $(TOOLCHAIN_DIR)/bin)
export PATH   := $(TOOLCHAIN_BIN):$(PATH)
CC            := $(TOOLCHAIN_BIN)/arm-none-eabi-gcc
OBJCOPY       := $(TOOLCHAIN_BIN)/arm-none-eabi-objcopy
OBJDUMP       := $(TOOLCHAIN_BIN)/arm-none-eabi-objdump
SIZE          := $(TOOLCHAIN_BIN)/arm-none-eabi-size
else
CC            := arm-none-eabi-gcc
OBJCOPY       := arm-none-eabi-objcopy
OBJDUMP       := arm-none-eabi-objdump
SIZE          := arm-none-eabi-size
endif

# Architecture & Hardware Floating-Point flags for Cortex-M4F
MCU_FLAGS   = -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16

# libopencm3 paths
LOCM3_DIR       = third_party/libopencm3
LOCM3_STAMP     = $(LOCM3_DIR)/include/libopencm3/msp432/e4/usb.h
LOCM3_IRQ_JSON  = $(LOCM3_DIR)/include/libopencm3/msp432/e4/irq.json
LOCM3_NVIC_H    = $(LOCM3_DIR)/include/libopencm3/msp432/e4/nvic.h
LOCM3_VEC_NVIC  = $(LOCM3_DIR)/lib/msp432/e4/vector_nvic.c

# Include paths
INCLUDES    = -Isrc \
              -I$(LOCM3_DIR)/include

# Black Magic Debug Probe (BMP) build options
#   BMP_ENABLE=1       Compile & link Black Magic Debug GDB/RTT server (GPLv3)
#   BMP_DEFAULT_MODE=0 Boot in Normal mode (0, default; auto-switches to BMP on GDB packet) or BMP mode (1)
BMP_ENABLE       ?= 1
BMP_DEFAULT_MODE ?= 0

ifeq ($(BMP_ENABLE),0)
EFFECTIVE_BMP_DEFAULT_MODE := 0
else
EFFECTIVE_BMP_DEFAULT_MODE := $(BMP_DEFAULT_MODE)
endif

# Preprocessor defines
DEFINES     = -DMSP432E4 \
              -DFW_DEFAULT_BMP_MODE=$(EFFECTIVE_BMP_DEFAULT_MODE) \
              -DFW_BMP_GDB_COMPILED=$(BMP_ENABLE)

# Compiler options (LTO, dead code stripping, standards compliance)
CFLAGS      = $(MCU_FLAGS) $(DEFINES) $(INCLUDES) \
              -O3 -flto -g3 -Wall -Wextra \
              -Wno-unused-parameter -Wno-old-style-declaration \
              -ffunction-sections -fdata-sections \
              -MMD -MP \
              -std=c99

# Linker options (links against newlib-nano with nosys syscall stubs)
LDFLAGS     = $(MCU_FLAGS) \
              --specs=nano.specs \
              --specs=nosys.specs \
              -T msp432e401y.ld \
              -nostartfiles \
              -Wl,--gc-sections \
              -Wl,-Map=$(BUILD_DIR)/$(TARGET).map

# Source files
APP_SRCS    = src/main.c src/board.c src/dfu_jump.c \
              src/usb/usb_descriptors.c src/usb/usb_device.c \
              src/protocol/xds_cmd.c \
              src/energytrace/et_hdr.c \
              src/uart/cdc_uart.c \
              src/gpio/aux_gpio.c \
              src/dap/cmsis_dap.c src/dap/swd.c src/dap/xds_swd.c

LOCM3_SRCS  = $(LOCM3_DIR)/lib/cm3/vector.c \
              $(LOCM3_DIR)/lib/cm3/nvic.c \
              $(LOCM3_DIR)/lib/cm3/systick.c \
              $(LOCM3_DIR)/lib/cm3/scb.c \
              $(LOCM3_DIR)/lib/cm3/dwt.c \
              $(LOCM3_DIR)/lib/cm3/assert.c \
              $(LOCM3_DIR)/lib/cm3/sync.c \
              $(LOCM3_DIR)/lib/msp432/e4/systemcontrol.c \
              $(LOCM3_DIR)/lib/msp432/e4/flash.c \
              $(LOCM3_DIR)/lib/msp432/e4/gpio.c \
              $(LOCM3_DIR)/lib/msp432/e4/uart.c \
              $(LOCM3_DIR)/lib/msp432/e4/ssi.c \
              $(LOCM3_DIR)/lib/msp432/e4/udma.c \
              $(LOCM3_DIR)/lib/msp432/e4/usb.c

# Black Magic Debug core & Cortex-M targets (compiled as gnu11 when BMP_ENABLE=1)
BMP_DIR       = third_party/blackmagic/src
BMP_STAMP     = $(BMP_DIR)/gdb_main.c
BMP_VERSION_H = $(BUILD_DIR)/bmp/version.h

ifeq ($(BMP_ENABLE),1)
BMP_INCLUDES  = -Isrc/bmp -I$(BUILD_DIR)/bmp -I$(BMP_DIR) -I$(BMP_DIR)/include -I$(BMP_DIR)/target
BMP_DEFINES   = -DNO_LIBOPENCM3=1 -DCONFIG_BMDA=0 -DENABLE_DEBUG=0 -DENABLE_RTT=1 \
                -DADVERTISE_NOACKMODE=1 \
                -DCONFIG_CORTEXM=1 -DCONFIG_STM=1 -DCONFIG_NRF=1 -DCONFIG_TI=1 \
                -DCONFIG_TI_ICEPICK=1 -DCONFIG_LPC=1 -DCONFIG_SAM=1 -DCONFIG_NXP=1 \
                -DCONFIG_RA=1 -DCONFIG_PUYA=1 -DCONFIG_GD32=1
BMP_CFLAGS    = $(MCU_FLAGS) $(DEFINES) $(BMP_DEFINES) $(BMP_INCLUDES) $(INCLUDES) \
                -O3 -flto -g3 -Wall \
                -Wno-unused-parameter -Wno-sign-compare -Wno-unused-function \
                -ffunction-sections -fdata-sections \
                -MMD -MP \
                -std=gnu11
BMP_BRIDGE_SRCS = src/bmp/bmp_mode.c src/bmp/bmp_platform.c src/bmp/bmp_tap.c \
                  src/bmp/bmp_cc23xx_hooks.c \
                  src/bmp/ti_cc_common.c src/bmp/cc23xx.c
BMP_CORE_SRCS = $(BMP_DIR)/command.c $(BMP_DIR)/crc32.c $(BMP_DIR)/exception.c \
                $(BMP_DIR)/gdb_main.c $(BMP_DIR)/gdb_packet.c $(BMP_DIR)/hex_utils.c \
                $(BMP_DIR)/maths_utils.c $(BMP_DIR)/morse.c $(BMP_DIR)/remote.c \
                $(BMP_DIR)/rtt.c $(BMP_DIR)/timing.c
BMP_TARGET_SRCS = $(BMP_DIR)/target/adi.c $(BMP_DIR)/target/adiv5.c \
                  $(BMP_DIR)/target/adiv5_jtag.c $(BMP_DIR)/target/adiv5_swd.c \
                  $(BMP_DIR)/target/adiv6.c $(BMP_DIR)/target/cortex.c \
                  $(BMP_DIR)/target/cortexm.c $(BMP_DIR)/target/gdb_reg.c \
                  $(BMP_DIR)/target/jtag_devs.c $(BMP_DIR)/target/jtag_scan.c \
                  $(BMP_DIR)/target/onboard_flash.c $(BMP_DIR)/target/semihosting.c \
                  $(BMP_DIR)/target/sfdp.c $(BMP_DIR)/target/spi.c \
                  $(BMP_DIR)/target/target.c $(BMP_DIR)/target/target_flash.c \
                  $(BMP_DIR)/target/target_probe.c \
                  $(BMP_DIR)/target/stm32_common.c $(BMP_DIR)/target/stm32f1.c \
                  $(BMP_DIR)/target/stm32f4.c $(BMP_DIR)/target/stm32g0.c \
                  $(BMP_DIR)/target/stm32h5.c $(BMP_DIR)/target/stm32h7.c \
                  $(BMP_DIR)/target/stm32l0.c $(BMP_DIR)/target/stm32l4.c \
                  $(BMP_DIR)/target/stm32mp15.c $(BMP_DIR)/target/stm32wb0.c \
                  $(BMP_DIR)/target/nrf51.c $(BMP_DIR)/target/nrf54l.c $(BMP_DIR)/target/nrf91.c \
                  $(BMP_DIR)/target/msp432e4.c $(BMP_DIR)/target/msp432p4.c \
                  $(BMP_DIR)/target/mspm0.c $(BMP_DIR)/target/icepick.c \
                  $(BMP_DIR)/target/lpc_common.c $(BMP_DIR)/target/lpc11xx.c \
                  $(BMP_DIR)/target/lpc15xx.c $(BMP_DIR)/target/lpc17xx.c \
                  $(BMP_DIR)/target/lpc40xx.c $(BMP_DIR)/target/lpc43xx.c \
                  $(BMP_DIR)/target/lpc546xx.c $(BMP_DIR)/target/lpc55xx.c \
                  $(BMP_DIR)/target/sam3x.c $(BMP_DIR)/target/sam4l.c \
                  $(BMP_DIR)/target/samd.c $(BMP_DIR)/target/samx5x.c \
                  $(BMP_DIR)/target/imxrt.c $(BMP_DIR)/target/kinetis.c \
                  $(BMP_DIR)/target/nxpke04.c $(BMP_DIR)/target/s32k3xx.c \
                  $(BMP_DIR)/target/renesas_ra.c $(BMP_DIR)/target/puya.c
BMP_SRCS      = $(BMP_BRIDGE_SRCS) $(BMP_CORE_SRCS) $(BMP_TARGET_SRCS)
BMP_OBJS      = $(patsubst %.c,$(BUILD_DIR)/%.o,$(BMP_SRCS))
# GNU ld --wrap requires non-LTO relocations on wrapped callers, callees, and wrappers
BMP_WRAP_SRCS = src/bmp/bmp_cc23xx_hooks.c \
                $(BMP_DIR)/target/adi.c $(BMP_DIR)/target/adiv5.c \
                $(BMP_DIR)/target/adiv5_jtag.c $(BMP_DIR)/target/adiv5_swd.c \
                $(BMP_DIR)/target/adiv6.c $(BMP_DIR)/target/cortexm.c \
                $(BMP_DIR)/target/lpc55xx.c $(BMP_DIR)/target/mspm0.c
BMP_WRAP_OBJS = $(patsubst %.c,$(BUILD_DIR)/%.o,$(BMP_WRAP_SRCS))
$(BMP_WRAP_OBJS): BMP_CFLAGS += -fno-lto
LDFLAGS      += -Wl,--wrap=adiv5_dp_init \
                -Wl,--wrap=adi_configure_ap \
                -Wl,--wrap=lpc55_dmap_probe \
                -Wl,--wrap=mspm0_probe
else
APP_SRCS     += src/bmp/bmp_mode.c
BMP_SRCS      =
BMP_OBJS      =
endif

FORMAT_FILES = $(wildcard src/*.c src/*.h src/*/*.c src/*/*.h)

SRCS        = $(APP_SRCS) $(LOCM3_SRCS)
APP_OBJS    = $(patsubst %.c,$(BUILD_DIR)/%.o,$(SRCS))
OBJS        = $(APP_OBJS) $(BMP_OBJS)
DEPS        = $(OBJS:.o=.d)

# Build configuration stamp: triggers a clean rebuild whenever Makefile or build
# flags (e.g. BMP_ENABLE, BMP_DEFAULT_MODE, CFLAGS, LDFLAGS) change.
BUILD_CFG_STAMP = $(BUILD_DIR)/.build_config
BUILD_CFG_SIG   = $(CC)|$(BMP_ENABLE)|$(EFFECTIVE_BMP_DEFAULT_MODE)|$(CFLAGS)|$(BMP_CFLAGS)|$(LDFLAGS)|$(SRCS)|$(BMP_SRCS)

.PHONY: all clean libopencm3 fetch-bmp bmp fetch-toolchain toolchain inspect flash clang-format compile-commands clangd-check test-hil test-swd FORCE

all: $(BUILD_DIR)/$(TARGET).bin $(BUILD_DIR)/$(TARGET).hex compile_commands.json

FORCE:

$(BUILD_CFG_STAMP): FORCE
	$(Q)CUR='$(BUILD_CFG_SIG)'; \
	OLD=$$(cat "$@" 2>/dev/null || true); \
	if [ ! -f "$@" ] || [ Makefile -nt "$@" ] || [ "$$CUR" != "$$OLD" ]; then \
		if [ -d "$(BUILD_DIR)" ]; then \
			echo "  CLEAN Makefile or build configuration changed"; \
			rm -rf $(BUILD_DIR); \
		fi; \
		mkdir -p $(BUILD_DIR)/src $(BUILD_DIR)/$(LOCM3_DIR)/lib/cm3 $(BUILD_DIR)/$(LOCM3_DIR)/lib/msp432/e4; \
		printf '%s' "$$CUR" > "$@"; \
	fi

# Ensure build-config check and libopencm3/BMP sources + generated NVIC headers are ready
$(APP_OBJS): $(BUILD_CFG_STAMP) | $(LOCM3_NVIC_H) $(LOCM3_VEC_NVIC)
ifeq ($(BMP_ENABLE),1)
$(BMP_OBJS): $(BUILD_CFG_STAMP) | $(LOCM3_NVIC_H) $(LOCM3_VEC_NVIC) $(BMP_STAMP) $(BMP_VERSION_H)
endif

$(LOCM3_STAMP):
	$(ECHO) "libopencm3 submodule not initialized. Initializing..."
	$(Q)git -C .. submodule update --init firmware_src/$(LOCM3_DIR)

$(LOCM3_NVIC_H) $(LOCM3_VEC_NVIC): $(LOCM3_IRQ_JSON) | $(LOCM3_STAMP)
	$(ECHO) "  GEN   libopencm3 msp432/e4 NVIC headers"
	$(Q)(cd $(LOCM3_DIR) && $(PYTHON) ./scripts/irq2nvic_h ./include/libopencm3/msp432/e4/irq.json)

$(BMP_STAMP):
	$(ECHO) "Black Magic Debug sources not found. Fetching main branch..."
	$(Q)$(PYTHON) scripts/fetch_bmp.py

$(BMP_VERSION_H): $(BMP_STAMP) $(BUILD_CFG_STAMP)
	$(Q)mkdir -p $(dir $@)
	$(Q)VCS_TAG=$$(git -C third_party/blackmagic describe --always --dirty 2>/dev/null || echo "v2.0-openfw"); \
		printf '#define FIRMWARE_VERSION "v2.0-%s"\n' "$$VCS_TAG" > $@

libopencm3:
	$(Q)git -C .. submodule update --init firmware_src/$(LOCM3_DIR)

fetch-bmp bmp:
	$(Q)$(PYTHON) scripts/fetch_bmp.py

fetch-toolchain toolchain:
	$(Q)$(PYTHON) scripts/fetch_toolchain.py

$(BUILD_DIR):
	$(Q)mkdir -p $(BUILD_DIR)/src

$(BUILD_DIR)/%.o: %.c
	$(Q)mkdir -p $(dir $@)
	$(ECHO) "  CC    $<"
	$(Q)$(CC) $(CFLAGS) -c $< -o $@

ifeq ($(BMP_ENABLE),1)
$(BMP_OBJS): $(BUILD_DIR)/%.o: %.c
	$(Q)mkdir -p $(dir $@)
	$(ECHO) "  BMP   $<"
	$(Q)$(CC) $(BMP_CFLAGS) -c $< -o $@
endif

$(BUILD_DIR)/$(TARGET).elf: $(OBJS) msp432e401y.ld
	$(ECHO) "  LD    $@"
	$(Q)$(CC) $(OBJS) $(LDFLAGS) -o $@
	$(ECHO) "--- Size Information ---"
	$(Q)$(SIZE) $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(ECHO) "  OBJCOPY $@"
	$(Q)$(OBJCOPY) -O binary $< $@

$(BUILD_DIR)/$(TARGET).hex: $(BUILD_DIR)/$(TARGET).elf
	$(ECHO) "  OBJCOPY $@"
	$(Q)$(OBJCOPY) -O ihex $< $@

inspect: $(BUILD_DIR)/$(TARGET).bin
	$(Q)$(PYTHON) ../py_ref/firmware_analysis/inspect_firmware.py $<

flash: $(BUILD_DIR)/$(TARGET).bin
	$(Q)cargo run --release --manifest-path ../xds110-et/Cargo.toml -- dfu-flash -r $<

clang-format:
	$(ECHO) "  FMT   $(FORMAT_FILES)"
	$(Q)uvx clang-format@latest -i $(FORMAT_FILES)

compile_commands.json: Makefile scripts/gen_compile_commands.py $(BUILD_CFG_STAMP)
	$(ECHO) "  CDB   $@"
	$(Q)$(PYTHON) scripts/gen_compile_commands.py .

compile-commands:
	$(ECHO) "  CDB   compile_commands.json"
	$(Q)$(PYTHON) scripts/gen_compile_commands.py .

CLANGD ?= clangd

clangd-check cc-check: compile_commands.json
	$(Q)for f in $(FORMAT_FILES); do \
		echo "  CHECK $$f"; \
		$(CLANGD) --compile-commands-dir=. --tweaks= --log=error --check=$$f || exit 1; \
	done

SWD_TARGET_CFG ?= target/stm32g0x.cfg

test-hil:
	$(Q)$(PYTHON) tests/hil_stress_test.py

test-swd:
	$(Q)$(PYTHON) tests/swd_target_test.py --target-cfg $(SWD_TARGET_CFG)

clean:
	$(Q)rm -rf $(BUILD_DIR) compile_commands.json

-include $(DEPS)
