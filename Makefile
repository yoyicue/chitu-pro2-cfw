# SPDX-License-Identifier: GPL-3.0-or-later
# chitu-pro2-cfw Makefile (macOS arm64 / Linux native pi32v2-llvm + LTO)

-include local.mk

BOARD         ?= pro2hd
XBOX_BT       ?= edr
BANK_SEQ      ?= 3

THIRD_PARTY   ?= third_party

# Auto-detect toolchain, BR23 SDK & cfg_tool.bin from ./third_party/ (fetched via `make fetch-deps`).
# Override TOOLCHAIN_BIN, SDK_DIR, or CFG_SOURCE via local.mk or command-line arguments.
TP_TOOLCHAIN  := $(firstword $(wildcard $(THIRD_PARTY)/pi32v2-llvm/*/bin))
TOOLCHAIN_BIN ?= $(if $(TP_TOOLCHAIN),$(TP_TOOLCHAIN),$(THIRD_PARTY)/pi32v2-llvm/bin)

TP_SDK_DIR    := $(if $(wildcard $(THIRD_PARTY)/fw-AC63_BT_SDK/include_lib),$(THIRD_PARTY)/fw-AC63_BT_SDK,)
SDK_DIR       ?= $(if $(TP_SDK_DIR),$(TP_SDK_DIR),$(THIRD_PARTY)/fw-AC63_BT_SDK)
SDK_INC       := $(SDK_DIR)/include_lib
SDK_BR23_INC  := $(SDK_INC)/driver/cpu/br23
# Official public GitHub Jieli-Tech/fw-AC63_BT_SDK (ac63_bt_sdk_release_v2.1.0)
SDK_BR23_LIB  := $(SDK_DIR)/cpu/br23/liba
SDK_CRYPTO_A  := $(if $(wildcard $(SDK_BR23_LIB)/crypto_toolbox_Ospeed.a),$(SDK_BR23_LIB)/crypto_toolbox_Ospeed.a,$(SDK_BR23_LIB)/crypto_toolbox_Osize.a)
SDK_HASH_A    := $(wildcard $(SDK_BR23_LIB)/bt_hash_enc.a)

TP_CFG_TOOL   := $(wildcard $(THIRD_PARTY)/fw-AC63_BT_SDK/cpu/br23/tools/cfg_tool.bin)
CFG_SOURCE    ?= $(if $(TP_CFG_TOOL),$(TP_CFG_TOOL),$(THIRD_PARTY)/fw-AC63_BT_SDK/cpu/br23/tools/cfg_tool.bin)

CC      := $(TOOLCHAIN_BIN)/pi32v2-clang
LD      := $(TOOLCHAIN_BIN)/pi32v2-ld.lld
OBJCOPY := $(TOOLCHAIN_BIN)/pi32v2-objcopy
OBJDUMP := $(TOOLCHAIN_BIN)/pi32v2-objdump
SIZE    := $(TOOLCHAIN_BIN)/pi32v2-size

ifeq ($(BOARD),devboard)
  BOARD_DEF := -DBOARD_DEVBOARD=1
else ifeq ($(BOARD),pro2hd)
  BOARD_DEF := -DBOARD_PRO2HD=1
else
  $(error Unsupported BOARD='$(BOARD)'. Use BOARD=pro2hd or BOARD=devboard)
endif

ifeq ($(XBOX_BT),edr)
  XBOX_BT_DEF    := -DCF_XBOX_BT_BLE=0
  VARIANT_SUFFIX :=
else ifeq ($(XBOX_BT),ble)
  XBOX_BT_DEF    := -DCF_XBOX_BT_BLE=1
  VARIANT_SUFFIX := _xbox_ble
else
  $(error Unsupported XBOX_BT='$(XBOX_BT)'. Use XBOX_BT=edr or XBOX_BT=ble)
endif

BUILD_DIR := build/$(BOARD)$(VARIANT_SUFFIX)
TARGET    := $(BUILD_DIR)/chitu_pro2_$(BOARD)$(VARIANT_SUFFIX)

AS_SRCS := src/startup.S
C_SRCS  := src/crt_init.c src/br23_irq.c src/bt_bond_store.c src/cfw_cfg_store.c \
           src/cfw_input_engine.c src/cfw_ota.c src/bt_sdk_glue.c src/bt_core.c \
           src/bt_ble_hogp.c src/bt_ble_kr.c src/bt_edr_switch1.c src/bt_edr_switch_wake.c \
           src/bt_edr_xbox.c src/switch1_proto.c \
           src/usb_core.c src/usb_cdc.c src/usb_xbox360.c src/usb_xbox_gip.c \
           src/usb_switch1.c src/hw_input.c src/hw_imu.c src/hw_nfc.c src/hw_nvram.c \
           src/hw_haptics.c src/hw_led.c src/hw_dock.c src/hw_power.c src/main.c
OBJS    := $(patsubst src/%.S,$(BUILD_DIR)/%.o,$(AS_SRCS)) \
           $(patsubst src/%.c,$(BUILD_DIR)/%.o,$(C_SRCS))

ASFLAGS := \
	-target pi32v2 \
	-mcpu=r3

CFLAGS := \
	-target pi32v2 \
	-mcpu=r3 \
	-Os \
	-flto \
	-ffunction-sections \
	-fdata-sections \
	-fno-builtin \
	-fno-stack-protector \
	-Wall -Wextra \
	$(BOARD_DEF) \
	$(XBOX_BT_DEF) \
	-DCONFIG_CPU_BR23=1 \
	-DCONFIG_FREE_RTOS_ENABLE=1 \
	-DEVENT_TOUCH_ENABLE_CONFIG=0 \
	-Iinclude \
	-Iboards \
	-isystem $(SDK_INC) \
	-isystem $(SDK_INC)/system \
	-isystem $(SDK_INC)/system/os \
	-isystem $(SDK_INC)/system/os/FreeRTOS \
	-isystem $(SDK_INC)/system/os/FreeRTOS/pi32v2 \
	-isystem $(SDK_INC)/system/generic \
	-isystem $(SDK_INC)/driver \
	-isystem $(SDK_BR23_INC) \
	-isystem $(SDK_INC)/btctrler \
	-isystem $(SDK_INC)/btstack

LDFLAGS := \
	-T ld/pro2hd.ld \
	--gc-sections \
	--wrap=request_irq \
	--wrap=xTaskCreate \
	--wrap=log_output_lock \
	--wrap=log_output_unlock \
	--wrap=bt_vm_interface \
	--wrap=syscfg_vm_init \
	--wrap=vm_write \
	--wrap=bredr_power_off \
	--wrap=hid_diy_data_try_send \
	--wrap=hid_send_cmd_ioctrl \
	--wrap=lc_sniff_ctrl \
	--wrap=link_conn_tx_empty \
	--wrap=lmp_tx_encryption_mode_req_dly \
	--wrap=lmp_tx_unsniff_req \
	--wrap=update_eir_data \
	--wrap=bredr_link_rx_irq_handler \
	--wrap=bredr_link_timeout_irq_handler \
	--wrap=lmp_acl_c_handler \
	-Map=$(TARGET).map

# Official JieLi BR23 LLVM bitcode archives (natively LTO-linked by pi32v2-ld.lld)
SDK_LIBS := \
	--start-group \
	$(SDK_BR23_LIB)/system.a \
	$(SDK_BR23_LIB)/cpu.a \
	$(SDK_BR23_LIB)/btctrler.a \
	$(SDK_BR23_LIB)/btstack.a \
	$(SDK_CRYPTO_A) \
	$(SDK_HASH_A) \
	$(SDK_BR23_LIB)/update.a \
	$(TOOLCHAIN_BIN)/../lib/clang/23/lib/pi32v2/libclang_rt.builtins.a \
	--end-group

HDRS := $(wildcard include/*.h) boards/board_$(BOARD)_cfg.h

.DEFAULT_GOAL := all
.PHONY: all bank editions clean disasm verify test fetch-deps regress-cli regress-test regress-cross FORCE

all: $(TARGET).enc.bin

bank: $(TARGET)_bankA.bin

editions:
	$(MAKE) BOARD=pro2hd XBOX_BT=edr bank
	$(MAKE) BOARD=pro2hd XBOX_BT=ble bank

fetch-deps:
	python3 tools/fetch_deps.py --write-local-mk

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: src/%.S | $(BUILD_DIR)
	$(CC) $(ASFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: src/%.c $(HDRS) | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET).elf: $(OBJS) ld/pro2hd.ld
	$(LD) $(LDFLAGS) $(OBJS) $(SDK_LIBS) -o $@
	$(SIZE) $@

$(BUILD_DIR)/app.bin: $(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(TARGET).enc.bin: $(BUILD_DIR)/app.bin tools/pack_chitu.py $(CFG_SOURCE) FORCE
	python3 tools/pack_chitu.py \
		--app $(BUILD_DIR)/app.bin \
		--stock-dec $(CFG_SOURCE) \
		--out-dec $(TARGET).dec.bin \
		--out-enc $(TARGET).enc.bin

$(TARGET)_bankA.bin: $(BUILD_DIR)/app.bin tools/pack_chitu.py $(CFG_SOURCE) FORCE
	python3 tools/pack_chitu.py \
		--app $(BUILD_DIR)/app.bin \
		--stock-dec $(CFG_SOURCE) \
		--out-dec $(TARGET).dec.bin \
		--out-enc $(TARGET).enc.bin \
		--out-bank $(TARGET)_bankA.bin \
		--seq $(BANK_SEQ)

disasm: $(TARGET).elf
	$(OBJDUMP) -h -d -S $(TARGET).elf

verify: $(TARGET)_bankA.bin
	python3 tools/pack_chitu.py --verify $(TARGET)_bankA.bin

HOST_CC      ?= cc
HOST_TEST_SRCS := tests/test_cfw_suite.c src/bt_bond_store.c src/bt_edr_xbox.c \
                  src/cfw_cfg_store.c src/cfw_input_engine.c src/cfw_ota.c \
                  src/bt_ble_hogp.c src/bt_ble_kr.c src/switch1_proto.c src/usb_switch1.c \
                  src/usb_cdc.c src/usb_xbox360.c src/usb_xbox_gip.c \
                  src/hw_haptics.c src/hw_led.c src/hw_dock.c src/hw_imu.c src/hw_input.c src/hw_nfc.c

test: editions
	mkdir -p build/host
	$(HOST_CC) -O2 -Wall -Wextra -DBOARD_PRO2HD=1 -iquote tests/mock_sdk -iquote include -iquote boards -Itests/mock_sdk \
		$(HOST_TEST_SRCS) -o build/host/test_cfw_suite
	./build/host/test_cfw_suite build/pro2hd/chitu_pro2_pro2hd.enc.bin build/pro2hd/chitu_pro2_pro2hd_bankA.bin
	./build/host/test_cfw_suite build/pro2hd_xbox_ble/chitu_pro2_pro2hd_xbox_ble.enc.bin build/pro2hd_xbox_ble/chitu_pro2_pro2hd_xbox_ble_bankA.bin
	python3 tests/test_flash_safe.py build/pro2hd/chitu_pro2_pro2hd_bankA.bin
	python3 tests/test_chitu_ota.py
	python3 tests/test_hil_gate.py
	python3 tools/elf_audit.py --objdump $(OBJDUMP) build/pro2hd/chitu_pro2_pro2hd.elf build/pro2hd_xbox_ble/chitu_pro2_pro2hd_xbox_ble.elf

regress-test:
	cargo test --manifest-path tools/chitu-regress/Cargo.toml

regress-cli:
	cargo build --release --manifest-path tools/chitu-regress/Cargo.toml

regress-cross:
	./tools/chitu-regress/cross_build.sh all

clean:
	rm -rf build

FORCE:
