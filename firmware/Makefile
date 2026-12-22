# ---------------------------------------------------------------------------
# CH32V203F8U6 (QFN20, 64KB Flash / 20KB SRAM)
# 工具链: xPack riscv-none-elf-gcc 12.2.0  (gcc 12+ 必须显式 _zicsr)
#
# 用法:
#   source ../scripts/env.sh
#   make
# ---------------------------------------------------------------------------

MG_ROOT ?= $(abspath $(CURDIR)/..)
SDK     ?= $(MG_ROOT)/sdk/ch32v20x
SRC     := $(SDK)/EVT/EXAM/SRC

CROSS   ?= riscv-none-elf-
CC      := $(CROSS)gcc
OBJCOPY := $(CROSS)objcopy
OBJDUMP := $(CROSS)objdump
SIZE    := $(CROSS)size
PYTHON  ?= python3

# CH32V203F8U6 -> D6 (startup 头注释已确认包含 CH32V203F8)
STARTUP  := startup_ch32v20x_D6.S
LDSCRIPT := $(SRC)/Ld/Link.ld

ARCH    := -march=rv32imac_zicsr_zifencei -mabi=ilp32

INCLUDES := -I. -I$(SRC)/Core -I$(SRC)/Debug -I$(SRC)/Peripheral/inc

COMMON  := $(ARCH) -msmall-data-limit=8 -mno-save-restore -mcmodel=medany
# ---- 构建模式: make (调试版) / make MODE=release (正式版) ----
MODE    ?= debug
ifeq ($(MODE),release)
  MODE_DEF := -DAPP_MODE_DEBUG=0
  BUILD    := build/release
  TARGET   := firmware_release
  LDSCRIPT := app_release.ld
  COMBINED_HEX := $(BUILD)/bootloader_plus_release.hex
else
  MODE_DEF := -DAPP_MODE_DEBUG=1
  BUILD    := build
  TARGET   := firmware_debug
  LDSCRIPT := $(SRC)/Ld/Link.ld
  COMBINED_HEX :=
endif

CFLAGS  := $(COMMON) -Os -ffunction-sections -fdata-sections -fsigned-char \
           -Wall -g -DCH32V20x_D6 $(MODE_DEF) -MMD -MP $(INCLUDES)
ASFLAGS := $(ARCH) $(INCLUDES)

LDFLAGS := $(COMMON) -nostartfiles -Xlinker --gc-sections \
           --specs=nano.specs --specs=nosys.specs \
           -T$(LDSCRIPT) -Wl,-Map=$(BUILD)/$(TARGET).map
LDLIBS  := -lc -lm

APP_SRC := main.c system_ch32v20x.c ch32v20x_it.c debug.c sensor.c motor.c stream.c ctrl.c traj.c
ifeq ($(MODE),release)
  APP_SRC += dxl.c
endif
APP_OBJ := $(addprefix $(BUILD)/,$(APP_SRC:.c=.o))

vpath %.c $(SRC)/Core $(SRC)/Debug $(SRC)/Peripheral/src

SDK_C   := core_riscv.c $(notdir $(wildcard $(SRC)/Peripheral/src/*.c))
SDK_OBJ := $(addprefix $(BUILD)/sdk/,$(SDK_C:.c=.o))

STARTUP_OBJ := $(BUILD)/startup_ch32v20x_D6.o

OBJS := $(STARTUP_OBJ) $(APP_OBJ) $(SDK_OBJ)

# ---- 常驻 Bootloader（固定布局，Release/Debug 共用） ----
BOOT_BUILD := build/bootloader
BOOT_TARGET := bootloader
BOOT_APP_SRC := bootloader.c system_ch32v20x.c
BOOT_APP_OBJ := $(addprefix $(BOOT_BUILD)/,$(BOOT_APP_SRC:.c=.o))
BOOT_SDK_OBJ := $(addprefix $(BOOT_BUILD)/sdk/,$(SDK_C:.c=.o))
BOOT_STARTUP_OBJ := $(BOOT_BUILD)/boot_startup_ch32v20x_D6.o
BOOT_OBJS := $(BOOT_STARTUP_OBJ) $(BOOT_APP_OBJ) $(BOOT_SDK_OBJ)
BOOT_LDFLAGS := $(COMMON) -nostartfiles -Xlinker --gc-sections \
              --specs=nano.specs --specs=nosys.specs \
              -Tbootloader.ld -Wl,-Map=$(BOOT_BUILD)/$(BOOT_TARGET).map
BOOT_LDLIBS := -lc -lm

.PHONY: all clean size boot force

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).bin \
     $(BOOT_BUILD)/$(BOOT_TARGET).elf $(BOOT_BUILD)/$(BOOT_TARGET).hex \
     $(BOOT_BUILD)/$(BOOT_TARGET).bin $(COMBINED_HEX)

boot: $(BOOT_BUILD)/$(BOOT_TARGET).elf $(BOOT_BUILD)/$(BOOT_TARGET).hex \
    $(BOOT_BUILD)/$(BOOT_TARGET).bin

$(BUILD)/$(TARGET).elf: $(OBJS) $(LDSCRIPT)
	$(CC) $(OBJS) $(LDFLAGS) $(LDLIBS) -o $@
	$(SIZE) $@

$(BUILD)/$(TARGET).hex: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

ifeq ($(MODE),release)
APP_CODE_BIN := $(BUILD)/$(TARGET).code.bin
$(APP_CODE_BIN): $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(BUILD)/$(TARGET).bin: $(APP_CODE_BIN) \
    $(MG_ROOT)/scripts/mk_app_image.py $(MG_ROOT)/scripts/app_meta.py fw_version.h
	$(PYTHON) $(MG_ROOT)/scripts/mk_app_image.py \
	    --input $(APP_CODE_BIN) \
	    --version-header fw_version.h \
	    --output $@
else
$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@
endif

$(BOOT_BUILD)/$(BOOT_TARGET).elf: $(BOOT_OBJS) bootloader.ld
	$(CC) $(BOOT_OBJS) $(BOOT_LDFLAGS) $(BOOT_LDLIBS) -o $@
	$(SIZE) $@

$(BOOT_BUILD)/$(BOOT_TARGET).hex: $(BOOT_BUILD)/$(BOOT_TARGET).elf
	$(OBJCOPY) -O ihex $< $@

$(BOOT_BUILD)/$(BOOT_TARGET).bin: $(BOOT_BUILD)/$(BOOT_TARGET).elf
	$(OBJCOPY) -O binary $< $@

ifneq ($(COMBINED_HEX),)
$(COMBINED_HEX): $(BOOT_BUILD)/$(BOOT_TARGET).bin $(BUILD)/$(TARGET).bin \
                   $(MG_ROOT)/scripts/mk_combined_hex.py \
                   $(MG_ROOT)/scripts/app_meta.py force
	$(PYTHON) $(MG_ROOT)/scripts/mk_combined_hex.py \
	    --bootloader $(BOOT_BUILD)/$(BOOT_TARGET).bin \
	    --app $(BUILD)/$(TARGET).bin \
	    --output $@
endif

force:

$(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD)/sdk/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD)/%.o: %.S
	@mkdir -p $(dir $@)
	$(CC) -c $(ASFLAGS) $< -o $@

$(BOOT_BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) -c $(CFLAGS) $< -o $@

$(BOOT_BUILD)/sdk/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) -c $(CFLAGS) $< -o $@

$(BOOT_BUILD)/%.o: %.S
	@mkdir -p $(dir $@)
	$(CC) -c $(ASFLAGS) $< -o $@

size: $(BUILD)/$(TARGET).elf $(BOOT_BUILD)/$(BOOT_TARGET).elf
	$(SIZE) $^

clean:
	rm -rf $(BUILD) $(BOOT_BUILD)

-include $(shell find $(BUILD) $(BOOT_BUILD) -name '*.d' 2>/dev/null)
