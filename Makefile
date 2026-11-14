# G474_robomas_controller: command-line build (STM32CubeIDE's Debug/ build still works as before)
#   make         build into build/
#   make flash   program via ST-LINK/V2 (OpenOCD bundled with STM32CubeIDE)
TARGET = G474_robomas_controller
BUILD  = build

GCC_DIR ?= $(firstword $(wildcard /Applications/STM32CubeIDE.app/Contents/Eclipse/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*.macos64_*/tools/bin))
PREFIX  = $(if $(GCC_DIR),$(GCC_DIR)/,)arm-none-eabi-
CC      = $(PREFIX)gcc
CXX     = $(PREFIX)g++
SIZE    = $(PREFIX)size
OPENOCD ?= $(firstword $(wildcard /Applications/STM32CubeIDE.app/Contents/Eclipse/plugins/com.st.stm32cube.ide.mcu.externaltools.openocd.macos64_*/tools/bin/openocd))
OCD_SCRIPTS ?= $(firstword $(wildcard /Applications/STM32CubeIDE.app/Contents/Eclipse/plugins/com.st.stm32cube.ide.mcu.debug.openocd_*/resources/openocd/st_scripts))
STLINK_VIDPID ?= 0x0483 0x3748

USBD = Middlewares/ST/STM32_USB_Device_Library
C_SOURCES = $(wildcard Core/Src/*.c) $(wildcard Drivers/STM32G4xx_HAL_Driver/Src/*.c) \
            $(wildcard USB_Device/App/*.c) $(wildcard USB_Device/Target/*.c) \
            $(wildcard $(USBD)/Core/Src/*.c) $(USBD)/Class/CDC/Src/usbd_cdc.c
CXX_SOURCES = $(wildcard Core/Src/*.cpp)
ASM_SOURCES = Core/Startup/startup_stm32g474cbtx.s

CPU  = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
DEFS = -DSTM32G474xx -DUSE_HAL_DRIVER
INCS = -ICore/Inc -IDrivers/STM32G4xx_HAL_Driver/Inc -IDrivers/STM32G4xx_HAL_Driver/Inc/Legacy \
       -IDrivers/CMSIS/Device/ST/STM32G4xx/Include -IDrivers/CMSIS/Include \
       -IUSB_Device/App -IUSB_Device/Target -I$(USBD)/Core/Inc -I$(USBD)/Class/CDC/Inc
COMMON   = $(CPU) $(DEFS) $(INCS) -Os -g3 -Wall -ffunction-sections -fdata-sections
CFLAGS   = $(COMMON) -std=gnu11
CXXFLAGS = $(COMMON) -std=gnu++17 -fno-exceptions -fno-rtti -fno-use-cxa-atexit
LDFLAGS  = $(CPU) -TSTM32G474CBTX_FLASH.ld -specs=nano.specs -specs=nosys.specs \
           -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map -Wl,--print-memory-usage -Wl,--no-warn-rwx-segments

OBJS = $(addprefix $(BUILD)/,$(C_SOURCES:.c=.o) $(CXX_SOURCES:.cpp=.o) $(ASM_SOURCES:.s=.o))

all: $(BUILD)/$(TARGET).elf
	@$(SIZE) $<

$(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	@echo CC $<
	@$(CC) -c $(CFLAGS) -MMD -MP $< -o $@

$(BUILD)/%.o: %.cpp
	@mkdir -p $(dir $@)
	@echo CXX $<
	@$(CXX) -c $(CXXFLAGS) -MMD -MP $< -o $@

$(BUILD)/%.o: %.s
	@mkdir -p $(dir $@)
	@$(CC) -c $(CPU) -x assembler-with-cpp $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJS)
	@$(CXX) $(OBJS) $(LDFLAGS) -lm -o $@

flash: all
	$(OPENOCD) -s $(OCD_SCRIPTS) -c "adapter driver st-link; st-link vid_pid $(STLINK_VIDPID); transport select dapdirect_swd" \
	  -f target/stm32g4x.cfg -c "program $(BUILD)/$(TARGET).elf verify reset exit"

clean:
	rm -rf $(BUILD)

-include $(OBJS:.o=.d)
.PHONY: all flash clean
