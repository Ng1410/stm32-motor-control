# Makefile — STM32H750VBT6 motor control firmware

TARGET  = firmware
BUILD   = build
CUBE    = ../stm32cubeh7
HAL_SRC = $(CUBE)/Drivers/STM32H7xx_HAL_Driver/Src
HAL_INC = $(CUBE)/Drivers/STM32H7xx_HAL_Driver/Inc
CMSIS_D = $(CUBE)/Drivers/CMSIS/Device/ST/STM32H7xx
CMSIS_C = $(CUBE)/Drivers/CMSIS/Include

CC      = arm-none-eabi-gcc
OBJCOPY = arm-none-eabi-objcopy
SIZE    = arm-none-eabi-size

CPU     = -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
DEFS    = -DSTM32H750xx -DUSE_HAL_DRIVER -DARM_MATH_CM7

INCS    = -ICore/Inc \
          -I$(HAL_INC) \
          -I$(HAL_INC)/Legacy \
          -I$(CMSIS_D)/Include \
          -I$(CMSIS_C)

CFLAGS  = $(CPU) $(DEFS) $(INCS) \
          -Wall -fdata-sections -ffunction-sections \
          -std=c11 -O2

LDFLAGS = $(CPU) -TSTM32H750VBT6_FLASH.ld \
          -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map \
          --specs=nano.specs --specs=nosys.specs

# ── Application sources ──────────────────────────────────────────────────────
APP_SRC = Core/Src/main.c \
          Core/Src/motor.c \
          Core/Src/encoder.c \
          Core/Src/uart_comm.c \
          Core/Src/packets.c \
          Core/Src/calibration.c \
          Core/Src/control_loop.c \
          Core/Src/persistent_state.c \
          Core/Src/fault_manager.c

# ── HAL sources (only enabled modules) ───────────────────────────────────────
HAL_C   = $(HAL_SRC)/stm32h7xx_hal.c \
          $(HAL_SRC)/stm32h7xx_hal_cortex.c \
          $(HAL_SRC)/stm32h7xx_hal_dma.c \
          $(HAL_SRC)/stm32h7xx_hal_dma_ex.c \
          $(HAL_SRC)/stm32h7xx_hal_exti.c \
          $(HAL_SRC)/stm32h7xx_hal_flash.c \
          $(HAL_SRC)/stm32h7xx_hal_flash_ex.c \
          $(HAL_SRC)/stm32h7xx_hal_gpio.c \
          $(HAL_SRC)/stm32h7xx_hal_pwr.c \
          $(HAL_SRC)/stm32h7xx_hal_pwr_ex.c \
          $(HAL_SRC)/stm32h7xx_hal_rcc.c \
          $(HAL_SRC)/stm32h7xx_hal_rcc_ex.c \
          $(HAL_SRC)/stm32h7xx_hal_uart.c \
          $(HAL_SRC)/stm32h7xx_hal_uart_ex.c \
          $(HAL_SRC)/stm32h7xx_hal_tim.c \
          $(HAL_SRC)/stm32h7xx_hal_tim_ex.c

SYS_C   = $(CMSIS_D)/Source/Templates/system_stm32h7xx.c

ASM_SRC = $(CMSIS_D)/Source/Templates/gcc/startup_stm32h750xx.s

# ── Object files ─────────────────────────────────────────────────────────────
OBJS    = $(patsubst %.c,  $(BUILD)/%.o, $(APP_SRC) $(HAL_C) $(SYS_C)) \
          $(patsubst %.s,  $(BUILD)/%.o, $(ASM_SRC))

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).bin
	$(SIZE) $<

$(BUILD)/$(TARGET).elf: $(OBJS)
	$(CC) $(LDFLAGS) $^ -o $@

$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: %.s
	@mkdir -p $(dir $@)
	$(CC) $(CPU) -c $< -o $@

flash: $(BUILD)/$(TARGET).bin
	st-flash --reset write $< 0x08000000

clean:
	rm -rf $(BUILD)

.PHONY: all flash clean
