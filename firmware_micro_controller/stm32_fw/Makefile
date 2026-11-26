# Firmware da base do Micky (STM32F103C8T6).
#   make          -> build/micky_base.bin
#   make flash    -> grava com ST-Link (st-flash)
#   make test     -> testa a rampa (Src/movimento.c) no PC
# Dependencias (compilador xPack + HAL/USB da ST) em $(DEPS):
#   ver README.md desta pasta.
DEPS    ?= $(HOME)/micky_ws/stm32_toolchain
GCCDIR  ?= $(firstword $(wildcard $(DEPS)/xpack-arm-none-eabi-gcc-*/bin))
PREFIX   = $(if $(GCCDIR),$(GCCDIR)/,)arm-none-eabi-
CC       = $(PREFIX)gcc
OBJCOPY  = $(PREFIX)objcopy
SIZE     = $(PREFIX)size

TARGET = micky_base
BUILD  = build

HAL = $(DEPS)/stm32f1xx_hal_driver
USB = $(DEPS)/stm32-mw-usb-device

SRCS = $(wildcard Src/*.c) \
  $(addprefix $(HAL)/Src/stm32f1xx_, hal.c hal_adc.c hal_adc_ex.c hal_cortex.c hal_dma.c \
     hal_exti.c hal_flash.c hal_flash_ex.c hal_gpio.c hal_gpio_ex.c hal_pcd.c \
     hal_pcd_ex.c hal_pwr.c hal_rcc.c hal_rcc_ex.c hal_tim.c hal_tim_ex.c ll_usb.c) \
  $(USB)/Core/Src/usbd_core.c $(USB)/Core/Src/usbd_ctlreq.c $(USB)/Core/Src/usbd_ioreq.c \
  $(USB)/Class/CDC/Src/usbd_cdc.c
ASM = Src/startup_stm32f103xb.s

INC = -IInc -I$(HAL)/Inc -I$(DEPS)/cmsis_device_f1/Include \
      -I$(DEPS)/cmsis-core/CMSIS/Core/Include -I$(USB)/Core/Inc -I$(USB)/Class/CDC/Inc

MCU    = -mcpu=cortex-m3 -mthumb
CFLAGS = $(MCU) -DSTM32F103xB -DUSE_HAL_DRIVER $(INC) -Os -g -Wall \
         -ffunction-sections -fdata-sections -std=gnu11 -MMD -MP
LDFLAGS = $(MCU) -TSTM32F103C8_FLASH.ld --specs=nano.specs --specs=nosys.specs \
          -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map -lm

OBJS = $(addprefix $(BUILD)/, $(notdir $(SRCS:.c=.o)) $(notdir $(ASM:.s=.o)))
vpath %.c $(sort $(dir $(SRCS)))
vpath %.s Src

all: $(BUILD)/$(TARGET).bin

$(BUILD)/%.o: %.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@
$(BUILD)/%.o: %.s | $(BUILD)
	$(CC) $(MCU) -c $< -o $@
$(BUILD)/$(TARGET).elf: $(OBJS)
	$(CC) $(OBJS) $(LDFLAGS) -o $@
	$(SIZE) $@
$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@
$(BUILD):
	mkdir -p $@

flash: $(BUILD)/$(TARGET).bin
	st-flash --reset write $< 0x08000000

# Teste da rampa no PC (mesmo Src/movimento.c, compilado com o gcc do sistema)
test:
	mkdir -p $(BUILD)/host
	gcc -O2 -Wall -fPIC -shared -DMOV_HOST -IInc Src/movimento.c -lm -o $(BUILD)/host/libmovimento.so
	python3 test/test_movimento.py

# dependencias dos .h (geradas por -MMD): mudar um header recompila quem o inclui
-include $(OBJS:.o=.d)

clean:
	rm -rf $(BUILD)

.PHONY: all flash clean test
