# Makefile - Gigante de MDF (ATmega328P @ 16 MHz)
#
# Uso:
#   make                  compila (build/gigante.hex)
#   make size             mostra o uso de memoria
#   make flash            grava com avrdude (padrao: USBasp)
#   make fuses            grava os fuses para cristal externo de 16 MHz
#   make clean            apaga a pasta build
#
# Exemplos de programador:
#   make flash PROGRAMMER=usbasp
#   make flash PROGRAMMER=arduino PORT=COM3 BAUD=115200

MCU        = atmega328p
F_CPU      = 16000000UL
TARGET     = gigante

SRC        = src/main.c
BUILD      = build

PROGRAMMER ?= usbasp
PORT       ?= usb
BAUD       ?=

CC         = avr-gcc
OBJCOPY    = avr-objcopy
SIZE       = avr-size
AVRDUDE    = avrdude

CFLAGS  = -mmcu=$(MCU) -DF_CPU=$(F_CPU) -Os -std=gnu99 \
          -Wall -Wextra -ffunction-sections -fdata-sections
LDFLAGS = -mmcu=$(MCU) -Wl,--gc-sections

ifneq ($(BAUD),)
  BAUD_FLAG = -b $(BAUD)
endif
AVRDUDE_FLAGS = -p m328p -c $(PROGRAMMER) -P $(PORT) $(BAUD_FLAG)

.PHONY: all size flash fuses clean

all: $(BUILD)/$(TARGET).hex

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/$(TARGET).elf: $(SRC) | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) $(SRC) -o $@

$(BUILD)/$(TARGET).hex: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O ihex -R .eeprom $< $@

size: $(BUILD)/$(TARGET).elf
	$(SIZE) --format=avr --mcu=$(MCU) $< || $(SIZE) $<

flash: $(BUILD)/$(TARGET).hex
	$(AVRDUDE) $(AVRDUDE_FLAGS) -U flash:w:$<:i

# Cristal externo 16 MHz, sem divisao de clock, BOD em 2,7 V
fuses:
	$(AVRDUDE) $(AVRDUDE_FLAGS) -U lfuse:w:0xFF:m -U hfuse:w:0xD9:m -U efuse:w:0xFD:m

clean:
	rm -rf $(BUILD)
