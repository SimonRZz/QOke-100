# Needs the Microchip ATtiny device pack (avr-gcc 7.3 has no ATtiny1614):
#   DFP=<dir with include/ and gcc/dev/> make
DFP ?= $(HOME)/.local/share/atpack/attiny_dfp
PORT ?= /dev/ttyUSB0
CFLAGS = -mmcu=attiny1614 -B $(DFP)/gcc/dev/attiny1614 -I $(DFP)/include -Os -Wall -Wextra

doubler.hex: doubler.c
	avr-gcc $(CFLAGS) doubler.c -o doubler.elf
	avr-objcopy -O ihex -R .eeprom doubler.elf doubler.hex
	avr-size doubler.elf

flash: doubler.hex
	avrdude -c serialupdi -p t1614 -P $(PORT) -b 57600 -U flash:w:doubler.hex:i

clean:
	rm -f doubler.elf doubler.hex
