# i2c-headunit

Qwiic-compatible I2C head unit from Iowa Scaled Engineering, providing a 4x20 HD44780 character LCD controller with pushbutton and GPIO input reporting over I2C.

## Overview

- **Microcontroller:** ATtiny88 (8 MHz)
- **Display:** 4x20 HD44780-compatible character LCD with PWM backlight control
- **Interface:** I2C (default address `0x72`), implementing a subset of the SparkFun OpenLCD command set
- **Inputs:** 4 debounced pushbuttons (with short-press and 3-second long-press reporting) and 6 debounced GPIO inputs readable over I2C

## Repository Structure

- `src/` — AVR firmware source code and `Makefile`
- `kicad/` — KiCad schematic and PCB layout files
- `pg/` — Production Gerber and schematic PDF releases

## Building the Firmware

Requires `avr-gcc`, `avr-libc`, and `avrdude`.

```bash
cd src
make hex
```

To program fuses and flash the microcontroller (adjust `PROGRAMMER_TYPE` in `src/Makefile` as needed):

```bash
make fuse
make flash
```

## Credits

Credit where due: much of the display command handling in `src/i2c-headunit.c` is directly borrowed from Nathan Seidle's [OpenLCD](https://github.com/sparkfun/OpenLCD) project for maximum compatibility. And per the beerware license, if you're ever down around Colorado Springs, or we're up around Boulder, you name the brewery and your beer of choice and it's on us.

Also includes Peter Fleury's HD44780U LCD library (`src/lcd.c`, `src/lcd.h`) and I2C slave code derived from Atmel's AVR311 application note (`src/i2c-rx.c`, `src/i2c-rx.h`).

## License

The firmware source code in this repository is licensed under the GNU General Public License v3.0 (or any later version). See [LICENSE](LICENSE) for the full text.
