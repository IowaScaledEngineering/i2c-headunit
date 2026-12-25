# I2C-HEADUNIT

Qwiic-compatible I2C head unit from [Iowa Scaled Engineering](https://www.iascaled.com/), providing a 4x20 HD44780 character LCD controller with pushbutton and GPIO input reporting over I2C (designed for use with projects such as [`ckt-defect`](https://github.com/IowaScaledEngineering/ckt-defect)).

## Overview

- **Microcontroller:** ATtiny88 (8 MHz)
- **Display:** 4x20 HD44780-compatible character LCD with PWM backlight control
- **Interface:** I2C (default address `0x72`), implementing a subset of the SparkFun OpenLCD command set
- **Inputs:** 4 debounced pushbuttons (with short-press and 3-second long-press reporting) and 6 debounced GPIO inputs readable over I2C

## Repository Structure

```text
.
├── kicad/      # KiCad schematic and PCB layout files
├── pg/         # Production Gerber releases, drill files, and schematic PDFs
└── src/        # AVR firmware source code and Makefile
```

## Hardware (`kicad/` & `pg/`)

All hardware designs are created in KiCad, with released fabrication packages (Gerbers, drill files, and schematic PDFs) stored in `pg/` (`v1.0`, `v1.1`).

## Software (`src/`)

### Building and Uploading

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

Like all public Iowa Scaled Engineering designs, this project is both open-source hardware and open-source software:

- **Hardware** (`kicad/`, `pg/`): Licensed under the [Creative Commons Attribution-ShareAlike 3.0 Unported License (CC BY-SA 3.0)](https://creativecommons.org/licenses/by-sa/3.0/).
- **Software** (`src/`): Licensed under the [GNU General Public License v3.0 (GPL-3.0)](https://www.gnu.org/licenses/gpl-3.0.html).

See [LICENSE](LICENSE) for full license details.
