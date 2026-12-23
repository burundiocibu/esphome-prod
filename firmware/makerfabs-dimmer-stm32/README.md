# Makerfabs AC dimmer: STM32 firmware

Firmware for the STM32G030F6 on the Makerfabs "AC Dimmer for Home Assistant". It drives the relay and triac, and takes
`AT D<percent>` commands from the ESP32 (`promenade-dimmer.yaml`, `components/arduino_dimmer`).

`src/main.cpp` is a rewrite of Makerfabs' sketch (commit `434781a`) that times the triac with TIM14 instead of waiting
inside the zero-cross interrupt. Commands, replies and pins are unchanged. Upstream has no licence file.

## Build

    source ~/git/esphome/venv/bin/activate
    cd firmware/makerfabs-dimmer-stm32
    pio run

Output goes to `.pio/build/dimmer/firmware.{bin,elf}`. Toolchains are installed in `~/.platformio`.
`boards/genericSTM32G030F6.json` is ours, because PlatformIO has no definition for this chip.

## Connect the ST-Link

**Unplug mains first, and keep it unplugged whenever the ST-Link or USB is connected.**

| J2 pin | Signal | ST-Link |
|---|---|---|
| 1 | NRST | RST |
| 2 | 3V3 | leave a clone's 3.3V output unconnected |
| 3 | SWCLK | SWCLK |
| 4 | SWDIO | SWDIO |
| 5 | GND | GND |

Power the board from its USB-C port. Pin order is from the schematic; check it against the board.
A genuine ST-Link needs J2 pin 2 on its voltage sense input (VAPP/VTref).

## Back up the factory firmware (do this before the first flash)

Done on 2026-12-23 for the promenade dimmer: two matching reads, no read protection.
`original/factory.bin` SHA-256: `681b78fec8ef6cf96b75ce3bee54f82d347acbe69348d453e1032c94f34525b5`

This only reads the chip:

    pio pkg exec -p platformio/tool-openocd -- openocd -f interface/stlink.cfg -f target/stm32g0x.cfg \
      -c "init; reset halt; dump_image original/factory.bin 0x08000000 0x8000; reset run; shutdown"

Run it twice to different files and compare them. If the read fails, the chip may be read-protected: stop there, since
removing the protection erases the firmware. Dumps in `original/` are gitignored.

The factory firmware predates Makerfabs' "fix 60hz error" commit: its zero-cross interrupt busy-waits `100 * dim` us.
At `AT D0` that is 9000 us, longer than a 60 Hz half-cycle (8333 us), so the main loop never gets to run again.

## Flash

    pio run -t upload

Flashed to the promenade dimmer on 2026-12-23 and working on mains.

## Restore the factory firmware

Not yet tried on hardware.

    pio pkg exec -p platformio/tool-openocd -- openocd -f interface/stlink.cfg -f target/stm32g0x.cfg \
      -c "program original/factory.bin 0x08000000 verify reset exit"
