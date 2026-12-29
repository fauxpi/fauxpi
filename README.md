# FauxPi

FauxPi is a Raspberry Pi hardware simulator application.

[![Get it from the Snap Store](https://snapcraft.io/static/images/badges/en/snap-store-black.svg)](https://snapcraft.io/fauxpi)

![FauxPi running Dazzle on a Raspberry Pi 3, with the board sheet open](screenshot.png)

![FauxPi running a Raspberry Pi Pico 2 with an LCD attached, showing its pins over time](screenshot-pico.png)

## Features

- **Supported Boards**:
  - Raspberry Pi 1 A+ and B+
  - Raspberry Pi 3 A+ and B+
  - Raspberry Pi 4 B and Raspberry Pi 400
  - Raspberry Pi Zero, Zero W, and Zero 2 W
  - Raspberry Pi Pico, Pico W, Pico 2 and Pico 2 W
- **VideoCore Graphics**: Efficiently simulates accelerated video: VideoCore IV on the earlier
  boards, and VideoCore VI on the Raspberry Pi 4 and 400.
- **Interactive Board Sheet**: Connect and disconnect connectors like a real piece of hardware.
- **Storage**: Manage multiple SD card images.
- **Networking & Audio**: Ethernet, Wi-Fi, Bluetooth and audio supported.
- **Pico Firmware**: Load UF2 files, as you would copy them to a real Pico, and keep several.
- **Pins Timeline**: Watch what each GPIO pin does over time, and drive the inputs yourself.
- **Serial and Bus Traffic**: See what goes over each UART, I2C and SPI bus.
- **Devices**: Add sensors and displays to a board's I2C and SPI buses, wired to its header, or
  Bluetooth devices in range of its radio, and see what each display shows.
