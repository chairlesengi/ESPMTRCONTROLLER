# ESP Motor Controller

Controller firmware for an Adafruit QT Py ESP32-S3 that commands the matching
STM32 motor-driver board over 1 Mbit/s classic CAN.

## Features

- SSD1306 menu and live position, velocity, state, and fault display
- Rotary-encoder target/velocity editors with gentle angle acceleration
- Enable, stop, disable, zero, home, clear-fault, move, and E-stop commands
- Sequenced ACK plus cyclic-state confirmation with safe retries
- TWAI health diagnostics and automatic recovery from stopped/bus-off states
- Guarded build-time fixes for SimpleCANio 1.0.0's ESP32 TWAI backend

## Hardware pins

| Function | GPIO |
| --- | ---: |
| OLED SDA (`Wire1`) | 41 |
| OLED SCL (`Wire1`) | 40 |
| CAN TX | 6 |
| CAN RX | 7 |
| Safety button | 18 / A0 |
| Encoder CLK | 36 |
| Encoder DT | 37 |
| Encoder switch | 35 |

## Build and upload

Install PlatformIO, connect the QT Py over USB, then run:

```sh
pio run
pio run -t upload
```

The current board sometimes needs one hardware reset after upload. If the
motor driver reports communications fault `0x20` because the controller was
offline during flashing, use **Clear fault** once after CAN reconnects.

See [HANDOFF.md](HANDOFF.md) for protocol details and hardware diagnostics.
