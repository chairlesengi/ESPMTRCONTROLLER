# ESP Motor Controller: implementation and debugging handoff

## Scope

This repository contains the ESP32-S3 QT Py host/controller firmware. The
motor/STM32 driver firmware is maintained separately.

The shared protocol specification is `src/can_protocol.h`. Both projects must
use the same copy/version of that file.

## Hardware and libraries

- Board: Adafruit QT Py ESP32-S3 N4R2
- Framework: Arduino via PlatformIO
- CAN: SimpleCANio 1.0.0, classic CAN 2.0B at 1 Mbit/s
- OLED: Adafruit SSD1306 at I2C address `0x3C`, currently configured 128x64
- Encoder: Ai Esp32 Rotary Encoder 1.7.0
- Controlled motor node: node 1

Pins from `src/Pins.h`:

| Function | GPIO |
| --- | ---: |
| OLED SDA (`Wire1`) | 41 |
| OLED SCL (`Wire1`) | 40 |
| CAN TX | 6 |
| CAN RX | 7 |
| Separate safety button | A0 / 18 |
| Encoder CLK | 36 |
| Encoder DT | 37 |
| Encoder switch | 35 |

## Controller functionality implemented

`src/main.cpp` now provides:

- OLED menu and live motor state/position/velocity display.
- Menu commands: Move, Enable, Stop, Disable, Home negative, Home positive,
  Zero, Clear fault, and broadcast E-stop.
- Move editor for target position and velocity limit.
- Gentle encoder acceleration in the target-angle editor, with acceleration
  disabled for menu navigation and velocity editing.
- Encoder button for selection/editing.
- Separate safety button:
  - debounced press immediately sends controlled STOP;
  - hold for 800 ms sends an unacknowledged broadcast E-stop.
- Non-blocking input handling so CAN polling and the safety button are not
  delayed by the encoder library's blocking click helper.
- Incoming DLC validation and parsing for ACK, STATE, and FAULT frames.
- One outstanding sequenced command at a time.
- Exact-payload retries using the same sequence number, allowing the driver to
  classify retries as duplicates without re-executing commands such as ZERO.
- Initial transmission plus up to three retries, 150 ms apart.
- ACK refusal reason decoding.
- State link-stale indication after 500 ms without a valid STATE frame.
- Persistent comparison of the last confirmed sequence with cyclic STATE.
- Independent observation of a matching STATE sequence even before an ACK,
  while still requiring a fresh post-ACK echo for command completion.
- TWAI controller state/error counters on startup, enqueue failure and command
  timeout, plus automatic transport restart after bus-off/stopped state.
- MOVE velocity defaults to protocol value zero (use the actuator's configured
  limit); the old 90 deg/s default exceeded the current driver's ~28.6 deg/s
  output limit and was always refused as out of range.
- An I2C scan and immediate OLED framebuffer transfer before CAN startup.

The project builds successfully with `pio run`.

## SimpleCANio 1.0.0 problems patched locally

`patch_simplecanio.py` runs as a PlatformIO pre-build script and corrects two
issues in the installed ESP32 TWAI backend:

1. The backend tests the nonzero enum constant `CanMode::CAN_LOOPBACK` instead
   of the instance member `mode`. Without the patch it always initializes TWAI
   in `TWAI_MODE_NO_ACK`, even for a normal CAN bus.
2. `ESP_TWAI_CAN::begin()` returns `CAN_OK` directly as a `bool`. `CAN_OK` is
   zero, so a successful start was reported as `false`. This produced the
   misleading `CAN init failed` message and caused the controller application
   to block outgoing commands even though STATE frames were being received.

The patch now selects normal TWAI mode and converts the start result with
`== CAN_OK`. It normalizes both pristine and previously corrupted expressions,
is safe to run repeatedly, and fails the build if the upstream source shape no
longer matches. The previous non-idempotent replacement appended another
`mode ==` on every build and alternated generated firmware between NORMAL and
NO_ACK mode.

## Problems observed on hardware

1. The OLED was initially blank. A full unplug/replug made it work. The current
   firmware explicitly probes `0x3C`, prints an I2C scan to Serial, and sends an
   `OLED OK` framebuffer before initializing CAN.
2. The display initially said `CAN init failed` while the displayed velocity
   was changing. This proved STATE reception was working and led to the
   SimpleCANio inverted-boolean fix above.
3. Fault `0xA0` was observed, followed by `0x80`:
   - `0x20`: communications fault;
   - `0x80`: gate-driver `nFAULT` asserted.
   - `0xA0` is both bits together.
4. ENABLE originally timed out because the STM32 control ISR ran at 10 kHz and
   starved its CAN main loop once full FOC was active. The driver now runs the
   measured ~97 us enabled ISR at 2 kHz, leaving a 500 us period. Hardware
   validation completed with zero ISR overruns and `ENABLE confirmed`.

## Controller-side ACK/echo diagnostic

The controller now records a matching sequence independently as
`pending.echoObserved`, so OLED `E:Y` can reveal that the driver acted even if
the application ACK was lost. It separately records a post-ACK echo before
declaring the command confirmed; this retains protection against an old cyclic
frame with a wrapped sequence number.

On timeout, Serial also reports ACK, any matching echo, post-ACK echo, raw last
STATE sequence, STATE age, TWAI state, TEC/REC, queue depths and all relevant
ESP-IDF error counters.

## Expected CAN traffic for MOVE sequence 8, node 1

Identifier layout is `(command << 5) | node`.

### Host to driver: SET_POSITION

- Standard CAN ID: `0x1C1`
- Command: `0x0E`
- Node: `1`
- DLC: `7`
- Payload:
  - byte 0: sequence, expected `0x08`;
  - bytes 1..4: signed int32 target position in centi-degrees, little-endian;
  - bytes 5..6: unsigned uint16 velocity limit in deci-degrees/second,
    little-endian; zero means use the driver's default.

### Driver to host: ACK

- Standard CAN ID: `0x241`
- Command: `0x12`
- Node: `1`
- DLC: `3`
- Successful payload: `08 0E 00`
- Duplicate-retry payload: `08 0E 01`
- If the existing `0x80` fault is still active, the expected refusal is
  `08 0E 03` (`CANP_ACK_FAULTED`), not silence.

### Driver to host: cyclic STATE

- Standard CAN ID: `0x301`
- Command: `0x18`
- Node: `1`
- DLC: `8`
- Byte 7 should become `0x08` when sequence 8 has been acted on.

The protocol says `last_seq` is the last sequence the driver **acted on**. For
an accepted move, update it when the move is accepted/started, not only after
the motor reaches the target. Otherwise any move lasting more than the host's
retry window will appear to time out.

## ACK and retry semantics that the driver should implement

- Every host command carrying a sequence byte must receive an immediate ACK,
  including refused commands.
- ACK must echo both the sequence and original command.
- A repeated sequence must not execute the command again. It should return
  `CANP_ACK_DUPLICATE`.
- A refused command should return its precise result, such as FAULTED,
  NOT_HOMED, BAD_STATE, OUT_OF_RANGE, or BAD_LENGTH.
- A successfully acted-on command must update cyclic STATE byte 7.
- E-stop is the only host command here with no sequence and no application
  ACK; it uses node 0/broadcast and DLC 0.

## Most useful next debugging steps

1. Capture the bus during a MOVE with a CAN analyzer and verify whether ID
   `0x1C1`, DLC 7 is physically transmitted.
2. If `0x1C1` is absent, inspect the ESP32/transceiver TX path and log the
   return from every `can.write()`, plus ESP TWAI TX/error counters.
3. If `0x1C1` is present, inspect the driver acceptance filters and command
   dispatch for command `0x0E`, node 1, and DLC 7.
4. Confirm that the driver sends an ACK even when it is faulted. A latched
   `0x80` fault should produce ACK result FAULTED rather than no response.
5. If an ACK is on the wire, verify its exact ID, node, DLC, sequence, command,
   and result against the expected ACK above.
6. Temporarily configure the controller to accept all CAN frames and log every
   received standard ID and payload. This will reveal ACK frames sent with the
   wrong ID/node/layout that the current parser ignores.
7. Change controller echo bookkeeping so STATE byte 7 is recorded regardless
   of whether ACK has arrived. Display the raw `last_seq` during a pending
   command.
8. Compare the protocol header in both repositories byte-for-byte. Divergent
   command constants or payload layouts are a likely integration failure.
9. Test a simple sequenced command such as ENABLE or CLEAR_FAULT. If all
   sequenced commands lack ACKs, investigate the general TX/ACK path. If only
   MOVE lacks an ACK, focus on the driver's SET_POSITION handler and DLC check.
10. Decide whether production confirmation requires both ACK and STATE echo or
    permits either mechanism. The current host requires both. The protocol
    describes both as available and says they may be used independently or
    together, so this policy should be made explicit across both codebases.

## Current controller files of interest

- `src/main.cpp`: UI, commands, CAN parsing, ACK/echo/retry state machine.
- `src/can_protocol.h`: shared protocol definition and packing helpers.
- `src/Pins.h`: hardware pin assignments.
- `platformio.ini`: board, dependencies, upload configuration, and patch script
  registration.
- `patch_simplecanio.py`: guarded fixes for the installed SimpleCANio ESP32
  backend.
