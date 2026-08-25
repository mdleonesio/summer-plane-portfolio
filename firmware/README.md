# Firmware

This directory keeps the code organized by project generation.

| Generation | Code status | Location |
|---|---|---|
| Generation 1 — Summer 2025 | Original single-sketch autonomous-flight program | [src/main.ino](src/main.ino) |
| Generation 2 — Winter 2025–2026 | No flight-control code; this phase focused on learning 3D printing | — |
| Generation 3 — Summer 2026 | Separate Arduino test programs and the integrated aircraft program | [generation-3](generation-3) |

## Generation 1 hardware and build notes

Transmitter/receiver: **FlySky FS-i6X**  
Board: **Teensy 4.1**  
IMU: **Adafruit BNO055**  
RC input: **IBusBM** on `Serial1`  
Logging: **microSD card** to `log.csv`

Open `firmware/src/main.ino` in the Arduino IDE, select the Teensy 4.1, and install the Servo, IBusBM, Adafruit Unified Sensor, Adafruit BNO055, and SD libraries.

The mission state machine is:

`IDLE → THROTTLE_RAMP → ELEVATOR_RAMP → CLIMB_CONTROL → CRUISE_CONTROL`

Manual override is available by switching out of autonomous mode.
