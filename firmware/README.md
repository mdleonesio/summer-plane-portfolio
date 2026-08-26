# Code

I keep the Arduino code organized by the part of the project when I wrote it.

| Build | What is here | Location |
|---|---|---|
| First summer — 2025 | The original autonomous-flight program kept in one Arduino sketch | [src/main.ino](src/main.ino) |
| Winter build — 2025–2026 | No new flight-control code; I was focused on learning 3D printing | — |
| Second summer — 2026 | Separate Arduino programs for steering, airspeed, logging, takeoff testing, and the full automatic sequence | [second-summer](second-summer) |

## First-summer setup

| Part | Setup |
|---|---|
| Radio | FlySky FS-i6X and receiver |
| Board | Teensy 4.1 |
| IMU | Adafruit BNO055 |
| Receiver connection | IBusBM on `Serial1` |
| Flight-data file | microSD card writing to `log.csv` |

To open the first-summer program, use `firmware/src/main.ino` in the Arduino IDE, select the Teensy 4.1, and install the Servo, IBusBM, Adafruit Unified Sensor, Adafruit BNO055, and SD libraries.

The automatic sequence is:

`IDLE → THROTTLE_RAMP → ELEVATOR_RAMP → CLIMB_CONTROL → CRUISE_CONTROL`

Switching out of automatic mode returns the plane to manual control.
