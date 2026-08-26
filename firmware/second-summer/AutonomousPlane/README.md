# AutonomousPlane

This was my multi-file version of the full automatic flight sequence.

## Main details

- Main sketch: `AutonomousPlane.ino`
- Automatic sequence: `Mission.ino`
- States: `IDLE → GROUND_ROLL → ROTATE → CLIMB_CONTROL → LEVEL_OUT → CRUISE_CONTROL`.
- Includes pitch, roll, and yaw correction, throttle changes, manual fallback, and SD-card logging.
- This version changes states using time and aircraft angle rather than the later airspeed-based takeoff logic.

## Setup

- Teensy 4.1 using Arduino C++.
- BNO055 IMU and FlySky iBus receiver.
- Servo and ESC outputs with microSD-card logging.
- Opening `AutonomousPlane.ino` in the Arduino IDE loads the other files in the folder as tabs.

> I keep this as an older test version. Before running it again, I need to check the pin assignments, control directions, limits, failsafes, and propeller safety.
