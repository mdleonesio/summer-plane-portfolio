# AutonomousPlane

This is the integrated autonomous mission snapshot built around a multi-file state machine.

- Main sketch: `AutonomousPlane.ino`
- Mission logic: `Mission.ino`
- Phases: `IDLE → GROUND_ROLL → ROTATE → CLIMB_CONTROL → LEVEL_OUT → CRUISE_CONTROL`
- Includes pitch, roll, and yaw feedback, throttle scheduling, manual fallback, and SD logging.
- This version uses timed/attitude mission transitions rather than the later airspeed-based takeoff logic.

## Hardware/software context

- Teensy 4.1 using Arduino C++
- BNO055 IMU and FlySky iBus receiver
- Servo/ESC output and microSD logging
- Open the main `.ino` file that matches the folder name; Arduino will load the other tabs in the same folder

> This is a historical development snapshot preserved as supplied. Bench-check pin assignments, control directions, limits, failsafes, and propeller safety before running it on hardware.
