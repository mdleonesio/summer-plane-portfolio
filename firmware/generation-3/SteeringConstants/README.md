# SteeringConstants

This later ground-test snapshot was used to select practical yaw-controller constants.

- Main sketch: `SteeringConstants.ino`
- Knobs preview yaw Kp and Kd; values are latched when the test is enabled.
- Default gains are Kp = 25 and Kd = 3.
- Nosewheel heading hold is active in the test mode.
- A large yaw error can latch a throttle cut.
- Airspeed, controller terms, commands, and abort information are logged.

## Hardware/software context

- Teensy 4.1 using Arduino C++
- BNO055 IMU and FlySky iBus receiver
- Servo/ESC output and microSD logging
- Open the main `.ino` file that matches the folder name; Arduino will load the other tabs in the same folder

> This is a historical development snapshot preserved as supplied. Bench-check pin assignments, control directions, limits, failsafes, and propeller safety before running it on hardware.
