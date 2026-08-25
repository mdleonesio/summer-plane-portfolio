# AirspeedElevatorTest

This snapshot tests an elevator command scheduled by measured airspeed while automatic yaw steering is active.

- Main sketch: `AirspeedElevatorTest.ino`
- SWA enables the test and captures the steering target.
- SWC selects nosewheel or rudder yaw-stick behavior.
- The two knobs set the start and full-command airspeeds.
- Automatic steering uses fixed yaw gains of Kp = 36 and Kd = 4.
- The maximum airspeed-based up-elevator offset is −200 microseconds.

## Hardware/software context

- Teensy 4.1 using Arduino C++
- BNO055 IMU and FlySky iBus receiver
- Servo/ESC output and microSD logging
- Open the main `.ino` file that matches the folder name; Arduino will load the other tabs in the same folder

> This is a historical development snapshot preserved as supplied. Bench-check pin assignments, control directions, limits, failsafes, and propeller safety before running it on hardware.
