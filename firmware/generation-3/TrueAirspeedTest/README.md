# TrueAirspeedTest

This is an early airspeed/elevator test snapshot with automatic yaw steering.

- Main sketch: `TrueAirspeedTest.ino`
- SWA enables the test.
- SWC selects nosewheel or rudder yaw-stick behavior.
- Knobs set the start and full-command airspeeds.
- Uses fixed yaw gains of Kp = 36 and Kd = 4.
- Functionally it closely matches `AirspeedElevatorTest`; this earlier entry-point includes an additional serial loop heartbeat.

## Hardware/software context

- Teensy 4.1 using Arduino C++
- BNO055 IMU and FlySky iBus receiver
- Servo/ESC output and microSD logging
- Open the main `.ino` file that matches the folder name; Arduino will load the other tabs in the same folder

> This is a historical development snapshot preserved as supplied. Bench-check pin assignments, control directions, limits, failsafes, and propeller safety before running it on hardware.
