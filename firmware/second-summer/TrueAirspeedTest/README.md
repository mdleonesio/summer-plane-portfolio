# TrueAirspeedTest

This was an early version of the airspeed-based elevator test with automatic yaw steering.

## Main details

- Main sketch: `TrueAirspeedTest.ino`
- SWA turns on the test.
- SWC selects nosewheel or rudder behavior for the yaw stick.
- The two knobs set the starting and full-command airspeeds.
- Uses fixed yaw gains of `Kp = 36` and `Kd = 4`.
- It is very similar to `AirspeedElevatorTest`, but this earlier version includes an extra serial-loop heartbeat.

## Setup

- Teensy 4.1 using Arduino C++.
- BNO055 IMU and FlySky iBus receiver.
- Servo and ESC outputs with microSD-card logging.
- Opening `TrueAirspeedTest.ino` in the Arduino IDE loads the other files in the folder as tabs.

> I keep this as an older test version. Before running it again, I need to check the pin assignments, control directions, limits, failsafes, and propeller safety.
