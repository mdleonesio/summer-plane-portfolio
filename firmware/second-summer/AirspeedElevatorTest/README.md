# AirspeedElevatorTest

I used this version to test an elevator command that changed with measured airspeed while automatic yaw steering was active.

## Main details

- Main sketch: `AirspeedElevatorTest.ino`
- SWA saves the steering target and turns on the test.
- SWC selects nosewheel or rudder behavior for the yaw stick.
- The two knobs set the starting and full-command airspeeds.
- Automatic steering uses fixed yaw gains of `Kp = 36` and `Kd = 4`.
- The largest airspeed-based up-elevator offset is −200 microseconds.

## Setup

- Teensy 4.1 using Arduino C++.
- BNO055 IMU and FlySky iBus receiver.
- Servo and ESC outputs with microSD-card logging.
- Opening `AirspeedElevatorTest.ino` in the Arduino IDE loads the other files in the folder as tabs.

> I keep this as an older test version. Before running it again, I need to check the pin assignments, control directions, limits, failsafes, and propeller safety.
