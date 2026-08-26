# FlightLoggerAutoSteer

I used this version to combine manual flight controls, switch-enabled yaw steering, and SD-card flight logging.

## Main details

- Main sketch: `FlightLoggerAutoSteer.ino`
- SWA saves the target yaw and turns on automatic steering.
- SWD turns on SD-card logging.
- The two knobs adjust yaw `Kp` and `Kd`.
- Elevator, aileron, and throttle stay under direct pilot control.

## Setup

- Teensy 4.1 using Arduino C++.
- BNO055 IMU and FlySky iBus receiver.
- Servo and ESC outputs with microSD-card logging.
- Opening `FlightLoggerAutoSteer.ino` in the Arduino IDE loads the other files in the folder as tabs.

> I keep this as an older test version. Before running it again, I need to check the pin assignments, control directions, limits, failsafes, and propeller safety.
