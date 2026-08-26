# AirspeedAdded

I used this version to add filtered pitot and airspeed readings to the flight logger and automatic runway-heading control.

## Main details

- Main sketch: `AirspeedAdded.ino`
- SWA saves the target heading and turns on automatic yaw steering.
- The two knobs adjust yaw `Kp` and `Kd`.
- Elevator, aileron, and throttle stay under manual control.
- Airspeed is saved to the SD card but does not control the plane in this version.

## Setup

- Teensy 4.1 using Arduino C++.
- BNO055 IMU and FlySky iBus receiver.
- Servo and ESC outputs with microSD-card logging.
- Opening `AirspeedAdded.ino` in the Arduino IDE loads the other files in the folder as tabs.

> I keep this as an older test version. Before running it again, I need to check the pin assignments, control directions, limits, failsafes, and propeller safety.
