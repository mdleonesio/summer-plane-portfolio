# GroundSteeringTest

I used this version to work on runway steering before attempting faster takeoff tests.

## Main details

- Main sketch: `GroundSteeringTest.ino`
- SWA turns on automatic heading hold.
- Knob 1 adjusts yaw `Kp`.
- Knob 2 adjusts the steering-output range.
- Pilot throttle passes through with a configurable test limit.
- Test data is saved to the microSD card.

## Setup

- Teensy 4.1 using Arduino C++.
- BNO055 IMU and FlySky iBus receiver.
- Servo and ESC outputs with microSD-card logging.
- Opening `GroundSteeringTest.ino` in the Arduino IDE loads the other files in the folder as tabs.

> I keep this as an older test version. Before running it again, I need to check the pin assignments, control directions, limits, failsafes, and propeller safety.
