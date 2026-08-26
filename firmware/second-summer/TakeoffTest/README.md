# TakeoffTest

I used this version to combine the parts of the takeoff-assist code into one test program.

## Main details

- Main sketch: `TakeoffTest.ino`
- States: `MANUAL → GROUND_ROLL → ROTATION → CLIMB_HOLD → COMPLETE`, with an `ABORT` state.
- Uses yaw gains of `Kp = 25` and `Kd = 3`.
- Saves starting yaw and roll, corrects yaw and roll, and changes elevator with airspeed.
- The knobs preview rotation airspeed and the largest elevator offset; SWB saves those settings.
- Includes pilot override, angle checks before rotation, abort limits, and gradual throttle reduction during an abort.
- Saves the state, IMU data, airspeed status, controller calculations, settings, servo outputs, and abort reason.

## Setup

- Teensy 4.1 using Arduino C++.
- BNO055 IMU and FlySky iBus receiver.
- Servo and ESC outputs with microSD-card logging.
- Opening `TakeoffTest.ino` in the Arduino IDE loads the other files in the folder as tabs.

> I keep this as an older test version. Before running it again, I need to check the pin assignments, control directions, limits, failsafes, and propeller safety.
