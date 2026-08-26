# SteeringConstants

I used this ground-test version to choose practical yaw-controller settings.

## Main details

- Main sketch: `SteeringConstants.ino`
- The two knobs preview yaw `Kp` and `Kd`; the values are saved when the test starts.
- The default gains are `Kp = 25` and `Kd = 3`.
- Nosewheel heading hold is active during the test.
- A large yaw error can trigger and hold a throttle cut.
- Airspeed, controller calculations, commands, and abort information are saved to the SD card.

## Setup

- Teensy 4.1 using Arduino C++.
- BNO055 IMU and FlySky iBus receiver.
- Servo and ESC outputs with microSD-card logging.
- Opening `SteeringConstants.ino` in the Arduino IDE loads the other files in the folder as tabs.

> I keep this as an older test version. Before running it again, I need to check the pin assignments, control directions, limits, failsafes, and propeller safety.
