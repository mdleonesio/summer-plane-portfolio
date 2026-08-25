# TakeoffTest

This is the staged takeoff-assist snapshot.

- Main sketch: `TakeoffTest.ino`
- States: `MANUAL → GROUND_ROLL → ROTATION → CLIMB_HOLD → COMPLETE`, with an `ABORT` state.
- Uses hard-coded yaw gains Kp = 25 and Kd = 3.
- Captures yaw and roll references, applies yaw and aileron stabilization, and schedules elevator from airspeed.
- Knobs preview rotation airspeed and maximum elevator offset; SWB saves those settings.
- Includes pilot override, attitude-based rotation permission, attitude abort thresholds, and controlled throttle reduction.
- Logs state, IMU data, airspeed validity, controller terms, saved settings, actuator outputs, and abort reason.

## Hardware/software context

- Teensy 4.1 using Arduino C++
- BNO055 IMU and FlySky iBus receiver
- Servo/ESC output and microSD logging
- Open the main `.ino` file that matches the folder name; Arduino will load the other tabs in the same folder

> This is a historical development snapshot preserved as supplied. Bench-check pin assignments, control directions, limits, failsafes, and propeller safety before running it on hardware.
