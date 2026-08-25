# AirspeedAdded

This snapshot extends the flight logger and automatic runway-heading controller with filtered pitot/airspeed measurement.

- Main sketch: `AirspeedAdded.ino`
- SWA enables automatic yaw steering and captures target heading.
- Knobs adjust yaw Kp and Kd.
- Elevator, aileron, and throttle remain manually controlled.
- Airspeed is logged for evaluation but does not command the aircraft in this version.

## Hardware/software context

- Teensy 4.1 using Arduino C++
- BNO055 IMU and FlySky iBus receiver
- Servo/ESC output and microSD logging
- Open the main `.ino` file that matches the folder name; Arduino will load the other tabs in the same folder

> This is a historical development snapshot preserved as supplied. Bench-check pin assignments, control directions, limits, failsafes, and propeller safety before running it on hardware.
