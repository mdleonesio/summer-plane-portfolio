# FlightLoggerAutoSteer

This snapshot combines full manual flight control with switch-enabled automatic yaw steering and SD-card telemetry.

- Main sketch: `FlightLoggerAutoSteer.ino`
- SWA captures target yaw and enables automatic steering.
- SWD enables logging.
- Knobs adjust yaw Kp and Kd.
- Elevator, aileron, and throttle remain under direct pilot control.

## Hardware/software context

- Teensy 4.1 using Arduino C++
- BNO055 IMU and FlySky iBus receiver
- Servo/ESC output and microSD logging
- Open the main `.ino` file that matches the folder name; Arduino will load the other tabs in the same folder

> This is a historical development snapshot preserved as supplied. Bench-check pin assignments, control directions, limits, failsafes, and propeller safety before running it on hardware.
