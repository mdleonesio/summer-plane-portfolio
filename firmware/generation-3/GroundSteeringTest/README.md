# GroundSteeringTest

This snapshot isolates runway ground steering so heading control can be tuned before flight testing.

- Main sketch: `GroundSteeringTest.ino`
- SWA enables automatic heading hold.
- Knob 1 adjusts yaw Kp.
- Knob 2 adjusts the steering output range.
- Pilot throttle is passed through with a configurable test cap.
- Test data is recorded to the microSD card.

## Hardware/software context

- Teensy 4.1 using Arduino C++
- BNO055 IMU and FlySky iBus receiver
- Servo/ESC output and microSD logging
- Open the main `.ino` file that matches the folder name; Arduino will load the other tabs in the same folder

> This is a historical development snapshot preserved as supplied. Bench-check pin assignments, control directions, limits, failsafes, and propeller safety before running it on hardware.
