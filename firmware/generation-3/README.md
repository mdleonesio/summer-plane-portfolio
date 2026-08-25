# Generation 3 firmware — Summer 2026

The current aircraft used separate Arduino sketch folders for sensor checks, steering work, takeoff development, logging, and the integrated autonomous program.

| Folder | Intended role |
|---|---|
| [AirspeedAdded](AirspeedAdded) | Airspeed sensor added to the aircraft code |
| [AirspeedElevatorTest](AirspeedElevatorTest) | Airspeed-based elevator testing |
| [AutonomousPlane](AutonomousPlane) | Integrated autonomous-aircraft program |
| [FlightLoggerAutoSteer](FlightLoggerAutoSteer) | Flight logging with automatic steering |
| [GroundSteeringTest](GroundSteeringTest) | Nosewheel/ground-steering tests |
| [SteeringConstants](SteeringConstants) | Steering-gain or constant testing |
| [TakeoffTest](TakeoffTest) | Takeoff state and control testing |
| [TrueAirspeedTest](TrueAirspeedTest) | Airspeed-sensor validation |

These descriptions are based on the folder names and can be corrected after the code is added.

## Easiest way to provide the code

Zip the parent folder shown in your screenshot and upload that ZIP here. Keep each Arduino folder and all of its original `.ino` and `.h` files together. You do **not** need to copy and paste every file into chat.

The unidentified folder named `New folder` is intentionally not included. Add it only after its purpose is known.
