# Generation 3 firmware — Summer 2026

These are the original Arduino development snapshots for the current hybrid aircraft. Each folder is a self-contained Arduino sketch and keeps its matching `.ino` and `.h` files together.

| Snapshot | Date in supplied files | Purpose |
|---|---|---|
| [AutonomousPlane](AutonomousPlane) | May 26, 2026 | Integrated timed mission state machine |
| [GroundSteeringTest](GroundSteeringTest) | May 30, 2026 | Ground yaw-hold and steering-range tuning |
| [FlightLoggerAutoSteer](FlightLoggerAutoSteer) | May 30, 2026 | Manual flight controls with automatic yaw steering and SD logging |
| [AirspeedAdded](AirspeedAdded) | June 1, 2026 | Added filtered pitot/airspeed measurement to the logger |
| [TrueAirspeedTest](TrueAirspeedTest) | June 2, 2026 | Early airspeed-based elevator and auto-steering test |
| [AirspeedElevatorTest](AirspeedElevatorTest) | June 2, 2026 | Refined airspeed/elevator test snapshot |
| [TakeoffTest](TakeoffTest) | June 4, 2026 | Staged takeoff assist with yaw/roll control and abort logic |
| [SteeringConstants](SteeringConstants) | June 24, 2026 | Field tuning of yaw gains with a yaw-error throttle cut |

The dates above come from the supplied ZIP and provide an approximate development sequence. The empty `New folder` from the ZIP was not added.

## Important

The files are preserved as project history, not presented as flight-ready software. The repository does not currently include automated Arduino compilation, and the code was not altered during import.
