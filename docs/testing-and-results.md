# Testing and Results

## Test philosophy

The project uses staged testing so mechanical, electrical, sensor, and controller problems can be separated before a complete autonomous-flight attempt.

The general progression is:

1. CAD, aerodynamic estimates, and mass/CG calculations.
2. Software-in-the-loop or offline control checks.
3. Hardware-in-the-loop and bench testing.
4. Sensor, receiver, servo, and failsafe checks.
5. Low-speed taxi testing.
6. Higher-speed runway testing.
7. Rotation testing.
8. Controlled flight testing.

Generation 1 completed this sequence through brief flight attempts. Generation 2 was evaluated as a manufacturing prototype and was not flown. Generation 3 has reached repeated high-speed takeoff testing.

## Generation 1

The first aircraft demonstrated:

- RC receiver communication.
- Manual servo and throttle control.
- BNO055 attitude sensing.
- Mission-state transitions.
- Timed throttle and elevator ramps.
- Pitch and yaw feedback control.
- SD-card telemetry.
- Liftoff and short airborne segments.

The flight attempts also showed that the aircraft was too heavy, aft-CG, and mechanically inconsistent to serve as a reliable control-development platform.

An original telemetry sample is available at [data/sample.csv](../data/sample.csv).

## Generation 3 telemetry

The current logs include:

- Time and active test mode.
- Roll, pitch, and yaw.
- Angular rates.
- Target yaw and yaw error.
- Proportional-derivative gains.
- Calculated yaw correction.
- Nosewheel and rudder outputs.
- Throttle command.
- Airspeed and validity.
- Raw or filtered pressure information.
- Elevator-schedule settings.
- Applied elevator offset.

## Takeoff-test configurations

| Tests | YawKp | YawKd | Elevator start | Full-schedule airspeed | Maximum offset |
|---|---:|---:|---:|---:|---:|
| 1–3 | 26.25 | 3.11 | 20 mph | 28 mph | −173 microseconds |
| 4–5 | Approximately 28.35 | Approximately 3.44 | 20 mph | 28 mph | −200 microseconds |

## Test 1

- Target yaw was approximately 78.44 degrees.
- Throttle increased from idle to approximately 1490 microseconds.
- Airspeed stayed mostly around 11–21 mph.
- Elevator offset remained zero for most of the run and reached only small values near −32 microseconds.
- Heading error grew to roughly 14 degrees and calculated correction became very large.
- A late attitude-rate spike appeared consistent with a bump or ground disturbance.
- No takeoff occurred.

## Test 2

- Target yaw was approximately 121.19 degrees.
- Peak throttle was approximately 1638 microseconds.
- Airspeed remained mostly around 11–20 mph.
- Small elevator offsets appeared when valid airspeed barely exceeded 20 mph.
- Yaw drifted toward approximately 110–111 degrees, producing roughly 10–11 degrees of error.
- The heading later oscillated back across the target.
- No sustained takeoff occurred.

## Test 3

- Target yaw was approximately 306.69 degrees.
- Peak throttle was approximately 1639 microseconds.
- Valid airspeed briefly reached approximately 32.6 mph.
- The elevator schedule reached its full −173 microsecond command.
- Late yaw error grew to approximately 25 degrees.
- Directional output approached or reached saturation.
- Pitch entered double-digit values and roll reached approximately 40 degrees or more.
- The run ended in a major disturbance or partial-liftoff upset rather than a controlled takeoff.

## Test 4

- Target yaw was approximately 307.06 degrees.
- Peak throttle was approximately 1527 microseconds.
- Valid airspeed commonly remained around 14–20 mph and peaked near 27.4 mph.
- Elevator offset reached approximately −185 microseconds.
- Yaw first moved to approximately 323 degrees, then swung back after a large correction.
- The aircraft did not complete a clean takeoff.

## Test 5

- Target yaw was approximately 315.12 degrees.
- Throttle eventually reached approximately 1735 microseconds.
- Valid airspeed reached approximately 34–35 mph.
- The elevator schedule reached the full −200 microsecond command.
- Low-speed heading hold was initially good.
- At higher speed, yaw moved into approximately the 320–326 degree range.
- During the apparent liftoff, pitch rose to approximately 15 degrees and roll exceeded approximately 25 degrees.
- The event then became a severe attitude departure: pitch fell toward approximately −50 degrees, yaw moved far from the runway target, and the calculated yaw correction exceeded the available actuator range.
- The directional output saturated and the aircraft crashed.

## Cross-test findings

### Confirmed functions

- IMU, receiver, servo, ESC, and SD-card integration.
- Runway-heading capture and yaw-error calculation.
- Airspeed-based elevator scheduling.
- Full elevator command at the intended 28 mph endpoint.
- Telemetry detailed enough to distinguish low-speed tracking from the high-speed upset.

### Remaining limitations

- Directional stability degrades with throttle and airspeed.
- Ground steering does not yet transition cleanly to aerodynamic steering.
- Aileron stabilization is not sufficient or not active during the critical transition.
- Large errors drive the directional command into saturation.
- Airspeed data contains vibration-related invalid samples and pressure spikes.
- The −200 microsecond rotation command may be too abrupt when combined with unresolved yaw and roll behavior.

## Current engineering conclusion

The project has moved beyond proving that the aircraft can accelerate and command rotation. The next milestone is a controlled ground-to-air transition with:

- Verified mechanical alignment and center of gravity.
- Bounded, direction-checked control outputs.
- Softer baseline yaw gains.
- Coordinated nosewheel and rudder authority.
- Active roll stabilization.
- Managed pitch after rotation.
- Robust airspeed validity handling.

Another full takeoff attempt should follow lower-risk validation of these individual changes.

