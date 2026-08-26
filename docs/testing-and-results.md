# Takeoff Testing and Results

## How I test

I work through the plane one part at a time so that mechanical, electrical, sensor, and code problems are easier to separate before attempting a complete autonomous flight.

The general order is:

1. SolidWorks, aerodynamic estimates, and weight and center-of-gravity calculations.
2. Software tests or offline checks.
3. Hardware-in-the-loop and bench testing.
4. Sensor, receiver, servo, and failsafe checks.
5. Low-speed taxi testing.
6. Higher-speed runway testing.
7. Rotation testing.
8. Controlled flight testing.

The first-summer plane reached the point of short takeoff attempts. The winter build was checked as a construction experiment and was not flown. The second-summer plane reached repeated high-speed taxi and takeoff tests.

## First-summer testing

The first plane demonstrated:

- Communication with the RC receiver.
- Manual servo and throttle control.
- BNO055 angle measurements.
- Movement through the automatic takeoff and flight states.
- Timed throttle and elevator ramps.
- Pitch and yaw correction.
- SD-card flight logging.
- Liftoff and short periods in the air.

The flight attempts also showed that the plane was too heavy, had an aft center of gravity, and was too mechanically inconsistent to be a dependable aircraft for developing the controls.

An original flight-data sample is available at [data/sample.csv](../data/sample.csv).

## Second-summer flight logs

The logs recorded:

- Time and active test mode.
- Roll, pitch, and yaw.
- Rotation rates.
- Target yaw and yaw error.
- Proportional-derivative gains.
- Calculated yaw correction.
- Nosewheel and rudder outputs.
- Throttle command.
- Airspeed and whether the reading was valid.
- Raw or filtered pressure readings.
- Elevator-schedule settings.
- Applied elevator offset.

## Takeoff-test settings

| Tests | YawKp | YawKd | Elevator start | Full-command airspeed | Maximum offset |
|---|---:|---:|---:|---:|---:|
| 1–3 | 26.25 | 3.11 | 20 mph | 28 mph | −173 microseconds |
| 4–5 | About 28.35 | About 3.44 | 20 mph | 28 mph | −200 microseconds |

## Test 1

- Target yaw was about 78.44 degrees.
- Throttle increased from idle to about 1490 microseconds.
- Airspeed stayed mostly around 11–21 mph.
- Elevator offset stayed at zero for most of the run and only reached small values near −32 microseconds.
- Heading error grew to about 14 degrees and the calculated correction became very large.
- A late spike in the angle rates looked like a bump or other ground disturbance.
- The plane did not take off.

## Test 2

- Target yaw was about 121.19 degrees.
- Peak throttle was about 1638 microseconds.
- Airspeed stayed mostly around 11–20 mph.
- Small elevator offsets appeared when valid airspeed barely passed 20 mph.
- Yaw moved toward about 110–111 degrees, creating about 10–11 degrees of error.
- The heading later moved back across the target.
- The plane did not complete a takeoff.

## Test 3

- Target yaw was about 306.69 degrees.
- Peak throttle was about 1639 microseconds.
- Valid airspeed briefly reached about 32.6 mph.
- The elevator schedule reached the full −173 microsecond command.
- Late yaw error grew to about 25 degrees.
- The nosewheel and rudder commands approached or reached their limits.
- Pitch moved into double-digit values and roll reached about 40 degrees or more.
- The run ended in a large disturbance or partial-liftoff upset instead of a controlled takeoff.

## Test 4

- Target yaw was about 307.06 degrees.
- Peak throttle was about 1527 microseconds.
- Valid airspeed commonly stayed around 14–20 mph and peaked near 27.4 mph.
- Elevator offset reached about −185 microseconds.
- Yaw first moved to about 323 degrees and then swung back after a large correction.
- The plane did not complete a clean takeoff.

## Test 5

- Target yaw was about 315.12 degrees.
- Throttle eventually reached about 1735 microseconds.
- Valid airspeed reached about 34–35 mph.
- The elevator schedule reached the full −200 microsecond command.
- Heading hold worked well at lower speed.
- At higher speed, yaw moved into about the 320–326 degree range.
- During the apparent liftoff, pitch rose to about 15 degrees and roll passed about 25 degrees.
- The plane then lost control: pitch fell toward about −50 degrees, yaw moved far away from the runway heading, and the calculated correction became larger than the controls could provide.
- The nosewheel and rudder commands reached their limits, and the plane crashed.

## What worked

- The IMU, receiver, servos, ESC, and SD card worked together.
- The code saved the starting runway heading and calculated heading error.
- The elevator command changed with airspeed as planned.
- The full elevator command was reached at the planned 28 mph point.
- The flight logs had enough information to separate lower-speed steering from the higher-speed loss of control.

## What still needs work

- Directional control gets worse as throttle and airspeed increase.
- Nosewheel steering does not yet transition smoothly to rudder control.
- Aileron correction is not active or strong enough during the most important part of takeoff.
- Large errors cause the steering commands to reach their limits.
- Airspeed data sometimes contains bad samples and pressure spikes caused by vibration.
- The −200 microsecond elevator command may be too sudden while the yaw and roll problems are still unresolved.

## Where I am now

The plane can accelerate to takeoff speed and command the elevator movement needed for rotation. The next goal is to make the ground-to-air transition controllable by checking each of these items:

- Mechanical alignment and center of gravity.
- Correct control direction and reasonable command limits.
- Softer starting yaw gains.
- Nosewheel and rudder working together.
- Active aileron correction to keep the wings level.
- Controlled pitch after rotation.
- Safe handling of bad airspeed readings.

I want to test these changes individually at lower risk before attempting another full takeoff.
