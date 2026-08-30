# Second Summer — Airspeed and Takeoff Testing

## Summer 2026

![Summer 2026 test plane](../media/second-summer/10-complete-aircraft-three-quarter.jpg)

## What I changed

For the second summer, I used what I had learned from both earlier planes:

- The large airframe parts stayed lightweight.
- 3D printing was limited to smaller parts and mounts.
- Printed parts were used in the nose gear where accurate shapes and alignment were useful.
- More attention was given to component placement and center of gravity.
- The code was split into separate files instead of keeping everything in one program.
- Flight logs were used to understand what happened during each test.

## Test-plane measurements

| Measurement | Approximate value |
|---|---:|
| Weight | 2.2 lb |
| Wingspan | 40 in |
| Wing chord | 8.5 in |
| Wing area | 340 in² |
| Estimated stall speed | 22–23 mph |
| Expected takeoff speed | 27–30 mph |

The stall-speed estimate uses standard air density and a maximum lift coefficient near 1.3. During runway testing, the plane appeared to become light or start producing noticeable lift in the upper-20-mph range.

## Electronics and sensors

The plane included:

- Teensy 4.1 running the control code.
- BNO055 IMU for angle and rotation-rate measurements.
- Pitot tube and airspeed sensor.
- RC receiver and manual controls.
- Elevator, aileron, and rudder servos.
- Steerable nosewheel.
- ESC, motor, and battery.
- SD-card flight logging.
- Printed electronics mounts and nose-gear parts.

The airspeed system worked, but vibration and low-speed pressure noise sometimes caused bad samples, negative pressure values, and spikes. Enough valid readings remained to check whether the takeoff code was working correctly.

## Takeoff code

### Holding the starting heading

At the beginning of a takeoff test, the code saved the plane's heading and used it as the runway target. Heading error and yaw rate were used to move the nosewheel and rudder.

The tested settings were:

| Tests | YawKp | YawKd |
|---|---:|---:|
| Tests 1–3 | 26.25 | 3.11 |
| Tests 4–5 | About 28.35 | About 3.44 |
| Next starting point | 25 | 3 |

I chose 25 and 3 as the next starting point because they are slightly softer than both tested settings.

### Elevator based on airspeed

- Below 20 mph, the code did not add any automatic elevator.
- From 20 to 28 mph, the up-elevator command increased with airspeed.
- At or above 28 mph, the full takeoff elevator command was used.
- Negative offset values represented up-elevator.

Tests 1–3 used a maximum offset of −173 microseconds. Tests 4–5 used −200 microseconds.

## Five takeoff and taxi tests

| Test | Highest valid airspeed | Elevator behavior | What happened |
|---|---:|---|---|
| 1 | About 21 mph | Only small offsets above 20 mph | Heading error grew to about 14 degrees; no takeoff |
| 2 | About 20 mph | Small offsets only; never reached the full command | Heading drifted about 10–11 degrees and then moved back across the target |
| 3 | About 32.6 mph | Reached the full −173 microsecond command | Large heading error, commands reached their limits, and roll reached about 40 degrees or more |
| 4 | About 27.4 mph | Reached about −185 of the −200 microsecond command | Strong yaw swing and overcorrection; no clean takeoff |
| 5 | About 34–35 mph | Reached the full −200 microsecond command | Brief liftoff followed by a severe yaw, roll, and pitch upset |

See [Takeoff testing and results](testing-and-results.md) for the full notes.

## What the tests showed

The elevator schedule behaved the way I wrote it. It stayed at zero below 20 mph, increased through the planned airspeed range, and reached the full command at about 28 mph.

The main problem was the change from ground steering to flight:

- The nosewheel became less useful as weight came off the wheels.
- Rudder response changed as airspeed increased.
- Roll had to be controlled during liftoff.
- A yaw error could quickly turn into a large bank angle.
- The takeoff code did not yet have enough aileron correction.
- Large heading errors caused the nosewheel and rudder commands to reach their limits.

## What I want the takeoff code to do next

The next version should:

1. Save the starting runway heading.
2. Save the starting level-roll angle.
3. Use the nosewheel and rudder together to hold heading.
4. Use the ailerons to keep the wings level.
5. Control pitch after rotation instead of only holding a fixed elevator command.
6. Gradually shift from nosewheel steering to rudder and aileron control as the plane leaves the ground.
7. Ignore or safely handle bad airspeed readings.

## Current rebuild

After these tests, I built another airframe. It keeps the lightweight approach but uses hollow carbon-fiber tubes as wing spars and a more complex printed middle section.

The major parts bolt together, so I do not need hot glue to assemble the plane. The airframe is complete and photographed, but I still need to record its weight and center of gravity and begin ground testing.\n\nThe new airframe is documented in the [current-build notes](current-build.md) and [photo gallery](../media/current-build).

I also want to document each major part with:

- Important dimensions.
- Weight.
- Installed location.
- Orientation.
- Local center of gravity when useful.
- Wiring or connector information.
- A SolidWorks screenshot or photograph.

## Files from the second summer

The [second-summer photo gallery](../media/second-summer) shows the airframe, pitot and airspeed assembly, electronics, control linkages, landing gear, and component layout.

The original [second-summer Arduino programs](../firmware/second-summer) are kept in the order they were developed. I still want to add the complete flight logs, CAD files, and more detailed component notes.
