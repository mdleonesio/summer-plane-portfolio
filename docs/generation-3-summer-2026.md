# Generation 3 — Hybrid Autopilot Test Platform

## Summer 2026–present

![Current hybrid autopilot aircraft](../media/generation-3-summer-2026/10-complete-aircraft-three-quarter.jpg)

## Design direction

Generation 3 applies the construction lessons from both earlier airplanes:

- Large airframe structures remain lightweight.
- 3D printing is limited to smaller components and mounts.
- The nose-gear system uses printed parts where controlled geometry is valuable.
- Component placement and center-of-gravity effects receive more attention.
- The firmware is separated into multiple files instead of one monolithic program.
- Testing is driven by logged sensor and controller data.

## Current aircraft

| Parameter | Approximate value |
|---|---:|
| Weight | 2.2 lb |
| Wingspan | 40 in |
| Wing chord | 8.5 in |
| Wing area | 340 in² |
| Estimated stall speed | 22–23 mph |
| Practical rotation region | 27–30 mph |

The stall-speed estimate assumes standard air density and a maximum lift coefficient near 1.3. Physical testing indicates that the aircraft becomes light or begins developing substantial lift in the upper-20-mph region.

## Hardware and sensing

The current system includes:

- Teensy-based flight control.
- IMU attitude and angular-rate sensing.
- Pitot/airspeed measurement.
- RC receiver and manual control.
- Elevator, aileron, and rudder servos.
- Steerable nosewheel.
- ESC and propulsion system.
- SD-card telemetry.
- Printed electronics mounts and nose-gear components.

The airspeed system works, but vibration and low-speed pressure noise can produce invalid samples, negative pressure values, and spikes. The valid measurements are still sufficient to evaluate the takeoff schedule.

## Current takeoff-control logic

### Runway-heading control

At the start of a takeoff test, the system captures the aircraft heading and treats it as the runway target. Heading error and yaw rate feed a proportional-derivative controller that commands the nosewheel and rudder.

Tested gain sets included:

| Tests | YawKp | YawKd |
|---|---:|---:|
| Early tests | 26.25 | 3.11 |
| Later tests | Approximately 28.35 | Approximately 3.44 |
| Next baseline | 25 | 3 |

The next baseline is intentionally slightly softer than either tested set.

### Airspeed-based elevator schedule

- Below 20 mph, no automatic elevator offset is commanded.
- From 20 to 28 mph, the up-elevator offset increases with airspeed.
- At or above 28 mph, the maximum rotation offset is commanded.
- Negative offset values represent up-elevator.

The earlier tests used a maximum offset of −173 microseconds. Later tests used −200 microseconds.

## Five takeoff/taxi tests

| Test | Peak valid airspeed | Elevator behavior | Directional/attitude result |
|---|---:|---|---|
| 1 | About 21 mph | Only small offsets above the 20 mph threshold | Heading error grew to roughly 14 degrees; no takeoff |
| 2 | About 20 mph | Small offsets only; never reached full command | Heading drifted roughly 10–11 degrees and oscillated back |
| 3 | About 32.6 mph | Reached the full −173 microsecond command | Large yaw divergence, output saturation, and roll near or above 40 degrees |
| 4 | About 27.4 mph | Reached approximately −185 of the −200 microsecond schedule | Strong yaw swing and overcorrection; no clean takeoff |
| 5 | About 34–35 mph | Reached the full −200 microsecond command | Brief liftoff followed by severe yaw, roll, and pitch departure |

See [Testing and results](testing-and-results.md) for more detail.

## Main finding

The elevator schedule consistently behaved as designed. The system commanded zero offset below the threshold, increased the rotation command through the scheduled airspeed range, and reached full command at approximately 28 mph.

The limiting problem is the transition from ground steering to airborne control:

- Nosewheel authority decreases as the aircraft becomes light.
- Rudder effectiveness changes with airspeed.
- Roll becomes a critical controlled variable.
- Yaw error can couple into a rapid bank.
- The current tested takeoff logic does not yet provide sufficient aileron stabilization.
- Large yaw errors drive the directional output into saturation.

## Next control-system direction

The planned takeoff-phase controller will:

1. Capture the initial runway heading.
2. Capture a level-roll reference.
3. Maintain heading with coordinated nosewheel and rudder control.
4. Add aileron stabilization to hold the wings level.
5. Manage pitch after rotation with an attitude target or controlled transition.
6. Blend ground and aerodynamic control authority as airspeed and wheel loading change.
7. Reject or safely handle invalid airspeed measurements.

## Rebuild and documentation

The next airframe will retain the proven electronics while improving build quality and documentation. Each major component should be recorded with:

- Key dimensions.
- Mass.
- Installed position.
- Orientation.
- Local center of gravity when useful.
- Wiring or connector information.
- SolidWorks screenshot or photograph.

The [Generation 3 photo gallery](../media/generation-3-summer-2026) documents the airframe, pitot/airspeed assembly, electronics bay, control linkages, landing gear, and component layout. The original [Generation 3 firmware snapshots](../firmware/generation-3) are also preserved in development order. Complete telemetry logs, CAD, and component documentation can be added later.
