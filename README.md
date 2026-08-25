# Autopilot RC Plane Development

Three generations of scratch-built RC aircraft used to learn airframe design, additive manufacturing, embedded electronics, flight controls, telemetry, and data-driven testing.

![Current hybrid autopilot aircraft](media/generation-3-summer-2026/10-complete-aircraft-three-quarter.jpg)

## Project overview

I began this project in Summer 2025 with no previous experience building RC airplanes, integrating flight electronics, or writing autopilot software. The original goal was ambitious: design and build an aircraft that could eventually take off and fly autonomously.

The project has since developed through three aircraft generations. Each generation focused on a different engineering constraint:

- Generation 1 established the complete airframe, avionics, state-machine, stabilization, and logging concept.
- Generation 2 explored how much of the aircraft could be 3D printed and exposed the weight cost of that approach.
- Generation 3 combines lightweight conventional construction with printed mounts, airspeed sensing, modular firmware, and instrumented takeoff testing.

The aircraft has achieved liftoff, but it has not yet completed sustained controlled autonomous flight. The current development problem is maintaining directional and lateral stability as the aircraft transitions from ground steering to airborne control.

## Development timeline

| Generation | Dates | Primary objective | Main result | Details |
|---|---|---|---|---|
| 1 — Scratch-built baseline | May–August 2025 | Learn RC aircraft, avionics, embedded control, and autonomy from the ground up | Achieved liftoff and exercised stabilization logic, but excessive weight, aft CG, and construction limitations prevented sustained flight | [Generation 1](docs/generation-1-summer-2025.md) |
| 2 — 3D-printing experiment | Winter 2025–2026 | Learn design for additive manufacturing and determine whether a mostly printed airframe was practical | Completed a heavily printed prototype and learned the CAD-to-print workflow; the aircraft was too heavy and was not flight-tested | [Generation 2](docs/generation-2-winter-2025-2026.md) |
| 3 — Hybrid test platform | Summer 2026–present | Apply the earlier lessons to a lighter, better-instrumented aircraft | Reached takeoff speed and briefly lifted off; telemetry isolated the ground-to-air stability problem | [Generation 3](docs/generation-3-summer-2026.md) |

## Engineering progression

| Area | Generation 1 | Generation 2 | Generation 3 |
|---|---|---|---|
| Manufacturing | Hand-cut foamboard and basswood | Heavily 3D-printed structure | Lightweight airframe with printed mounts and nose-gear parts |
| Airframe challenge | Weight, aft CG, landing-gear mounting, build repeatability | Printed structure was too heavy | Cleaner construction, revised dimensions, and documented component placement |
| Sensing | BNO055 IMU | Manufacturing-focused prototype | IMU plus pitot/airspeed sensor |
| Firmware | Single Arduino file with a mission state machine | No flight-control test program | Modular multi-file firmware with dedicated test modes |
| Takeoff logic | Time-based throttle and elevator ramps | Not flight-tested | Runway-heading hold and airspeed-based elevator scheduling |
| Test maturity | Bench, SITL/HIL, taxi, and short flight attempts | Fit and manufacturing evaluation | Detailed telemetry, repeated taxi/takeoff tests, and controller tuning |

## Current aircraft

| Parameter | Current value |
|---|---:|
| Weight | Approximately 2.2 lb |
| Wingspan | Approximately 40 in |
| Wing chord | Approximately 8.5 in |
| Wing area | Approximately 340 in² |
| Estimated stall speed | Approximately 22–23 mph |
| Practical rotation region | Approximately 27–30 mph |
| Tested full elevator-schedule speed | 28 mph |

The current platform retains the Teensy, IMU, RC receiver, servo, ESC, and SD-card architecture developed during Generation 1. It adds airspeed sensing, steerable nosewheel control, runway-heading capture, airspeed-scheduled rotation, more detailed telemetry, and a more maintainable firmware layout.

## System architecture

The onboard signal path is:

1. The RC receiver supplies pilot commands, mode switches, and manual override.
2. The IMU and airspeed sensor measure aircraft state.
3. The Teensy runs the active test or control mode.
4. Control laws generate bounded servo and throttle commands.
5. The mixer sends commands to the elevator, aileron, rudder, nosewheel, and ESC.
6. The logger records sensor data, controller state, errors, gains, and actuator outputs to the SD card.

## Current test result

Five recent takeoff/taxi tests confirmed that the airspeed-based elevator schedule behaves as intended. The later tests reached approximately 28–35 mph and commanded the full rotation offset. The final test produced a brief liftoff followed by a rapid yaw-and-roll departure and crash.

The data indicates that elevator scheduling is not the primary limitation. The next control problem is coordinating nosewheel, rudder, aileron, and pitch control while wheel loading decreases and aerodynamic control becomes dominant.

See [Testing and results](docs/testing-and-results.md) for the test-by-test summary.

## Repository contents

| Path | Contents |
|---|---|
| [docs](docs) | Development history and test documentation for all three generations |
| [firmware](firmware) | Generation 1 flight-control firmware and eight Generation 3 development sketches |
| [data](data) | Original Generation 1 sample telemetry |
| [media](media) | Curated build and aircraft photo galleries for all three generations |

The repository now includes curated photographs from all three aircraft generations and the original Generation 3 Arduino development snapshots. CAD and additional telemetry can be organized later. Existing Generation 1 files remain preserved.

## Current development priorities

- Rebuild the aircraft with cleaner, repeatable airframe construction.
- Document component dimensions, mass, orientation, and local center of gravity.
- Use softer takeoff yaw gains of YawKp = 25 and YawKd = 3 as the next baseline.
- Add aileron stabilization to hold the wings level through rotation.
- Blend nosewheel and aerodynamic rudder authority during the ground-to-air transition.
- Evaluate pitch-target control after rotation instead of relying only on a fixed elevator offset.
- Improve airspeed validity checking and resistance to vibration-induced pressure noise.
- Continue staged, telemetry-driven testing before attempting another full takeoff.

## Tools and technologies

SolidWorks, XFLR5, MATLAB/Simulink, Excel, Arduino IDE/C++, Teensy 4.1, Adafruit BNO055, FlySky iBus RC, SD-card logging, foamboard/basswood construction, and FDM 3D printing.
