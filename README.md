# Autonomous RC Aircraft

An ongoing personal RC plane project that I started to learn aircraft design, electronics, autopilot code, 3D printing, and flight testing.

![Current carbon-spar RC plane](media/current-build/01-complete-aircraft-three-quarter.jpg)

| Removable wings and carbon-fiber spars | Current electronics bay |
|---|---|
| ![Removable wing sections and carbon-fiber spars](media/current-build/04-removable-wing-sections-and-spars.jpg) | ![Electronics installed in the current plane](media/current-build/09-electronics-bay.jpg) |
| The wing panels slide over two hollow carbon-fiber tubes. | The electronics remain accessible through the open top of the fuselage. |

| Spars passing through the fuselage | Summer 2026 electronics bay |
|---|---|
| ![Carbon-fiber spars passing through the fuselage](media/current-build/07-spar-and-electronics-layout.jpg) | ![Summer 2026 electronics bay](media/second-summer/05-electronics-bay.jpg) |
| The printed center section holds the spars and aligns the removable wings. | The earlier test plane carried the Teensy, IMU, receiver, airspeed sensor, and wiring used during takeoff testing. |

## Project overview

I started this project in Summer 2025 after I did not get an internship and wanted to spend the summer working on something of my own. I had no experience with RC planes, flight electronics, or autopilot code. The goal was to eventually build a plane that could take off and fly on its own, although I had no idea how I was going to do that when I started.

The project has continued through several different builds:

- The first summer was spent learning the basics and building a complete plane by hand.
- During the winter, I experimented with making much more of the plane on a 3D printer.
- The second summer returned to a lighter design and added airspeed sensing, better code organization, and more takeoff testing.
- The current build uses carbon-fiber wing spars, a more complex printed middle section, and a bolt-together design that does not need hot glue during final assembly.

The Summer 2026 plane briefly got off the ground, but it did not complete a controlled flight. The main problem I am working on is keeping the plane straight and level as it leaves the ground and control shifts from the nosewheel to the rudder and ailerons.

## Project timeline

| Build | Dates | What I was trying to do | What happened | Details |
|---|---|---|---|---|
| First summer | May–August 2025 | Learn how to build an RC plane and begin working toward autonomous flight | The plane got off the ground, but excessive weight, an aft center of gravity, and construction problems prevented controlled flight | [First summer](docs/first-summer.md) |
| Winter build | Winter 2025–2026 | Learn 3D printing and find out how much of the plane could be printed | I completed the plane and learned how to design printable parts, but it was too heavy to justify flight testing | [Winter build](docs/winter-build.md) |
| Second summer | Summer 2026 | Build a lighter plane, add an airspeed sensor, and improve the takeoff code | The plane reached takeoff speed and briefly lifted off, but lost control during the transition into flight | [Second summer](docs/second-summer.md) |
| Current build | August 2026–present | Make the airframe cleaner, stronger, and easier to assemble | The plane is assembled with carbon-fiber wing spars, a printed middle section, and bolted connections; ground testing has not started | [Current build](docs/current-build.md) |

## How the plane changed

| Area | First summer | Winter build | Second summer | Current build |
|---|---|---|---|---|
| Construction | Hand-cut foamboard and basswood | Large amount of 3D-printed structure | Foamboard with printed mounts and nose-gear parts | Foamboard, hollow carbon-fiber wing spars, a more complex printed middle section, and bolted connections |
| Main problem | Too heavy, aft center of gravity, difficult landing-gear mounting, and inconsistent hand-cut parts | Printed structure was too heavy | Losing control while moving from ground steering into flight | Not tested yet |
| Sensors | BNO055 IMU | Focused mainly on building and printing | IMU and pitot-tube airspeed sensor | Electronics are installed, but the final setup still needs to be checked and recorded |
| Code | One Arduino sketch with a state machine | No new flight-control code | Separate files and programs for different tests | I plan to carry over the Summer 2026 code and change it as needed |
| Takeoff setup | Throttle and elevator changed based on time | Not flight-tested | Starting runway heading was saved and elevator changed based on airspeed | Not tested yet |
| Testing | Bench tests, simulations, taxi tests, and short takeoff attempts | Assembly and fit checks only | Repeated taxi and takeoff tests with detailed flight logs | The plane is assembled, but I have not started ground testing |

## Current aircraft

The newest plane keeps the lightweight construction of the Summer 2026 plane but changes how the structure goes together. The wing uses hollow carbon-fiber tubes as spars, and the middle printed section is more complex than the earlier printed parts.

The major parts bolt together, so I do not need hot glue to assemble the plane. This makes the parts easier to align, remove, change, and rebuild. The plane is assembled and photographed. I still need to record the finished dimensions, weight, center of gravity, and component locations before testing.

See the [current-build notes](docs/current-build.md) and [photo gallery](media/current-build) for the new structure and electronics layout.

### Summer 2026 test-plane measurements

These values are from the plane used for the Summer 2026 takeoff tests, not the current build.

| Measurement | Value |
|---|---:|
| Weight | About 2.2 lb |
| Wingspan | About 40 in |
| Wing chord | About 8.5 in |
| Wing area | About 340 in² |
| Estimated stall speed | About 22–23 mph |
| Expected takeoff speed | About 27–30 mph |
| Full elevator-command speed used in testing | 28 mph |

## How the controls work

The main signal path is:

1. The RC receiver reads my stick, switch, and knob inputs.
2. The IMU measures the plane’s angle and movement.
3. The airspeed sensor measures speed through the air.
4. The Teensy runs the selected test or control mode.
5. The Teensy calculates commands for the elevator, aileron, rudder, nosewheel, and motor.
6. The SD card saves the sensor readings, calculations, settings, and output commands.

The first-summer code kept almost everything in one Arduino sketch. The second-summer code is divided into separate files and test programs, which makes it easier to work on one part of the plane at a time.

## Takeoff testing

I completed five takeoff and taxi tests with the Summer 2026 plane. The airspeed-based elevator command worked as intended. The code began adding up-elevator above 20 mph and reached the full elevator command at 28 mph.

During the faster tests, the plane reached roughly 28–35 mph. On the fifth test, it briefly left the ground before quickly yawing and rolling to one side and crashing.

From the flight logs, the elevator schedule appears to have worked. The larger problem is keeping the plane straight and level as its weight comes off the wheels and control starts shifting from the nosewheel to the rudder and ailerons.

See [Takeoff testing and results](docs/testing-and-results.md) for the test-by-test notes.

## Repository contents

| Path | Contents |
|---|---|
| [docs](docs) | Notes about each build and the takeoff tests |
| [firmware](firmware) | The original first-summer code and eight Arduino test programs from the second summer |
| [data](data) | Sample flight-log data from the first plane |
| [media](media) | Build, electronics, and aircraft pictures from each stage of the project |

I still want to add more flight logs, CAD screenshots, measurements, and part details.

## What I want to do next

- Record the current plane’s final dimensions, weight, center of gravity, and component locations.
- Check the carbon-fiber spars and bolted connections before testing.
- Use yaw gains of `Kp = 25` and `Kd = 3` as the next starting point.
- Add aileron correction to keep the wings level during takeoff.
- Work out the transition from nosewheel steering to rudder control.
- Test pitch control after liftoff instead of relying only on a fixed elevator command.
- Improve the airspeed readings when vibration or low speed causes bad measurements.
- Work back through ground and lower-speed tests before attempting another full takeoff.

## Tools and parts

SolidWorks, XFLR5, MATLAB/Simulink, Excel, Arduino IDE/C++, Teensy 4.1, BNO055 IMU, FlySky radio equipment, SD-card logging, foamboard, basswood, hollow carbon-fiber tubes, and 3D printing.

