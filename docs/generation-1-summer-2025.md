# Generation 1 — Scratch-Built Baseline

## May–August 2025

![First-generation scratch-built aircraft](../media/generation-1-summer-2025/05-complete-aircraft-front.jpg)

## Background and goal

After not securing an internship for the summer, I chose to build a substantial personal engineering project. I had no previous experience with RC aircraft, embedded electronics, flight-control programming, or autonomous systems.

The initial goal was a fully autonomous RC airplane. I did not yet know exactly how to reach that goal, so the summer became an end-to-end learning exercise covering aerodynamics, CAD, fabrication, avionics, control logic, safety, and testing.

## Airframe development

The aircraft was designed in SolidWorks and constructed primarily from foamboard and basswood using hand tools and manual measurement.

| Parameter | Approximate value |
|---|---:|
| Fuselage length | 30 in |
| Wingspan | 40 in |
| Primary materials | Foamboard and basswood |
| Final landing-gear arrangement | Tricycle gear |

The first landing-gear configuration was a taildragger. It was later changed to a nosewheel/tricycle arrangement after ground-handling and mounting problems.

The main mechanical limitations were:

- Excessive total aircraft weight.
- Center of gravity located too far aft.
- Difficulty making accurate, repeatable parts with hand tools.
- Weak or misaligned wheel and landing-gear mounts.
- Difficulty placing the battery and electronics far enough forward.
- Structural repairs and reinforcements that added more mass.

## Avionics

| Component | Function |
|---|---|
| Teensy 4.1 | Main flight-control computer |
| Adafruit BNO055 | Attitude and angular-rate sensing |
| FlySky FS-i6X and receiver | Manual control, mode selection, and tuning inputs |
| iBus receiver link | Digital RC channel communication |
| Elevator, aileron, and rudder servos | Flight-control actuation |
| ESC and motor | Propulsion |
| 3-cell LiPo battery | Main aircraft power |
| Teensy microSD card | Onboard flight-data logging |

The ESC BEC supplied the receiver, servos, and Teensy. The BNO055 used the Teensy 3.3 V rail, and all system grounds were common.

### Original signal mapping

| Function | Teensy connection |
|---|---:|
| Elevator PWM | Pin 6 |
| Aileron PWM | Pin 7 |
| Rudder PWM | Pin 8 |
| ESC throttle PWM | Pin 9 |
| Receiver iBus | Serial1 / RX1 |
| BNO055 SDA/SCL | Pins 18/19 |

## Firmware architecture

All major functions were implemented in one Arduino file. The firmware combined RC input, mission-state management, sensor access, control laws, output mixing, manual override, and SD logging.

The mission sequence was:

1. IDLE
2. THROTTLE_RAMP
3. ELEVATOR_RAMP
4. CLIMB_CONTROL
5. CRUISE_CONTROL

The transmitter provided:

- A mission start/stop switch.
- A separate SD-logging switch.
- A knob for throttle-ramp duration.
- A knob for elevator-ramp and climb timing.
- Normal roll, pitch, throttle, and yaw inputs.

Manual operation passed the RC channels directly to the outputs. Switching out of AUTO returned the aircraft to manual control.

### Takeoff and climb sequence

- Throttle ramped from approximately 1300 to 1800 microseconds.
- Elevator moved from a neutral command of 90 degrees toward a maximum command of 60 degrees.
- When measured pitch exceeded approximately 8 degrees, the elevator command was held for 1.5 seconds.
- The controller then entered climb control with a target pitch near 13 degrees.
- After the climb interval, cruise control targeted approximately level pitch and reduced throttle to approximately 1500 microseconds.
- Pitch and yaw used proportional-derivative feedback with command limits.

This first-generation approach was primarily time- and attitude-based because the aircraft did not yet have an airspeed sensor.

## Telemetry

The microSD logger recorded:

- Time in milliseconds.
- Mission phase.
- Pitch and pitch rate.
- Elevator command.
- Yaw and yaw rate.
- Rudder command.
- Throttle command.

Logging occurred at approximately 50 ms intervals when enabled by the transmitter switch.

## Test progression

Testing moved through:

1. CAD and aerodynamic estimation.
2. MATLAB/Simulink software-in-the-loop checks.
3. Hardware-in-the-loop and bench testing.
4. Receiver, IMU, servo, and ESC tests.
5. Ground and taxi tests.
6. Short takeoff attempts.

By the end of the summer, the aircraft could leave the ground and exercise portions of the stabilization logic. It could not maintain sustained controlled flight and repeatedly crashed shortly after liftoff.

## Outcome

Generation 1 did not achieve the original full-autonomy goal. Its main value was establishing the complete technical foundation:

- Scratch-built airframe design.
- SolidWorks-based sizing and layout.
- Embedded flight software.
- IMU integration.
- RC input and manual override.
- Servo and ESC control.
- State-machine autonomy.
- Pitch and yaw stabilization.
- SD-card telemetry.
- A repeatable bench-to-taxi-to-flight test process.

The main lesson was that sophisticated control software could not compensate for an aircraft that was too heavy, badly balanced, mechanically inconsistent, and difficult to repair accurately.

## Repository evidence

- [Curated Generation 1 photo gallery](../media/generation-1-summer-2025)
- [Original firmware](../firmware/src/main.ino)
- [Firmware setup and channel map](../firmware/README.md)
- [Sample telemetry](../data/sample.csv)
- [Aircraft front view](../media/airframe_front.jpg)
- [Aircraft top view](../media/airframe_topdown.jpg)
- [Covered aircraft](../media/airframe_topdown_covered.jpg)
- [Avionics installation](../media/avionics_close.jpg)
- [SolidWorks model](../media/cad_isometric.png)
- [Wiring overview](../media/wiring_overview.png)
