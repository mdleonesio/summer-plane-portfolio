# Scratch-Built Baseline

## May–August 2025

![First-summer scratch-built aircraft](../media/generation-1-summer-2025/05-complete-aircraft-front.jpg)

## Why I started

After not getting an internship for the summer, I decided to spend the time building an RC plane. I had no previous experience with RC aircraft, flight electronics, autopilot programming, or anything similar.

The goal was to eventually make the plane take off and fly on its own. I did not know how I was going to do that when I started, so most of the summer was spent learning aerodynamics, SolidWorks, construction, electronics, control code, and testing as I went.

## Building the airframe

I designed the plane in SolidWorks and built it mainly from foamboard and basswood. I only had hand tools, so the parts were measured and cut manually.

| Measurement | Approximate value |
|---|---:|
| Fuselage length | 30 in |
| Wingspan | 40 in |
| Main materials | Foamboard and basswood |
| Final landing-gear setup | Tricycle gear |

The first landing-gear setup was a taildragger. That caused problems with steering and mounting, so I later changed it to a tricycle setup with a nosewheel.

The main problems were:

- The completed plane was too heavy.
- The center of gravity was too far back.
- Hand-cut parts were difficult to make accurately and consistently.
- The wheel and landing-gear mounts were weak or misaligned.
- It was difficult to move the battery and electronics far enough forward.
- Repairs and reinforcements kept adding more weight.

## Electronics

| Part | What it did |
|---|---|
| Teensy 4.1 | Ran the flight-control code |
| Adafruit BNO055 | Measured the plane's angle and rotation rate |
| FlySky FS-i6X and receiver | Provided manual control, mode selection, and tuning inputs |
| iBus receiver link | Sent the receiver channels to the Teensy |
| Elevator, aileron, and rudder servos | Moved the control surfaces |
| ESC and motor | Powered the plane |
| 3-cell LiPo battery | Supplied the main power |
| Teensy microSD card | Saved flight data |

The ESC BEC powered the receiver, servos, and Teensy. The BNO055 used the Teensy's 3.3 V supply, and all grounds were connected together.

### Original connections

| Function | Teensy connection |
|---|---:|
| Elevator PWM | Pin 6 |
| Aileron PWM | Pin 7 |
| Rudder PWM | Pin 8 |
| ESC throttle PWM | Pin 9 |
| Receiver iBus | Serial1 / RX1 |
| BNO055 SDA/SCL | Pins 18/19 |

## How the code worked

Almost everything was kept in one Arduino file. That file read the receiver and IMU, ran the active control mode, moved the servos and motor, handled manual override, and saved data to the SD card.

The automatic sequence was:

1. IDLE
2. THROTTLE_RAMP
3. ELEVATOR_RAMP
4. CLIMB_CONTROL
5. CRUISE_CONTROL

The transmitter had:

- A switch to start or stop the automatic sequence.
- A separate switch for SD-card logging.
- A knob for the throttle-ramp time.
- A knob for the elevator-ramp and climb timing.
- Normal roll, pitch, throttle, and yaw controls.

In manual mode, the receiver channels went directly to the outputs. Switching out of AUTO returned the plane to manual control.

### Takeoff and climb sequence

- Throttle increased from about 1300 to 1800 microseconds.
- Elevator moved from a neutral command of 90 degrees toward a maximum command of 60 degrees.
- When measured pitch passed about 8 degrees, the elevator command was held for 1.5 seconds.
- The code then entered climb control with a target pitch near 13 degrees.
- After the climb time, cruise control aimed for approximately level pitch and reduced throttle to about 1500 microseconds.
- Pitch and yaw used proportional-derivative feedback with command limits.

This setup mainly used time and attitude because the first plane did not have an airspeed sensor.

## Flight data

The microSD card saved:

- Time in milliseconds.
- Current part of the automatic sequence.
- Pitch and pitch rate.
- Elevator command.
- Yaw and yaw rate.
- Rudder command.
- Throttle command.

Data was saved about every 50 milliseconds when the logging switch was enabled.

## Testing

I worked through:

1. SolidWorks and basic aerodynamic estimates.
2. MATLAB/Simulink software tests.
3. Hardware-in-the-loop and bench testing.
4. Receiver, IMU, servo, and ESC tests.
5. Ground and taxi tests.
6. Short takeoff attempts.

By the end of the summer, the plane could leave the ground and run parts of the stabilization code. It could not stay in controlled flight and repeatedly crashed shortly after liftoff.

## What I learned

The first plane did not reach the original goal of autonomous flight, but it gave me a working starting point for nearly every part of the project:

- Designing and building an airframe.
- Using SolidWorks for sizing and layout.
- Writing flight-control code.
- Reading an IMU.
- Reading the RC receiver and keeping manual override.
- Controlling servos and the ESC.
- Using a state machine for the automatic sequence.
- Adding pitch and yaw correction.
- Saving flight data to an SD card.
- Working from bench tests to taxi tests and takeoff attempts.

The biggest lesson was that the code could not make up for a plane that was too heavy, badly balanced, difficult to build consistently, and difficult to repair accurately.

## Files from the first summer

- [First-summer photo gallery](../media/generation-1-summer-2025)
- [Original code](../firmware/src/main.ino)
- [Code setup and channel map](../firmware/README.md)
- [Sample flight data](../data/sample.csv)
- [Aircraft front view](../media/airframe_front.jpg)
- [Aircraft top view](../media/airframe_topdown.jpg)
- [Covered aircraft](../media/airframe_topdown_covered.jpg)
- [Electronics installation](../media/avionics_close.jpg)
- [SolidWorks model](../media/cad_isometric.png)
- [Wiring overview](../media/wiring_overview.png)
