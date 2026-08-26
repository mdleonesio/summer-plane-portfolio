#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// =====================================================
// TEENSY PINS
// =====================================================

const int PIN_ELEVATOR   = 6;
const int PIN_AILERON    = 7;
const int PIN_RUDDER     = 8;
const int PIN_THROTTLE   = 9;
const int PIN_NOSE_WHEEL = 10;

const int PIN_AIRSPEED = A0;

// =====================================================
// IBUS CHANNEL INDEXES
// =====================================================

const int CH_YAW      = 0;
const int CH_PITCH    = 1;
const int CH_THROTTLE = 2;
const int CH_ROLL     = 3;

const int CH_SWA      = 4;  // takeoff assist enable
const int CH_SWC      = 5;  // currently unused / available
const int CH_SWB      = 6;  // setup/save mode
const int CH_SWD      = 7;  // logging switch

const int CH_KNOB1    = 8;
const int CH_KNOB2    = 9;

// =====================================================
// SD CARD
// =====================================================

const int chipSelect = BUILTIN_SDCARD;

// =====================================================
// SERVO / ESC OUTPUTS
// =====================================================

const int SERVO_MIN_US     = 1000;
const int SERVO_MAX_US     = 2000;
const int SERVO_NEUTRAL_US = 1500;

const int THROTTLE_LOW_US  = 1000;
const int THROTTLE_HIGH_US = 2000;

const int RUDDER_MIN_US = 1000;
const int RUDDER_MAX_US = 2000;

const int NOSE_WHEEL_MIN_US = 1000;
const int NOSE_WHEEL_MAX_US = 2000;

// =====================================================
// HARD-CODED YAW GAINS
// =====================================================

const float YAW_KP_FIXED = 25.0;
const float YAW_KD_FIXED = 3.0;

// Max correction from heading hold
const int MAX_YAW_CORRECTION_US = 400;

// Ground roll rudder share.
// Nosewheel gets full yaw correction.
// Rudder gets this fraction during ground roll.
const float GROUND_RUDDER_SHARE = 0.50;

// =====================================================
// ROLL / AILERON HOLD
// =====================================================

// IMPORTANT:
// If the aileron correction makes roll worse instead of better,
// change this from +1.0 to -1.0.
const float ROLL_CORRECTION_SIGN = 1.0;

const float ROLL_KP = 18.0;
const float ROLL_KD = 2.5;

const int MAX_ROLL_CORRECTION_US = 250;

// =====================================================
// AIRSPEED SENSOR SETTINGS
// =====================================================

// Teensy analog input
const float ADC_REF_VOLTAGE = 3.3;
const float ADC_COUNTS = 4095.0;

// Your divider:
// sensor OUT -> 5.1k -> A0 node -> 10k -> GND
const float AIRSPEED_DIVIDER_RATIO = 10.0 / (5.1 + 10.0);

// MPXV7002DP sensitivity is about 1 V per kPa
const float AIRSPEED_SENSOR_PA_PER_VOLT = 1000.0;

// Air density near sea level
const float AIR_DENSITY_KG_M3 = 1.225;

// Filtering
const float AIRSPEED_FILTER_ALPHA = 0.20;

// Anything below this pressure is treated as zero airspeed
const float AIRSPEED_PRESSURE_DEADBAND_PA = 15.0;

// Startup zero average samples
const int AIRSPEED_ZERO_SAMPLES = 300;

// Allows the controller to use the last valid airspeed briefly
// when the pitot signal flickers invalid.
const unsigned long AIRSPEED_HOLD_LAST_VALID_MS = 150;

// =====================================================
// TAKEOFF SPEED / ELEVATOR SETTINGS
// =====================================================

// SWB ON:
// Knob 1 maps to full rotation airspeed.
// Elevator begins ramping this many mph before full rotation speed.
const float ROTATION_AIRSPEED_MIN_MPH = 26.0;
const float ROTATION_AIRSPEED_MAX_MPH = 32.0;

const float DEFAULT_ROTATION_AIRSPEED_MPH = 28.0;

// Knob 2 maps to max elevator-up offset.
// Negative offset = up elevator for your setup.
const int TAKEOFF_MAX_ELEVATOR_MIN_OFFSET_US = -75;
const int TAKEOFF_MAX_ELEVATOR_MAX_OFFSET_US = -200;

const int DEFAULT_MAX_ELEVATOR_OFFSET_US = -150;

// Elevator starts ramping this many mph below savedRotationAirspeedMph.
// Example: savedRotation = 28 mph, ramp start = 23 mph.
const float TAKEOFF_ELEVATOR_RAMP_WIDTH_MPH = 5.0;

// During climb hold, do not use less elevator-up than this.
// Negative = up elevator.
const int CLIMB_HOLD_ELEVATOR_OFFSET_US = -80;

// =====================================================
// THROTTLE RAMP
// =====================================================

// Based on your test 5, high throttle was around 1735 us.
const int TAKEOFF_MAX_THROTTLE_US = 1735;

// Time to ramp from 1000 us to TAKEOFF_MAX_THROTTLE_US.
const unsigned long THROTTLE_RAMP_TIME_MS = 7000;

// Abort throttle ramp-down time.
const unsigned long ABORT_THROTTLE_RAMP_DOWN_MS = 1800;

// =====================================================
// TAKEOFF STATE TIMING
// =====================================================

const unsigned long ROTATION_MIN_TIME_MS = 900;
const unsigned long CLIMB_HOLD_TIME_MS = 3500;

// =====================================================
// SAFETY LIMITS
// =====================================================

// Below this airspeed, yaw/roll abort checks are less useful.
const float MIN_ABORT_CHECK_AIRSPEED_MPH = 12.0;

// Elevator is only allowed when yaw and roll are reasonably clean.
const float YAW_ALLOW_ELEVATOR_DEG = 7.0;
const float ROLL_ALLOW_ELEVATOR_DEG = 8.0;

// At full rotation speed, these must be true or the system aborts.
const float MAX_YAW_FOR_ROTATION_DEG = 8.0;
const float MAX_ROLL_FOR_ROTATION_DEG = 8.0;

// General abort limits during ground roll.
const float YAW_ABORT_DEG = 12.0;
const float ROLL_ABORT_DEG = 14.0;

// Emergency limits once rotation/climb has started.
const float EMERGENCY_YAW_ABORT_DEG = 25.0;
const float EMERGENCY_ROLL_ABORT_DEG = 30.0;

// Pitch threshold used as rough liftoff/rotation indication.
const float LIFTOFF_PITCH_DEG = 6.0;

// =====================================================
// PILOT OVERRIDE
// =====================================================

// If you move sticks hard during assist, the code aborts.
// SWA OFF still immediately returns to full manual.
const int PILOT_OVERRIDE_YAW_US = 350;
const int PILOT_OVERRIDE_PITCH_US = 350;
const int PILOT_OVERRIDE_ROLL_US = 350;

// =====================================================
// RATES
// =====================================================

const unsigned long DEBUG_PRINT_INTERVAL_MS = 200;
const unsigned long LOG_INTERVAL_MS = 50;

#endif