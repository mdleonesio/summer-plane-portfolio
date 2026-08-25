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

const int CH_SWA      = 4;  // steering constants test enable
const int CH_SWC      = 5;  // unused
const int CH_SWB      = 6;  // unused in this sketch
const int CH_SWD      = 7;  // logging switch

const int CH_KNOB1    = 8;  // yaw Kp
const int CH_KNOB2    = 9;  // yaw Kd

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
// YAW CONSTANT TEST SETTINGS
// =====================================================

// These are the default values before SWA is flipped on.
const float DEFAULT_YAW_KP = 25.0;
const float DEFAULT_YAW_KD = 3.0;

// Knob mapping ranges.
// Knob 1 maps to Kp.
// Knob 2 maps to Kd.
const float YAW_KP_MIN = 5.0;
const float YAW_KP_MAX = 45.0;

const float YAW_KD_MIN = 0.0;
const float YAW_KD_MAX = 8.0;

// If steering turns the wrong way, change this from +1.0 to -1.0.
const float YAW_CORRECTION_SIGN = 1.0;

// Max nosewheel correction from heading hold.
const int MAX_YAW_CORRECTION_US = 400;

// If yaw error exceeds this, throttle is forced to idle.
// Throttle cut stays latched until SWA is turned OFF.
const float YAW_THROTTLE_CUT_DEG = 15.0;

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

// =====================================================
// RATES
// =====================================================

const unsigned long DEBUG_PRINT_INTERVAL_MS = 200;
const unsigned long LOG_INTERVAL_MS = 50;

#endif