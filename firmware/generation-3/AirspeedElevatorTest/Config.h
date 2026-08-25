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

const int CH_SWA      = 4;  // test enable
const int CH_SWC      = 5;  // yaw stick mode
const int CH_SWD      = 7;  // logging switch

const int CH_KNOB1    = 8;  // test start airspeed
const int CH_KNOB2    = 9;  // test full airspeed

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

// Stick trim added to auto nose wheel steering
const int MANUAL_NOSE_WHEEL_TRIM_MAX_US = 100;

// =====================================================
// AUTO STEERING GAINS
// =====================================================

const float YAW_KP_FIXED = 36.0;
const float YAW_KD_FIXED = 4.0;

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
// AIRSPEED ELEVATOR TEST SETTINGS
// =====================================================

const float TEST_START_AIRSPEED_MIN_MPH = 5.0;
const float TEST_START_AIRSPEED_MAX_MPH = 25.0;

const float TEST_FULL_AIRSPEED_MIN_MPH = 20.0;
const float TEST_FULL_AIRSPEED_MAX_MPH = 50.0;

// Negative means elevator up on most setups.
// Change this if your elevator moves wrong way.
const int AIRSPEED_ELEVATOR_MAX_UP_OFFSET_US = -200;

// =====================================================
// RATES
// =====================================================

const unsigned long DEBUG_PRINT_INTERVAL_MS = 200;
const unsigned long LOG_INTERVAL_MS = 50;

#endif