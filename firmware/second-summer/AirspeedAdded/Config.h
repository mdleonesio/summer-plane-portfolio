#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// =====================================================
// TEENSY PINS
// =====================================================

const int PIN_ELEVATOR = 6;
const int PIN_AILERON  = 7;
const int PIN_RUDDER   = 8;
const int PIN_THROTTLE = 9;

// =====================================================
// AIRSPEED SENSOR PIN
// =====================================================

const int PIN_AIRSPEED = A0;

// =====================================================
// IBUS CHANNEL INDEXES
// =====================================================

const int CH_YAW      = 0;
const int CH_PITCH    = 1;
const int CH_THROTTLE = 2;
const int CH_ROLL     = 3;

const int CH_SWA      = 4;  // auto steering enable
const int CH_SWD      = 7;  // logging switch

const int CH_KNOB1    = 8;  // Kp
const int CH_KNOB2    = 9;  // Kd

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

// Full rudder/nose wheel authority allowed
const int RUDDER_MIN_US = 1000;
const int RUDDER_MAX_US = 2000;

// Rudder stick trim added during auto steering.
// This keeps the rudder stick useful even with SWA on.
const int MANUAL_RUDDER_TRIM_MAX_US = 100;

// =====================================================
// LIVE GAIN RANGES
// =====================================================

const float YAW_KP_MIN = 0.0;
const float YAW_KP_MAX = 60.0;

const float YAW_KD_MIN = 0.0;
const float YAW_KD_MAX = 10.0;

// =====================================================
// AIRSPEED SETTINGS
// =====================================================

// Teensy 4.1 analog input is 3.3V max.
// Your MPXV7002DP sensor is powered from 5V and divided down.
//
// Divider:
// sensor OUT -> 5.1k -> A0 node -> 10k -> GND
//
// Divider ratio = 10k / (5.1k + 10k)
const float AIRSPEED_DIVIDER_RATIO = 10.0 / (5.1 + 10.0);

// Teensy ADC reference voltage
const float AIRSPEED_ADC_REF_VOLTAGE = 3.3;

// MPXV7002DP supply voltage
const float AIRSPEED_SENSOR_SUPPLY_VOLTAGE = 5.0;

// MPXV7002DP transfer function is centered around Vs / 2 at zero pressure.
const float AIRSPEED_SENSOR_ZERO_NOMINAL_VOLTAGE = 2.5;

// MPXV7002DP sensitivity when powered at 5V:
// about 1.0 V per kPa
const float AIRSPEED_SENSOR_VOLTS_PER_KPA = 1.0;

// Air density near sea level, kg/m^3
const float AIR_DENSITY_KG_M3 = 1.225;

// ADC settings
const int AIRSPEED_ADC_BITS = 12;
const int AIRSPEED_ADC_MAX = 4095;

// Number of analog samples averaged every airspeed update.
// Higher = smoother, but slightly slower.
const int AIRSPEED_ANALOG_SAMPLES = 8;

// Zero calibration samples during setup
const int AIRSPEED_ZERO_SAMPLES = 200;

// Small pressure deadband near zero.
// This only removes very tiny raw pressure noise.
const float AIRSPEED_PRESSURE_DEADBAND_PA = 5.0;

// Low-pass filter amount for pressure.
// Smaller = smoother/slower.
// Larger = faster/noisier.
// Good starting range: 0.15 to 0.25
const float AIRSPEED_FILTER_ALPHA = 0.20;

// Unit conversions
const float MPS_TO_FPS = 3.28084;
const float MPS_TO_MPH = 2.23694;

// Filtered pressure must be above this before airspeed is allowed to show.
// This prevents tiny filtered pressure noise from showing as 2-5 mph.
const float AIRSPEED_VALID_PRESSURE_PA = 15.0;

// =====================================================
// RATES
// =====================================================

const unsigned long DEBUG_PRINT_INTERVAL_MS = 200;
const unsigned long LOG_INTERVAL_MS = 50;

#endif