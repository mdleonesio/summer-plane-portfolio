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
// RATES
// =====================================================

const unsigned long DEBUG_PRINT_INTERVAL_MS = 200;
const unsigned long LOG_INTERVAL_MS = 50;

#endif