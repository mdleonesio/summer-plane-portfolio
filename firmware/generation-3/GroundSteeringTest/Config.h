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

const int CH_KNOB1    = 8;  // yaw Kp
const int CH_KNOB2    = 9;  // rudder range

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

const int THROTTLE_LOW_US = 1000;

// For first ground tests, keep this conservative.
// Increase slowly only after testing.
const int GROUND_TEST_THROTTLE_MAX_US = 2000;

// Rudder/nosewheel safety limits.
// Knob2 will select a range inside these limits.
const int RUDDER_MIN_RANGE_US = 10;
const int RUDDER_MAX_RANGE_US = 120;

// Manual rudder stick trim added during auto steering.
// This lets you gently help the correction if needed.
const int MANUAL_RUDDER_TRIM_MAX_US = 60;

// Yaw gain range controlled by Knob1.
const float YAW_KP_MIN = 0.0;
const float YAW_KP_MAX = 8.0;

// Use small derivative gain for damping.
// This is automatically based on Kp.
const float YAW_KD_RATIO = 0.25;

// Debug printing rate
const unsigned long DEBUG_PRINT_INTERVAL_MS = 200;

// Logging rate
const unsigned long LOG_INTERVAL_MS = 50;

#endif