#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// =====================================================
// MISSION PHASES
// =====================================================

enum MissionPhase {
  IDLE,
  GROUND_ROLL,
  ROTATE,
  CLIMB_CONTROL,
  LEVEL_OUT,
  CRUISE_CONTROL
};

// =====================================================
// TEENSY PINS
// =====================================================

const int pinPitch    = 6;  // Elevator
const int pinRoll     = 7;  // Aileron
const int pinYaw      = 8;  // Rudder / nose gear
const int pinThrottle = 9;  // ESC

// =====================================================
// IBUS CHANNEL INDEXES
// =====================================================

const int CH_YAW      = 0;
const int CH_PITCH    = 1;
const int CH_THROTTLE = 2;
const int CH_ROLL     = 3;

const int CH_SWA      = 4;  // Mission start switch
const int CH_SWD      = 7;  // Logging switch

const int CH_KNOB1    = 8;  // Throttle ramp time
const int CH_KNOB2    = 9;  // Climb duration / rotate tuning

// =====================================================
// SD CARD
// =====================================================

const int chipSelect = BUILTIN_SDCARD;

// =====================================================
// SERVO OUTPUTS
// =====================================================

const int SERVO_MIN_US     = 1000;
const int SERVO_MAX_US     = 2000;
const int SERVO_NEUTRAL_US = 1500;

// Elevator direction assumption:
// Your old code used 90 neutral and 60 for nose-up.
// That means lower value = nose-up.
// If your elevator moves wrong, swap ELEVATOR_NOSE_UP_US and ELEVATOR_NOSE_DOWN_US.
const int ELEVATOR_NOSE_UP_US   = 1250;
const int ELEVATOR_NOSE_DOWN_US = 1750;

const int AILERON_LEFT_US  = 1300;
const int AILERON_RIGHT_US = 1700;

// Rudder / nose wheel limits
const int RUDDER_GROUND_MIN_US = 1450;
const int RUDDER_GROUND_MAX_US = 1550;

const int RUDDER_FLIGHT_MIN_US = 1300;
const int RUDDER_FLIGHT_MAX_US = 1700;

// Throttle
const int THROTTLE_LOW_US    = 1000;
const int THROTTLE_START_US  = 1300;
const int THROTTLE_TAKEOFF_US = 1800;
const int THROTTLE_CRUISE_US = 1500;

// =====================================================
// TARGETS
// =====================================================

const float TARGET_PITCH_ROTATE_DEG = 8.0;
const float TARGET_PITCH_CLIMB_DEG  = 13.0;
const float TARGET_PITCH_CRUISE_DEG = 0.0;
const float TARGET_ROLL_DEG         = 0.0;

// =====================================================
// TIMING
// =====================================================

const unsigned long DEFAULT_THROTTLE_RAMP_MS = 3000;
const unsigned long DEFAULT_CLIMB_TIME_MS    = 8000;
const unsigned long DEFAULT_LEVEL_OUT_MS     = 5000;

const unsigned long ELEVATOR_RAMP_MIN_MS = 1000;
const unsigned long ELEVATOR_RAMP_MAX_MS = 7000;

const unsigned long ROTATE_FREEZE_MS = 1500;

// =====================================================
// CONTROL GAINS
// =====================================================

// Pitch control
const float pitchKp = 18.0;
const float pitchKd = 7.0;

// Roll leveling
const float rollKp = 12.0;
const float rollKd = 4.0;

// Yaw heading hold
const float yawKpGround = 3.0;
const float yawKdGround = 1.0;

const float yawKpFlight = 2.0;
const float yawKdFlight = 0.7;

#endif