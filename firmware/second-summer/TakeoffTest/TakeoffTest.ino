#include <Servo.h>
#include <IBusBM.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <SD.h>
#include <math.h>

#include "Config.h"

// =====================================================
// HARDWARE OBJECTS
// =====================================================

Adafruit_BNO055 bno = Adafruit_BNO055(55);
IBusBM iBus;

Servo servoElevator;
Servo servoAileron;
Servo servoRudder;
Servo escThrottle;
Servo servoNoseWheel;

File logFile;

// =====================================================
// TAKEOFF STATE MACHINE
// =====================================================

enum TakeoffAssistState {
  STATE_MANUAL,
  STATE_GROUND_ROLL,
  STATE_ROTATION,
  STATE_CLIMB_HOLD,
  STATE_ABORT,
  STATE_COMPLETE
};

TakeoffAssistState takeoffState = STATE_MANUAL;

bool testEnabled = false;
bool lastSWAState = false;

bool isLogging = false;
bool lastSWDState = false;

bool lastSWBState = false;

String abortReason = "NONE";

unsigned long stateStartTimeMs = 0;
unsigned long throttleRampStartTimeMs = 0;
unsigned long abortStartTimeMs = 0;

int abortStartThrottleUs = THROTTLE_LOW_US;

// =====================================================
// RECEIVER RAW VALUES
// =====================================================

int rawYaw = SERVO_NEUTRAL_US;
int rawPitch = SERVO_NEUTRAL_US;
int rawThrottle = THROTTLE_LOW_US;
int rawRoll = SERVO_NEUTRAL_US;

int rawSWA = 1000;
int rawSWB = 1000;
int rawSWC = 1000;
int rawSWD = 1000;
int rawKnob1 = 1000;
int rawKnob2 = 1000;

// =====================================================
// IMU DATA
// =====================================================

float yaw = 0.0;
float yawRate = 0.0;

float pitch = 0.0;
float pitchRate = 0.0;

float roll = 0.0;
float rollRate = 0.0;

// =====================================================
// AUTO CONTROL DATA
// =====================================================

float targetYaw = 0.0;
float yawError = 0.0;
float yawCorrection = 0.0;

float targetRoll = 0.0;
float rollError = 0.0;
float rollCorrection = 0.0;

int manualNoseWheelTrim = 0;

// Hard-coded based on your test decision
float yawKp = YAW_KP_FIXED;
float yawKd = YAW_KD_FIXED;

// =====================================================
// AIRSPEED DATA
// =====================================================

int airspeedRawAdc = 0;

float airspeedAdcVoltage = 0.0;
float airspeedSensorVoltage = 0.0;
float airspeedZeroVoltage = 0.0;

float rawDynamicPressurePa = 0.0;
float filteredDynamicPressurePa = 0.0;

float airspeedMps = 0.0;
float airspeedFps = 0.0;
float airspeedMph = 0.0;

bool airspeedValid = false;

float lastValidAirspeedMph = 0.0;
unsigned long lastAirspeedValidTimeMs = 0;

// =====================================================
// TAKEOFF SETTINGS
// =====================================================

// Preview values are changed while SWB is ON
float previewRotationAirspeedMph = DEFAULT_ROTATION_AIRSPEED_MPH;
int previewMaxElevatorOffset = DEFAULT_MAX_ELEVATOR_OFFSET_US;

// Saved values are used during takeoff assist
float savedRotationAirspeedMph = DEFAULT_ROTATION_AIRSPEED_MPH;
int savedMaxElevatorOffset = DEFAULT_MAX_ELEVATOR_OFFSET_US;

float elevatorRampStartAirspeedMph = 0.0;
int airspeedElevatorOffset = 0;

// =====================================================
// OUTPUT COMMANDS
// =====================================================

int elevatorOut = SERVO_NEUTRAL_US;
int aileronOut = SERVO_NEUTRAL_US;
int rudderOut = SERVO_NEUTRAL_US;
int throttleOut = THROTTLE_LOW_US;
int noseWheelOut = SERVO_NEUTRAL_US;

// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(9600);
  delay(1000);

  Serial.println("Takeoff Assist starting...");
  Serial.println("Manual default + staged takeoff assist + abort logic");

  Wire.begin();

  analogReadResolution(12);

  if (!bno.begin()) {
    Serial.println("BNO055 init failed!");
  } else {
    Serial.println("BNO055 ready.");
    bno.setExtCrystalUse(true);
  }

  iBus.begin(Serial1);

  if (!SD.begin(chipSelect)) {
    Serial.println("SD init failed.");
  } else {
    Serial.println("SD card ready.");
  }

  servoElevator.attach(PIN_ELEVATOR);
  servoAileron.attach(PIN_AILERON);
  servoRudder.attach(PIN_RUDDER);
  escThrottle.attach(PIN_THROTTLE);
  servoNoseWheel.attach(PIN_NOSE_WHEEL);

  writeSafeOutputs();

  Serial.println("Calibrating airspeed zero...");
  calibrateAirspeedZero();

  Serial.print("Airspeed zero voltage: ");
  Serial.println(airspeedZeroVoltage, 4);

  Serial.println("Arming ESC at low throttle...");
  delay(3000);

  Serial.println("Setup complete.");
  Serial.println("SWA ON  = start takeoff assist");
  Serial.println("SWA OFF = full manual");
  Serial.println("SWB ON  = knobs preview takeoff speed/elevator");
  Serial.println("SWB OFF after ON = save takeoff settings");
  Serial.println("SWD ON  = logging");
  Serial.println("Yaw gains hard-coded: Kp=25, Kd=3");
}

// =====================================================
// LOOP
// =====================================================

void loop() {
  readReceiverInputs();

  updateImuData();
  updateAirspeedData();

  updateFieldTuning();
  updateTestSwitch();

  computeYawError();
  computeRollError();

  if (testEnabled) {
    runTakeoffAssistMode();
  } else {
    runFullManualMode();
  }

  writeOutputs();

  checkLoggingSwitch();
  logFlightData();

  printDebug();
}

// =====================================================
// STATE HELPERS
// =====================================================

void setTakeoffState(TakeoffAssistState newState) {
  takeoffState = newState;
  stateStartTimeMs = millis();

  Serial.print("STATE -> ");
  Serial.println(getStateName());
}

void enterAbort(const String &reason) {
  if (takeoffState == STATE_ABORT) {
    return;
  }

  abortReason = reason;
  abortStartTimeMs = millis();
  abortStartThrottleUs = throttleOut;

  Serial.print("ABORT: ");
  Serial.println(abortReason);

  setTakeoffState(STATE_ABORT);
}

bool controlAirspeedAvailable() {
  unsigned long now = millis();

  if (airspeedValid) {
    return true;
  }

  if (now - lastAirspeedValidTimeMs <= AIRSPEED_HOLD_LAST_VALID_MS) {
    return true;
  }

  return false;
}

float getControlAirspeedMph() {
  if (airspeedValid) {
    return airspeedMph;
  }

  return lastValidAirspeedMph;
}

bool pilotOverrideActive() {
  int yawDeflection = abs(rawYaw - SERVO_NEUTRAL_US);
  int pitchDeflection = abs(rawPitch - SERVO_NEUTRAL_US);
  int rollDeflection = abs(rawRoll - SERVO_NEUTRAL_US);

  if (yawDeflection > PILOT_OVERRIDE_YAW_US) {
    return true;
  }

  if (pitchDeflection > PILOT_OVERRIDE_PITCH_US) {
    return true;
  }

  if (rollDeflection > PILOT_OVERRIDE_ROLL_US) {
    return true;
  }

  return false;
}

// =====================================================
// CONTROL MODES
// =====================================================

void runFullManualMode() {
  throttleOut = rawThrottle;
  elevatorOut = rawPitch;
  aileronOut = rawRoll;

  rudderOut = rawYaw;
  noseWheelOut = rawYaw;

  yawCorrection = 0.0;
  rollCorrection = 0.0;
  manualNoseWheelTrim = 0;
  airspeedElevatorOffset = 0;
  abortReason = "NONE";
}

void runTakeoffAssistMode() {
  unsigned long now = millis();

  bool airspeedOkForControl = controlAirspeedAvailable();
  float controlAirspeedMph = getControlAirspeedMph();

  float absYawError = fabs(yawError);
  float absRollError = fabs(rollError);

  bool elevatorAllowed =
    airspeedOkForControl &&
    absYawError <= YAW_ALLOW_ELEVATOR_DEG &&
    absRollError <= ROLL_ALLOW_ELEVATOR_DEG;

  if (pilotOverrideActive()) {
    enterAbort("PILOT_STICK_OVERRIDE");
  }

  if (takeoffState != STATE_ABORT && takeoffState != STATE_COMPLETE) {
    if (airspeedOkForControl && controlAirspeedMph >= MIN_ABORT_CHECK_AIRSPEED_MPH) {
      if (absYawError > YAW_ABORT_DEG) {
        enterAbort("YAW_ERROR_TOO_LARGE");
      }

      if (absRollError > ROLL_ABORT_DEG) {
        enterAbort("ROLL_ERROR_TOO_LARGE");
      }
    }
  }

  if (takeoffState == STATE_ROTATION || takeoffState == STATE_CLIMB_HOLD) {
    if (absYawError > EMERGENCY_YAW_ABORT_DEG) {
      enterAbort("EMERGENCY_YAW_ERROR");
    }

    if (absRollError > EMERGENCY_ROLL_ABORT_DEG) {
      enterAbort("EMERGENCY_ROLL_ERROR");
    }
  }

  updateYawController();
  updateRollController();

  switch (takeoffState) {
    case STATE_GROUND_ROLL:
      runGroundRollState(airspeedOkForControl, controlAirspeedMph, elevatorAllowed);
      break;

    case STATE_ROTATION:
      runRotationState(airspeedOkForControl, controlAirspeedMph, elevatorAllowed);
      break;

    case STATE_CLIMB_HOLD:
      runClimbHoldState(airspeedOkForControl, controlAirspeedMph);
      break;

    case STATE_ABORT:
      runAbortState();
      break;

    case STATE_COMPLETE:
      runFullManualMode();
      break;

    default:
      runFullManualMode();
      break;
  }
}

void runGroundRollState(bool airspeedOkForControl, float controlAirspeedMph, bool elevatorAllowed) {
  unsigned long now = millis();

  throttleOut = computeThrottleRamp(now);

  if (elevatorAllowed) {
    airspeedElevatorOffset = computeTakeoffElevatorOffset(controlAirspeedMph, airspeedOkForControl);
  } else {
    airspeedElevatorOffset = 0;
  }

  elevatorOut = SERVO_NEUTRAL_US + airspeedElevatorOffset;

  // During ground roll, use nosewheel strongly and rudder lightly.
  noseWheelOut = SERVO_NEUTRAL_US + yawCorrection;
  rudderOut = SERVO_NEUTRAL_US + (int)(GROUND_RUDDER_SHARE * yawCorrection);

  // Aileron level hold is active, but limited.
  aileronOut = SERVO_NEUTRAL_US + rollCorrection;

  if (airspeedOkForControl && controlAirspeedMph >= savedRotationAirspeedMph) {
    if (fabs(yawError) <= MAX_YAW_FOR_ROTATION_DEG &&
        fabs(rollError) <= MAX_ROLL_FOR_ROTATION_DEG) {
      setTakeoffState(STATE_ROTATION);
    } else {
      enterAbort("BAD_ATTITUDE_AT_ROTATION_SPEED");
    }
  }
}

void runRotationState(bool airspeedOkForControl, float controlAirspeedMph, bool elevatorAllowed) {
  unsigned long now = millis();

  throttleOut = TAKEOFF_MAX_THROTTLE_US;

  if (elevatorAllowed) {
    airspeedElevatorOffset = computeTakeoffElevatorOffset(controlAirspeedMph, airspeedOkForControl);
  } else {
    airspeedElevatorOffset = 0;
  }

  elevatorOut = SERVO_NEUTRAL_US + airspeedElevatorOffset;

  // Once rotating, rudder does heading hold and nosewheel is centered.
  rudderOut = SERVO_NEUTRAL_US + yawCorrection;
  noseWheelOut = SERVO_NEUTRAL_US;

  aileronOut = SERVO_NEUTRAL_US + rollCorrection;

  bool rotationTimerDone = now - stateStartTimeMs >= ROTATION_MIN_TIME_MS;
  bool pitchIndicatesLiftoff = pitch >= LIFTOFF_PITCH_DEG;

  if (rotationTimerDone || pitchIndicatesLiftoff) {
    setTakeoffState(STATE_CLIMB_HOLD);
  }
}

void runClimbHoldState(bool airspeedOkForControl, float controlAirspeedMph) {
  unsigned long now = millis();

  throttleOut = TAKEOFF_MAX_THROTTLE_US;

  // Simple climb hold: keep some rotation elevator, but do not keep increasing if airspeed is invalid.
  if (airspeedOkForControl) {
    airspeedElevatorOffset = computeTakeoffElevatorOffset(controlAirspeedMph, true);
  } else {
    airspeedElevatorOffset = CLIMB_HOLD_ELEVATOR_OFFSET_US;
  }

  if (airspeedElevatorOffset < CLIMB_HOLD_ELEVATOR_OFFSET_US) {
    airspeedElevatorOffset = CLIMB_HOLD_ELEVATOR_OFFSET_US;
  }

  elevatorOut = SERVO_NEUTRAL_US + airspeedElevatorOffset;

  rudderOut = SERVO_NEUTRAL_US + yawCorrection;
  noseWheelOut = SERVO_NEUTRAL_US;

  aileronOut = SERVO_NEUTRAL_US + rollCorrection;

  if (now - stateStartTimeMs >= CLIMB_HOLD_TIME_MS) {
    Serial.println("Takeoff assist complete. Returning to manual pass-through. Flip SWA OFF to reset.");
    setTakeoffState(STATE_COMPLETE);
  }
}

void runAbortState() {
  unsigned long now = millis();

  unsigned long abortElapsed = now - abortStartTimeMs;

  float rampFraction = (float)abortElapsed / (float)ABORT_THROTTLE_RAMP_DOWN_MS;
  rampFraction = constrain(rampFraction, 0.0, 1.0);

  throttleOut = abortStartThrottleUs +
                (int)((THROTTLE_LOW_US - abortStartThrottleUs) * rampFraction);

  // Neutralize elevator during abort to avoid pulling harder into a bad attitude.
  airspeedElevatorOffset = 0;
  elevatorOut = SERVO_NEUTRAL_US;

  // Keep trying to reduce yaw/roll gently while throttle comes down.
  rudderOut = SERVO_NEUTRAL_US + yawCorrection;
  noseWheelOut = SERVO_NEUTRAL_US + yawCorrection;
  aileronOut = SERVO_NEUTRAL_US + rollCorrection;

  if (abortElapsed >= ABORT_THROTTLE_RAMP_DOWN_MS) {
    throttleOut = THROTTLE_LOW_US;
  }
}

// =====================================================
// CONTROLLERS
// =====================================================

void updateYawController() {
  yawCorrection = yawKp * yawError + yawKd * yawRate;

  yawCorrection = constrain(
    yawCorrection,
    -MAX_YAW_CORRECTION_US,
    MAX_YAW_CORRECTION_US
  );
}

void updateRollController() {
  rollCorrection = ROLL_CORRECTION_SIGN *
                   ((ROLL_KP * rollError) - (ROLL_KD * rollRate));

  rollCorrection = constrain(
    rollCorrection,
    -MAX_ROLL_CORRECTION_US,
    MAX_ROLL_CORRECTION_US
  );
}

int computeThrottleRamp(unsigned long now) {
  unsigned long elapsed = now - throttleRampStartTimeMs;

  if (elapsed >= THROTTLE_RAMP_TIME_MS) {
    return TAKEOFF_MAX_THROTTLE_US;
  }

  float fraction = (float)elapsed / (float)THROTTLE_RAMP_TIME_MS;
  fraction = constrain(fraction, 0.0, 1.0);

  int cmd = THROTTLE_LOW_US +
            (int)((TAKEOFF_MAX_THROTTLE_US - THROTTLE_LOW_US) * fraction);

  return cmd;
}

// =====================================================
// OUTPUTS
// =====================================================

void writeOutputs() {
  elevatorOut  = constrain(elevatorOut, SERVO_MIN_US, SERVO_MAX_US);
  aileronOut   = constrain(aileronOut, SERVO_MIN_US, SERVO_MAX_US);
  rudderOut    = constrain(rudderOut, RUDDER_MIN_US, RUDDER_MAX_US);
  noseWheelOut = constrain(noseWheelOut, NOSE_WHEEL_MIN_US, NOSE_WHEEL_MAX_US);
  throttleOut  = constrain(throttleOut, THROTTLE_LOW_US, THROTTLE_HIGH_US);

  servoElevator.writeMicroseconds(elevatorOut);
  servoAileron.writeMicroseconds(aileronOut);
  servoRudder.writeMicroseconds(rudderOut);
  servoNoseWheel.writeMicroseconds(noseWheelOut);
  escThrottle.writeMicroseconds(throttleOut);
}

void writeSafeOutputs() {
  elevatorOut = SERVO_NEUTRAL_US;
  aileronOut = SERVO_NEUTRAL_US;
  rudderOut = SERVO_NEUTRAL_US;
  noseWheelOut = SERVO_NEUTRAL_US;
  throttleOut = THROTTLE_LOW_US;

  writeOutputs();
}

// =====================================================
// MODE / STATE NAMES
// =====================================================

String getModeName() {
  if (!testEnabled) {
    return "FULL_MANUAL";
  }

  return "TAKEOFF_ASSIST";
}

String getStateName() {
  switch (takeoffState) {
    case STATE_MANUAL:
      return "MANUAL";
    case STATE_GROUND_ROLL:
      return "GROUND_ROLL";
    case STATE_ROTATION:
      return "ROTATION";
    case STATE_CLIMB_HOLD:
      return "CLIMB_HOLD";
    case STATE_ABORT:
      return "ABORT";
    case STATE_COMPLETE:
      return "COMPLETE";
    default:
      return "UNKNOWN";
  }
}

// =====================================================
// DEBUG
// =====================================================

void printDebug() {
  static unsigned long lastPrintTime = 0;
  unsigned long now = millis();

  if (now - lastPrintTime < DEBUG_PRINT_INTERVAL_MS) {
    return;
  }

  lastPrintTime = now;

  bool swbOn = rawSWB > 1800;

  Serial.print("Mode: ");
  Serial.print(getModeName());

  Serial.print(" | State: ");
  Serial.print(getStateName());

  Serial.print(" | SWB setup: ");
  Serial.print(swbOn ? "ON" : "OFF");

  Serial.print(" | Air mph: ");
  Serial.print(airspeedMph);

  Serial.print(" | Valid: ");
  Serial.print(airspeedValid ? 1 : 0);

  Serial.print(" | RotMph: ");
  Serial.print(savedRotationAirspeedMph);

  Serial.print(" | RampStart: ");
  Serial.print(elevatorRampStartAirspeedMph);

  Serial.print(" | ElevOffset: ");
  Serial.print(airspeedElevatorOffset);

  Serial.print(" | YawErr: ");
  Serial.print(yawError);

  Serial.print(" | RollErr: ");
  Serial.print(rollError);

  Serial.print(" | YawCorr: ");
  Serial.print(yawCorrection);

  Serial.print(" | RollCorr: ");
  Serial.print(rollCorrection);

  Serial.print(" | Thr: ");
  Serial.print(throttleOut);

  Serial.print(" | Abort: ");
  Serial.println(abortReason);
}