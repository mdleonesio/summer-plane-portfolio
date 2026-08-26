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
// TEST STATE
// =====================================================

bool testEnabled = false;
bool lastSWAState = false;

bool throttleCutLatched = false;

bool isLogging = false;
bool lastSWDState = false;

String abortReason = "NONE";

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
// STEERING CONTROL DATA
// =====================================================

float targetYaw = 0.0;
float yawError = 0.0;
float yawCorrection = 0.0;

float previewYawKp = DEFAULT_YAW_KP;
float previewYawKd = DEFAULT_YAW_KD;

float savedYawKp = DEFAULT_YAW_KP;
float savedYawKd = DEFAULT_YAW_KD;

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

  Serial.println("SteeringConstants starting...");
  Serial.println("Manual throttle + nosewheel yaw hold + yaw-error throttle cut");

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
  Serial.println("SWA ON  = steering constants test");
  Serial.println("SWA OFF = full manual");
  Serial.println("SWD ON  = logging");
  Serial.println("Knob1 = yaw Kp preview");
  Serial.println("Knob2 = yaw Kd preview");
  Serial.println("Kp/Kd are latched when SWA is flipped ON");
}

// =====================================================
// LOOP
// =====================================================

void loop() {
  readReceiverInputs();

  updateImuData();
  updateAirspeedData();

  updateKnobPreviews();
  updateTestSwitch();

  computeYawError();

  if (testEnabled) {
    runSteeringConstantsMode();
  } else {
    runFullManualMode();
  }

  writeOutputs();

  checkLoggingSwitch();
  logFlightData();

  printDebug();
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
  throttleCutLatched = false;
  abortReason = "NONE";
}

void runSteeringConstantsMode() {
  throttleOut = rawThrottle;
  elevatorOut = rawPitch;
  aileronOut = rawRoll;

  // Rudder stays fully manual.
  rudderOut = rawYaw;

  updateYawController();

  // Nosewheel only gets the steering controller.
  noseWheelOut = SERVO_NEUTRAL_US + (int)yawCorrection;

  // Safety throttle cut.
  // Once triggered, it stays cut until SWA is turned OFF.
  if (fabs(yawError) >= YAW_THROTTLE_CUT_DEG) {
    throttleCutLatched = true;
    abortReason = "YAW_ERROR_THROTTLE_CUT";
  }

  if (throttleCutLatched) {
    throttleOut = THROTTLE_LOW_US;
  }
}

// =====================================================
// CONTROLLERS
// =====================================================

void updateYawController() {
  yawCorrection = YAW_CORRECTION_SIGN *
                  ((savedYawKp * yawError) + (savedYawKd * yawRate));

  yawCorrection = constrain(
    yawCorrection,
    -MAX_YAW_CORRECTION_US,
    MAX_YAW_CORRECTION_US
  );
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
// MODE NAME
// =====================================================

String getModeName() {
  if (!testEnabled) {
    return "FULL_MANUAL";
  }

  if (throttleCutLatched) {
    return "STEERING_CONSTANTS_CUT";
  }

  return "STEERING_CONSTANTS";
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

  Serial.print("Mode: ");
  Serial.print(getModeName());

  Serial.print(" | Air mph: ");
  Serial.print(airspeedMph);

  Serial.print(" | Valid: ");
  Serial.print(airspeedValid ? 1 : 0);

  Serial.print(" | Kp: ");
  Serial.print(savedYawKp);

  Serial.print(" | Kd: ");
  Serial.print(savedYawKd);

  Serial.print(" | PreviewKp: ");
  Serial.print(previewYawKp);

  Serial.print(" | PreviewKd: ");
  Serial.print(previewYawKd);

  Serial.print(" | Yaw: ");
  Serial.print(yaw);

  Serial.print(" | TargetYaw: ");
  Serial.print(targetYaw);

  Serial.print(" | YawErr: ");
  Serial.print(yawError);

  Serial.print(" | YawRate: ");
  Serial.print(yawRate);

  Serial.print(" | YawCorr: ");
  Serial.print(yawCorrection);

  Serial.print(" | Nose: ");
  Serial.print(noseWheelOut);

  Serial.print(" | ThrRaw: ");
  Serial.print(rawThrottle);

  Serial.print(" | ThrOut: ");
  Serial.print(throttleOut);

  Serial.print(" | Cut: ");
  Serial.print(throttleCutLatched ? 1 : 0);

  Serial.print(" | Abort: ");
  Serial.println(abortReason);
}