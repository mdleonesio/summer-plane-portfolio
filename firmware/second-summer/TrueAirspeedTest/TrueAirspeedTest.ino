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
// MODE / SWITCH STATE
// =====================================================

bool testEnabled = false;
bool lastSWAState = false;

bool isLogging = false;
bool lastSWDState = false;

// =====================================================
// RECEIVER RAW VALUES
// =====================================================

int rawYaw = SERVO_NEUTRAL_US;
int rawPitch = SERVO_NEUTRAL_US;
int rawThrottle = THROTTLE_LOW_US;
int rawRoll = SERVO_NEUTRAL_US;

int rawSWA = 1000;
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
// AUTO STEERING DATA
// =====================================================

float targetYaw = 0.0;
float yawError = 0.0;

float yawCorrection = 0.0;
int manualNoseWheelTrim = 0;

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

float testStartAirspeedMph = 0.0;
float testFullAirspeedMph = 0.0;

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

  Serial.println("True Airspeed Test starting...");
  Serial.println("Airspeed elevator test + auto steering");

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
  Serial.println("SWA = enable airspeed elevator test + auto steering");
  Serial.println("SWC = yaw stick mode: OFF nose wheel / ON rudder");
  Serial.println("SWD = logging enable");
  Serial.println("Knob 1 = test start airspeed");
  Serial.println("Knob 2 = test full airspeed");
  Serial.println("Auto steering gains fixed: Kp = 36, Kd = 4");
}

// =====================================================
// LOOP
// =====================================================

void loop() {
  Serial.println("LOOP RUNNING");
  delay(500);
  readReceiverInputs();

  updateImuData();
  updateAirspeedData();
  updateAirspeedTestKnobs();

  updateTestSwitch();
  computeYawError();

  if (testEnabled) {
    runTrueAirspeedTestMode();
  } else {
    runFullManualMode();
  }

  writeOutputs();

  checkLoggingSwitch();
  logFlightData();

  printDebug();
}