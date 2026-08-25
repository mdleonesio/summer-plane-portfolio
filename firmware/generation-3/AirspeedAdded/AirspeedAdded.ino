#include <Servo.h>
#include <IBusBM.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <SD.h>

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

File logFile;

// =====================================================
// MODE / SWITCH STATE
// =====================================================

bool steeringEnabled = false;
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
// AIRSPEED DATA
// =====================================================

int airspeedRawAdc = 0;

float airspeedAdcVoltage = 0.0;
float airspeedSensorVoltage = 0.0;

float airspeedZeroVoltage = 2.5;

float rawDynamicPressurePa = 0.0;
float filteredDynamicPressurePa = 0.0;

float airspeedMps = 0.0;
float airspeedFps = 0.0;
float airspeedMph = 0.0;

bool airspeedFilterInitialized = false;

// =====================================================
// AUTO STEERING DATA
// =====================================================

float targetYaw = 0.0;
float yawError = 0.0;

float liveYawKp = 0.0;
float liveYawKd = 0.0;

float yawCorrection = 0.0;

// =====================================================
// OUTPUT COMMANDS
// =====================================================

int elevatorOut = SERVO_NEUTRAL_US;
int aileronOut = SERVO_NEUTRAL_US;
int rudderOut = SERVO_NEUTRAL_US;
int throttleOut = THROTTLE_LOW_US;

int manualRudderTrim = 0;

// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(9600);
  delay(1000);

  Serial.println("Flight Logger + Auto Steering + Filtered Airspeed starting...");

  Wire.begin();

  analogReadResolution(AIRSPEED_ADC_BITS);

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

  writeSafeOutputs();

  Serial.println("Arming ESC at low throttle...");
  delay(3000);

  calibrateAirspeedZero();

  Serial.println("Setup complete.");
  Serial.println("SWA = auto steering enable / capture target yaw");
  Serial.println("SWD = logging enable");
  Serial.println("Knob 1 = steering Kp");
  Serial.println("Knob 2 = steering Kd");
  Serial.println("Manual throttle/elevator/aileron always active.");
  Serial.println("Airspeed is filtered and logging only. It does not control anything yet.");
}

// =====================================================
// LOOP
// =====================================================

void loop() {
  readReceiverInputs();
  updateImuData();
  updateAirspeedData();
  updateGainsFromKnobs();
  updateSteeringSwitch();

  computeYawError();

  if (steeringEnabled) {
    runAutoSteeringWithManualFlight();
  } else {
    runFullManualMode();
  }

  writeOutputs();

  checkLoggingSwitch();
  logFlightData();

  printDebug();
}