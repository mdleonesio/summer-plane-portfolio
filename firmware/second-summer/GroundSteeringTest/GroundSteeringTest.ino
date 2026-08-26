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
// STATE
// =====================================================

bool steeringEnabled = false;
bool lastSWAState = false;

bool isLogging = false;
bool lastSWDState = false;

float targetYaw = 0.0;

float yaw = 0.0;
float yawRate = 0.0;
float yawError = 0.0;

// Output commands
int elevatorOut = SERVO_NEUTRAL_US;
int aileronOut = SERVO_NEUTRAL_US;
int rudderOut = SERVO_NEUTRAL_US;
int throttleOut = THROTTLE_LOW_US;

// Live tuning values
float liveYawKp = 0.0;
float liveYawKd = 0.0;
int liveRudderRange = 25;

// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(9600);
  delay(1000);

  Serial.println("Ground Steering Test starting...");

  Wire.begin();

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

  Serial.println("Setup complete.");
  Serial.println("SWA = auto steering enable");
  Serial.println("SWD = logging enable");
  Serial.println("Throttle stick = throttle, capped");
  Serial.println("Knob1 = yaw Kp");
  Serial.println("Knob2 = rudder/nosewheel range");
}

// =====================================================
// LOOP
// =====================================================

void loop() {
  updateImuData();
  updateTuningFromKnobs();
  updateSteeringSwitch();

  if (steeringEnabled) {
    runAutoGroundSteering();
  } else {
    runManualMode();
  }

  writeOutputs();

  checkLoggingSwitch();
  logGroundData();

  printDebug();
}