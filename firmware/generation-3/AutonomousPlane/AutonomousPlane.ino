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

File logFile;
Adafruit_BNO055 bno = Adafruit_BNO055(55);
IBusBM iBus;

Servo servoPitch;
Servo servoRoll;
Servo servoYaw;
Servo throttle;

// =====================================================
// MISSION STATE
// =====================================================

MissionPhase currentPhase = IDLE;

unsigned long missionStartTime = 0;
unsigned long phaseStartTime = 0;

unsigned long throttleRampDuration = 3000;
unsigned long climbDuration = 8000;
unsigned long levelOutDuration = 5000;

bool takeoffYawInit = false;
float targetYaw = 0;

// =====================================================
// ROTATE STATE
// =====================================================

bool elevatorRampStarted = false;
bool elevatorFrozen = false;

unsigned long elevatorRampStartTime = 0;
unsigned long freezeStartTime = 0;

int frozenElevator = SERVO_NEUTRAL_US;

// =====================================================
// SENSOR VALUES
// =====================================================

float pitch = 0;
float pitchRate = 0;

float roll = 0;
float rollRate = 0;

float yaw = 0;
float yawRate = 0;

// =====================================================
// OUTPUT VALUES
// =====================================================

int rollOut = SERVO_NEUTRAL_US;
int pitchOut = SERVO_NEUTRAL_US;
int yawOut = SERVO_NEUTRAL_US;
int throttleOut = THROTTLE_LOW_US;

// =====================================================
// LOGGING STATE
// =====================================================

bool isLogging = false;
bool lastSWDState = false;

// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(9600);
  delay(1000);

  Serial.println("Booting autonomous plane controller...");

  if (!SD.begin(chipSelect)) {
    Serial.println("SD init failed!");
  } else {
    Serial.println("SD card ready.");
  }

  Wire.begin();

  if (!bno.begin()) {
    Serial.println("BNO055 init failed!");
  } else {
    Serial.println("BNO055 ready.");
    bno.setExtCrystalUse(true);
  }

  iBus.begin(Serial1);

  servoPitch.attach(pinPitch);
  servoRoll.attach(pinRoll);
  servoYaw.attach(pinYaw);
  throttle.attach(pinThrottle);

  writeSafeOutputs();

  Serial.println("Arming ESC...");
  delay(3000);

  Serial.println("Setup complete.");
}

// =====================================================
// LOOP
// =====================================================

void loop() {
  updateMissionState();
  runMission();
  writeOutputs();
  checkLoggingSwitch();
  logFlightData();
}

// =====================================================
// OUTPUT WRITING
// =====================================================

void writeOutputs() {
  pitchOut = constrain(pitchOut, SERVO_MIN_US, SERVO_MAX_US);
  rollOut = constrain(rollOut, SERVO_MIN_US, SERVO_MAX_US);
  yawOut = constrain(yawOut, SERVO_MIN_US, SERVO_MAX_US);
  throttleOut = constrain(throttleOut, THROTTLE_LOW_US, THROTTLE_HIGH_US);

  servoPitch.writeMicroseconds(pitchOut);
  servoRoll.writeMicroseconds(rollOut);
  servoYaw.writeMicroseconds(yawOut);
  throttle.writeMicroseconds(throttleOut);
}

void writeSafeOutputs() {
  pitchOut = SERVO_NEUTRAL_US;
  rollOut = SERVO_NEUTRAL_US;
  yawOut = SERVO_NEUTRAL_US;
  throttleOut = THROTTLE_LOW_US;

  writeOutputs();
}