// =====================================================
// RECEIVER HELPERS
// =====================================================

int readIbusSafe(int channel, int fallback) {
  int value = iBus.readChannel(channel);

  if (value < 900 || value > 2100) {
    return fallback;
  }

  return value;
}

float mapFloat(float x, float inMin, float inMax, float outMin, float outMax) {
  return (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}

void readReceiverInputs() {
  rawYaw      = readIbusSafe(CH_YAW, SERVO_NEUTRAL_US);
  rawPitch    = readIbusSafe(CH_PITCH, SERVO_NEUTRAL_US);
  rawThrottle = readIbusSafe(CH_THROTTLE, THROTTLE_LOW_US);
  rawRoll     = readIbusSafe(CH_ROLL, SERVO_NEUTRAL_US);

  rawSWA = readIbusSafe(CH_SWA, 1000);
  rawSWC = readIbusSafe(CH_SWC, 1000);
  rawSWD = readIbusSafe(CH_SWD, 1000);

  rawKnob1 = readIbusSafe(CH_KNOB1, 1000);
  rawKnob2 = readIbusSafe(CH_KNOB2, 1000);
}

// =====================================================
// IMU HELPERS
// =====================================================

void updateImuData() {
  imu::Vector<3> euler = bno.getVector(Adafruit_BNO055::VECTOR_EULER);
  imu::Vector<3> gyro  = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);

  yaw = euler.x();

  // Same orientation assumption as before
  pitch = -euler.z();
  roll = euler.y();

  pitchRate = gyro.x();
  rollRate = gyro.y();
  yawRate = gyro.z();
}

float headingErrorDeg(float target, float current) {
  float error = target - current;

  if (error > 180.0) {
    error -= 360.0;
  }

  if (error < -180.0) {
    error += 360.0;
  }

  return error;
}

void computeYawError() {
  yawError = headingErrorDeg(targetYaw, yaw);
}

// =====================================================
// SWITCH HANDLING
// =====================================================

void updateTestSwitch() {
  bool swaOn = rawSWA > 1800;

  if (swaOn && !lastSWAState) {
    testEnabled = true;

    targetYaw = yaw;
    yawError = 0.0;
    yawCorrection = 0.0;

    Serial.println("TRUE AIRSPEED TEST ENABLED");
    Serial.print("Captured target yaw: ");
    Serial.println(targetYaw);
  }

  if (!swaOn && lastSWAState) {
    testEnabled = false;

    targetYaw = yaw;
    yawError = 0.0;
    yawCorrection = 0.0;

    Serial.println("TRUE AIRSPEED TEST DISABLED - FULL MANUAL");
  }

  lastSWAState = swaOn;
}

// =====================================================
// CONTROL MODES
// =====================================================

void runFullManualMode() {
  bool swcRudderMode = rawSWC > 1800;

  throttleOut = rawThrottle;
  elevatorOut = rawPitch;
  aileronOut = rawRoll;

  yawCorrection = 0.0;
  manualNoseWheelTrim = 0;
  airspeedElevatorOffset = 0;

  if (swcRudderMode) {
    // SWC on: yaw stick controls rudder
    rudderOut = rawYaw;
    noseWheelOut = SERVO_NEUTRAL_US;
  } else {
    // SWC off: yaw stick controls nose wheel
    rudderOut = SERVO_NEUTRAL_US;
    noseWheelOut = rawYaw;
  }
}

void runTrueAirspeedTestMode() {
  bool swcRudderMode = rawSWC > 1800;

  throttleOut = rawThrottle;
  aileronOut = rawRoll;

  // Airspeed elevator test adds elevator-up offset to manual elevator
  airspeedElevatorOffset = computeAirspeedElevatorOffset();
  elevatorOut = rawPitch + airspeedElevatorOffset;

  // Auto steering controls nose wheel to hold captured target yaw
  yawCorrection = YAW_KP_FIXED * yawError + YAW_KD_FIXED * yawRate;

  int autoNoseWheel = SERVO_NEUTRAL_US + yawCorrection;

  manualNoseWheelTrim = map(
    rawYaw,
    1000,
    2000,
    -MANUAL_NOSE_WHEEL_TRIM_MAX_US,
    MANUAL_NOSE_WHEEL_TRIM_MAX_US
  );

  noseWheelOut = autoNoseWheel + manualNoseWheelTrim;

  noseWheelOut = constrain(
    noseWheelOut,
    NOSE_WHEEL_MIN_US,
    NOSE_WHEEL_MAX_US
  );

  // Rudder handling during test:
  // SWC on lets yaw stick also move rudder.
  // SWC off keeps rudder centered while nose wheel auto-steers.
  if (swcRudderMode) {
    rudderOut = rawYaw;
  } else {
    rudderOut = SERVO_NEUTRAL_US;
  }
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
  if (testEnabled) {
    return "TRUE_AIRSPEED_TEST";
  }

  return "FULL_MANUAL";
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

  Serial.print(" | Start: ");
  Serial.print(testStartAirspeedMph);

  Serial.print(" | Full: ");
  Serial.print(testFullAirspeedMph);

  Serial.print(" | ElevOffset: ");
  Serial.print(airspeedElevatorOffset);

  Serial.print(" | Yaw: ");
  Serial.print(yaw);

  Serial.print(" | TargetYaw: ");
  Serial.print(targetYaw);

  Serial.print(" | YawErr: ");
  Serial.print(yawError);

  Serial.print(" | YawCorr: ");
  Serial.print(yawCorrection);

  Serial.print(" | NoseWheel: ");
  Serial.print(noseWheelOut);

  Serial.print(" | Rudder: ");
  Serial.print(rudderOut);

  Serial.print(" | Thr: ");
  Serial.println(throttleOut);
}