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
  rawSWB = readIbusSafe(CH_SWB, 1000);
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

  // Same orientation assumption as your previous code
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
// KNOB / SWITCH HANDLING
// =====================================================

void updateKnobPreviews() {
  previewYawKp = mapFloat(
    rawKnob1,
    1000,
    2000,
    YAW_KP_MIN,
    YAW_KP_MAX
  );

  previewYawKd = mapFloat(
    rawKnob2,
    1000,
    2000,
    YAW_KD_MIN,
    YAW_KD_MAX
  );

  previewYawKp = constrain(previewYawKp, YAW_KP_MIN, YAW_KP_MAX);
  previewYawKd = constrain(previewYawKd, YAW_KD_MIN, YAW_KD_MAX);
}

void updateTestSwitch() {
  bool swaOn = rawSWA > 1800;

  // SWA rising edge
  if (swaOn && !lastSWAState) {
    testEnabled = true;

    savedYawKp = previewYawKp;
    savedYawKd = previewYawKd;

    targetYaw = yaw;
    yawError = 0.0;
    yawCorrection = 0.0;

    throttleCutLatched = false;
    abortReason = "NONE";

    Serial.println("STEERING CONSTANTS TEST ENABLED");
    Serial.print("Captured target yaw: ");
    Serial.println(targetYaw);

    Serial.print("Saved yaw Kp: ");
    Serial.println(savedYawKp);

    Serial.print("Saved yaw Kd: ");
    Serial.println(savedYawKd);
  }

  // SWA falling edge
  if (!swaOn && lastSWAState) {
    testEnabled = false;

    targetYaw = yaw;
    yawError = 0.0;
    yawCorrection = 0.0;

    throttleCutLatched = false;
    abortReason = "NONE";

    Serial.println("STEERING CONSTANTS TEST DISABLED - FULL MANUAL");
  }

  lastSWAState = swaOn;
}