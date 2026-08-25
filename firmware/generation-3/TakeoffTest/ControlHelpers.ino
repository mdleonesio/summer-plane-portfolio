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

void computeRollError() {
  rollError = targetRoll - roll;
}

// =====================================================
// FIELD TUNING
// =====================================================

void updateFieldTuning() {
  bool swbOn = rawSWB > 1800;

  if (swbOn) {
    previewRotationAirspeedMph = mapFloat(
      rawKnob1,
      1000,
      2000,
      ROTATION_AIRSPEED_MIN_MPH,
      ROTATION_AIRSPEED_MAX_MPH
    );

    previewMaxElevatorOffset = (int)mapFloat(
      rawKnob2,
      1000,
      2000,
      TAKEOFF_MAX_ELEVATOR_MIN_OFFSET_US,
      TAKEOFF_MAX_ELEVATOR_MAX_OFFSET_US
    );
  }

  // SWB ON -> OFF saves takeoff settings
  if (!swbOn && lastSWBState) {
    savedRotationAirspeedMph = previewRotationAirspeedMph;
    savedMaxElevatorOffset = previewMaxElevatorOffset;

    Serial.println("TAKEOFF SETTINGS SAVED");
    Serial.print("Saved rotation airspeed mph: ");
    Serial.println(savedRotationAirspeedMph);
    Serial.print("Saved max elevator offset us: ");
    Serial.println(savedMaxElevatorOffset);
  }

  lastSWBState = swbOn;
}

// =====================================================
// SWITCH HANDLING
// =====================================================

void updateTestSwitch() {
  bool swaOn = rawSWA > 1800;

  if (swaOn && !lastSWAState) {
    testEnabled = true;

    targetYaw = yaw;
    targetRoll = roll;

    yawError = 0.0;
    rollError = 0.0;

    yawCorrection = 0.0;
    rollCorrection = 0.0;

    airspeedElevatorOffset = 0;
    abortReason = "NONE";

    throttleRampStartTimeMs = millis();

    Serial.println("TAKEOFF ASSIST ENABLED");
    Serial.print("Captured target yaw: ");
    Serial.println(targetYaw);
    Serial.print("Captured target roll: ");
    Serial.println(targetRoll);

    setTakeoffState(STATE_GROUND_ROLL);
  }

  if (!swaOn && lastSWAState) {
    testEnabled = false;

    targetYaw = yaw;
    targetRoll = roll;

    yawError = 0.0;
    rollError = 0.0;

    yawCorrection = 0.0;
    rollCorrection = 0.0;

    airspeedElevatorOffset = 0;
    abortReason = "NONE";

    setTakeoffState(STATE_MANUAL);

    Serial.println("TAKEOFF ASSIST DISABLED - FULL MANUAL");
  }

  lastSWAState = swaOn;
}