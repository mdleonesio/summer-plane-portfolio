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

  // Same orientation assumption as your original code.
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
// LIVE GAIN UPDATE
// =====================================================

void updateGainsFromKnobs() {
  liveYawKp = mapFloat(
    rawKnob1,
    1000,
    2000,
    YAW_KP_MIN,
    YAW_KP_MAX
  );

  liveYawKd = mapFloat(
    rawKnob2,
    1000,
    2000,
    YAW_KD_MIN,
    YAW_KD_MAX
  );
}

// =====================================================
// SWITCH HANDLING
// =====================================================

void updateSteeringSwitch() {
  bool swaOn = rawSWA > 1800;

  // Switch just turned ON
  if (swaOn && !lastSWAState) {
    steeringEnabled = true;

    // Capture fresh target yaw every time SWA is flipped on
    targetYaw = yaw;
    yawError = 0.0;

    Serial.println("AUTO STEERING ENABLED");
    Serial.print("New target yaw: ");
    Serial.println(targetYaw);
  }

  // Switch just turned OFF
  if (!swaOn && lastSWAState) {
    steeringEnabled = false;

    // Set target yaw to current yaw to avoid stale yaw error in manual logs
    targetYaw = yaw;
    yawError = 0.0;

    Serial.println("AUTO STEERING DISABLED - FULL MANUAL");
  }

  lastSWAState = swaOn;
}

// =====================================================
// CONTROL MODES
// =====================================================

void runFullManualMode() {
  throttleOut = rawThrottle;
  elevatorOut = rawPitch;
  aileronOut = rawRoll;
  rudderOut = rawYaw;

  yawCorrection = 0.0;
  manualRudderTrim = 0;
}

void runAutoSteeringWithManualFlight() {
  // These remain fully manual even when SWA is on
  throttleOut = rawThrottle;
  elevatorOut = rawPitch;
  aileronOut = rawRoll;

  // Auto steering only replaces rudder/nose wheel output
  yawCorrection = liveYawKp * yawError + liveYawKd * yawRate;

  int autoRudder = SERVO_NEUTRAL_US + yawCorrection;

  // Rudder stick still adds a small trim/override
  manualRudderTrim = map(
    rawYaw,
    1000,
    2000,
    -MANUAL_RUDDER_TRIM_MAX_US,
    MANUAL_RUDDER_TRIM_MAX_US
  );

  rudderOut = autoRudder + manualRudderTrim;

  rudderOut = constrain(
    rudderOut,
    RUDDER_MIN_US,
    RUDDER_MAX_US
  );
}

// =====================================================
// OUTPUTS
// =====================================================

void writeOutputs() {
  elevatorOut = constrain(elevatorOut, SERVO_MIN_US, SERVO_MAX_US);
  aileronOut  = constrain(aileronOut, SERVO_MIN_US, SERVO_MAX_US);
  rudderOut   = constrain(rudderOut, SERVO_MIN_US, SERVO_MAX_US);
  throttleOut = constrain(throttleOut, THROTTLE_LOW_US, THROTTLE_HIGH_US);

  servoElevator.writeMicroseconds(elevatorOut);
  servoAileron.writeMicroseconds(aileronOut);
  servoRudder.writeMicroseconds(rudderOut);
  escThrottle.writeMicroseconds(throttleOut);
}

void writeSafeOutputs() {
  elevatorOut = SERVO_NEUTRAL_US;
  aileronOut = SERVO_NEUTRAL_US;
  rudderOut = SERVO_NEUTRAL_US;
  throttleOut = THROTTLE_LOW_US;

  writeOutputs();
}

// =====================================================
// MODE NAME
// =====================================================

String getModeName() {
  if (steeringEnabled) {
    return "AUTO_STEER_MANUAL_FLIGHT";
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

  Serial.print(" | Yaw: ");
  Serial.print(yaw);

  Serial.print(" | TargetYaw: ");
  Serial.print(targetYaw);

  Serial.print(" | YawErr: ");
  Serial.print(yawError);

  Serial.print(" | Pitch: ");
  Serial.print(pitch);

  Serial.print(" | Roll: ");
  Serial.print(roll);

  Serial.print(" | Kp: ");
  Serial.print(liveYawKp);

  Serial.print(" | Kd: ");
  Serial.print(liveYawKd);

  Serial.print(" | Raw q Pa: ");
  Serial.print(rawDynamicPressurePa);

  Serial.print(" | Filt q Pa: ");
  Serial.print(filteredDynamicPressurePa);

  Serial.print(" | Airspeed mph: ");
  Serial.print(airspeedMph);

  Serial.print(" | RudderOut: ");
  Serial.print(rudderOut);

  Serial.print(" | ThrOut: ");
  Serial.println(throttleOut);
}