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

// =====================================================
// IMU HELPERS
// =====================================================

void updateImuData() {
  imu::Vector<3> euler = bno.getVector(Adafruit_BNO055::VECTOR_EULER);
  imu::Vector<3> gyro  = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);

  yaw = euler.x();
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

// =====================================================
// SWITCH / KNOB HANDLING
// =====================================================

void updateSteeringSwitch() {
  bool swaOn = readIbusSafe(CH_SWA, 1000) > 1800;

  // Switch just turned ON
  if (swaOn && !lastSWAState) {
    steeringEnabled = true;

    // Capture new desired heading every time SWA is flipped on
    targetYaw = yaw;
    yawError = 0;

    Serial.println("AUTO STEERING ENABLED");
    Serial.print("New target yaw: ");
    Serial.println(targetYaw);
  }

  // Switch just turned OFF
  if (!swaOn && lastSWAState) {
    steeringEnabled = false;

    // Clear target/error so next switch-on starts fresh
    targetYaw = yaw;
    yawError = 0;

    Serial.println("AUTO STEERING DISABLED - MANUAL MODE");
  }

  lastSWAState = swaOn;
}

void updateTuningFromKnobs() {
  int knob1 = readIbusSafe(CH_KNOB1, 1000);

  // Stronger gain range for visible nose wheel movement
  liveYawKp = mapFloat(knob1, 1000, 2000, 0.0, 20.0);

  // Start with no derivative damping for now.
  // This makes behavior easier to see.
  liveYawKd = 0.0;

  // Full available steering range
  liveRudderRange = 500;
}

// =====================================================
// MODES
// =====================================================

void runManualMode() {
  elevatorOut = readIbusSafe(CH_PITCH, SERVO_NEUTRAL_US);
  aileronOut  = readIbusSafe(CH_ROLL, SERVO_NEUTRAL_US);
  rudderOut   = readIbusSafe(CH_YAW, SERVO_NEUTRAL_US);
  throttleOut = readIbusSafe(CH_THROTTLE, THROTTLE_LOW_US);

  // Keep throttle capped during this test sketch.
  throttleOut = constrain(
    throttleOut,
    THROTTLE_LOW_US,
    GROUND_TEST_THROTTLE_MAX_US
  );
}

void runAutoGroundSteering() {
  // Throttle still comes from normal throttle stick, but capped
  throttleOut = readIbusSafe(CH_THROTTLE, THROTTLE_LOW_US);
  throttleOut = constrain(
    throttleOut,
    THROTTLE_LOW_US,
    GROUND_TEST_THROTTLE_MAX_US
  );

  // Keep elevator and aileron neutral for this ground test
  elevatorOut = SERVO_NEUTRAL_US;
  aileronOut = SERVO_NEUTRAL_US;

  // Heading error
  yawError = headingErrorDeg(targetYaw, yaw);

  // Simple P control for now
  float correction = liveYawKp * yawError;

  int autoRudder = SERVO_NEUTRAL_US + correction;

  // Manual rudder stick override/trim
  // For now allow big manual input so you can move the wheel clearly.
  int rudderStick = readIbusSafe(CH_YAW, SERVO_NEUTRAL_US);
  int manualTrim = map(
    rudderStick,
    1000,
    2000,
    -300,
    300
  );

  rudderOut = autoRudder + manualTrim;

  // No tight ground limit for now.
  // Full servo range.
  rudderOut = constrain(
    rudderOut,
    SERVO_MIN_US,
    SERVO_MAX_US
  );
}
// =====================================================
// OUTPUTS
// =====================================================

void writeOutputs() {
  elevatorOut = constrain(elevatorOut, SERVO_MIN_US, SERVO_MAX_US);
  aileronOut  = constrain(aileronOut, SERVO_MIN_US, SERVO_MAX_US);
  rudderOut   = constrain(rudderOut, SERVO_MIN_US, SERVO_MAX_US);
  throttleOut = constrain(throttleOut, THROTTLE_LOW_US, GROUND_TEST_THROTTLE_MAX_US);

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
  Serial.print(steeringEnabled ? "AUTO_STEER" : "MANUAL");

  Serial.print(" | Yaw: ");
  Serial.print(yaw);

  Serial.print(" | Target: ");
  Serial.print(targetYaw);

  Serial.print(" | Error: ");
  Serial.print(yawError);

  Serial.print(" | Kp: ");
  Serial.print(liveYawKp);

  Serial.print(" | Range: ");
  Serial.print(liveRudderRange);

  Serial.print(" | Rudder: ");
  Serial.print(rudderOut);

  Serial.print(" | Throttle: ");
  Serial.println(throttleOut);
}