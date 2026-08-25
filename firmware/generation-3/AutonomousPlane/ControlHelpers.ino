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

// =====================================================
// IMU HELPERS
// =====================================================

void updateImuData() {
  imu::Vector<3> euler = bno.getVector(Adafruit_BNO055::VECTOR_EULER);
  imu::Vector<3> gyro  = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);

  yaw = euler.x();

  // Your old code used -euler.z() for pitch.
  // Keep this unless your BNO055 mounting changes.
  pitch = -euler.z();

  // This may need sign checking depending on the BNO055 orientation.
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

// =====================================================
// CONTROL COMMANDS
// =====================================================

int pitchHoldCommand(float targetPitchDeg) {
  float error = targetPitchDeg - pitch;

  float correction = pitchKp * error - pitchKd * pitchRate;

  // Lower elevator pulse is assumed to mean nose-up.
  int command = SERVO_NEUTRAL_US - correction;

  return constrain(command, ELEVATOR_NOSE_UP_US, ELEVATOR_NOSE_DOWN_US);
}

int rollLevelCommand() {
  float error = TARGET_ROLL_DEG - roll;

  float correction = rollKp * error - rollKd * rollRate;

  int command = SERVO_NEUTRAL_US + correction;

  return constrain(command, AILERON_LEFT_US, AILERON_RIGHT_US);
}

int yawHoldCommandGround() {
  float error = headingErrorDeg(targetYaw, yaw);

  float correction = yawKpGround * error - yawKdGround * yawRate;

  int command = SERVO_NEUTRAL_US + correction;

  return constrain(command, RUDDER_GROUND_MIN_US, RUDDER_GROUND_MAX_US);
}

int yawHoldCommandFlight() {
  float error = headingErrorDeg(targetYaw, yaw);

  float correction = yawKpFlight * error - yawKdFlight * yawRate;

  int command = SERVO_NEUTRAL_US + correction;

  return constrain(command, RUDDER_FLIGHT_MIN_US, RUDDER_FLIGHT_MAX_US);
}

// =====================================================
// PHASE NAME HELPER
// =====================================================

String getPhaseName() {
  switch (currentPhase) {
    case IDLE:
      return "IDLE";

    case GROUND_ROLL:
      return "GROUND_ROLL";

    case ROTATE:
      return "ROTATE";

    case CLIMB_CONTROL:
      return "CLIMB_CONTROL";

    case LEVEL_OUT:
      return "LEVEL_OUT";

    case CRUISE_CONTROL:
      return "CRUISE_CONTROL";
  }

  return "UNKNOWN";
}