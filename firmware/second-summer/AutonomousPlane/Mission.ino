// =====================================================
// MISSION STATE MACHINE
// =====================================================

void updateMissionState() {
  static bool lastSwitchState = false;

  bool switchArmed = iBus.readChannel(CH_SWA) > 1800;

  if (switchArmed && !lastSwitchState) {
    resetMissionState();

    missionStartTime = millis();
    phaseStartTime = millis();

    int rawKnob1 = readIbusSafe(CH_KNOB1, 1500);
    throttleRampDuration = map(rawKnob1, 1000, 2000, 1000, 10000);

    currentPhase = GROUND_ROLL;

    Serial.println("MISSION STARTED");
    Serial.print("Throttle ramp duration: ");
    Serial.println(throttleRampDuration);
  }

  if (!switchArmed && lastSwitchState) {
    currentPhase = IDLE;
    Serial.println("MISSION STOPPED - MANUAL MODE");
  }

  lastSwitchState = switchArmed;
}

void runMission() {
  updateImuData();

  switch (currentPhase) {
    case IDLE:
      runManualMode();
      break;

    case GROUND_ROLL:
      runGroundRoll();
      break;

    case ROTATE:
      runRotate();
      break;

    case CLIMB_CONTROL:
      runClimbControl();
      break;

    case LEVEL_OUT:
      runLevelOut();
      break;

    case CRUISE_CONTROL:
      runCruiseControl();
      break;
  }
}

void resetMissionState() {
  takeoffYawInit = false;
  targetYaw = 0;

  elevatorRampStarted = false;
  elevatorFrozen = false;

  elevatorRampStartTime = 0;
  freezeStartTime = 0;
  frozenElevator = SERVO_NEUTRAL_US;

  throttleRampDuration = DEFAULT_THROTTLE_RAMP_MS;
  climbDuration = DEFAULT_CLIMB_TIME_MS;
  levelOutDuration = DEFAULT_LEVEL_OUT_MS;

  pitchOut = SERVO_NEUTRAL_US;
  rollOut = SERVO_NEUTRAL_US;
  yawOut = SERVO_NEUTRAL_US;
  throttleOut = THROTTLE_LOW_US;
}

// =====================================================
// IDLE / MANUAL MODE
// =====================================================

void runManualMode() {
  rollOut     = readIbusSafe(CH_ROLL, SERVO_NEUTRAL_US);
  pitchOut    = readIbusSafe(CH_PITCH, SERVO_NEUTRAL_US);
  yawOut      = readIbusSafe(CH_YAW, SERVO_NEUTRAL_US);
  throttleOut = readIbusSafe(CH_THROTTLE, THROTTLE_LOW_US);
}

// =====================================================
// GROUND ROLL
// =====================================================

void runGroundRoll() {
  unsigned long t = millis() - phaseStartTime;

  if (!takeoffYawInit) {
    targetYaw = yaw;
    takeoffYawInit = true;

    Serial.print("Ground roll target yaw: ");
    Serial.println(targetYaw);
  }

  if (t < throttleRampDuration) {
    throttleOut = map(t, 0, throttleRampDuration, THROTTLE_START_US, THROTTLE_TAKEOFF_US);
  } else {
    throttleOut = THROTTLE_TAKEOFF_US;
  }

  pitchOut = SERVO_NEUTRAL_US;

  // Hold wings level lightly during ground roll
  rollOut = rollLevelCommand();

  // Rudder/nose wheel heading hold with tight limits
  yawOut = yawHoldCommandGround();

  if (t >= throttleRampDuration) {
    currentPhase = ROTATE;
    phaseStartTime = millis();

    Serial.println("PHASE -> ROTATE");
  }

  Serial.print("GROUND_ROLL | t: ");
  Serial.print(t);
  Serial.print(" | throttle: ");
  Serial.print(throttleOut);
  Serial.print(" | yaw: ");
  Serial.print(yaw);
  Serial.print(" | yawOut: ");
  Serial.println(yawOut);
}

// =====================================================
// ROTATE
// =====================================================

void runRotate() {
  int rawKnob = readIbusSafe(CH_KNOB2, 1500);
  unsigned long elevatorRampDuration = map(
    rawKnob,
    1000,
    2000,
    ELEVATOR_RAMP_MIN_MS,
    ELEVATOR_RAMP_MAX_MS
  );

  throttleOut = THROTTLE_TAKEOFF_US;
  rollOut = rollLevelCommand();
  yawOut = yawHoldCommandGround();

  if (!elevatorRampStarted) {
    elevatorRampStartTime = millis();
    elevatorRampStarted = true;

    Serial.println("Elevator ramp started.");
  }

  if (!elevatorFrozen) {
    unsigned long rampElapsed = millis() - elevatorRampStartTime;

    if (rampElapsed < elevatorRampDuration) {
      pitchOut = map(
        rampElapsed,
        0,
        elevatorRampDuration,
        SERVO_NEUTRAL_US,
        ELEVATOR_NOSE_UP_US
      );
    } else {
      pitchOut = ELEVATOR_NOSE_UP_US;
    }

    if (pitch > TARGET_PITCH_ROTATE_DEG) {
      frozenElevator = pitchOut;
      freezeStartTime = millis();
      elevatorFrozen = true;

      Serial.println("Pitch detected. Elevator frozen briefly.");
    }
  }

  if (elevatorFrozen) {
    pitchOut = frozenElevator;

    if (millis() - freezeStartTime > ROTATE_FREEZE_MS) {
      int rawClimbKnob = readIbusSafe(CH_KNOB2, 1500);
      climbDuration = map(rawClimbKnob, 1000, 2000, 3000, 12000);

      currentPhase = CLIMB_CONTROL;
      phaseStartTime = millis();

      Serial.println("PHASE -> CLIMB_CONTROL");
      Serial.print("Climb duration: ");
      Serial.println(climbDuration);
    }
  }

  Serial.print("ROTATE | pitch: ");
  Serial.print(pitch);
  Serial.print(" | pitchOut: ");
  Serial.print(pitchOut);
  Serial.print(" | yawOut: ");
  Serial.println(yawOut);
}

// =====================================================
// CLIMB CONTROL
// =====================================================

void runClimbControl() {
  unsigned long t = millis() - phaseStartTime;

  throttleOut = THROTTLE_TAKEOFF_US;

  pitchOut = pitchHoldCommand(TARGET_PITCH_CLIMB_DEG);
  rollOut = rollLevelCommand();
  yawOut = yawHoldCommandFlight();

  if (t >= climbDuration) {
    currentPhase = LEVEL_OUT;
    phaseStartTime = millis();

    Serial.println("PHASE -> LEVEL_OUT");
  }

  Serial.print("CLIMB | pitch: ");
  Serial.print(pitch);
  Serial.print(" | pitchOut: ");
  Serial.print(pitchOut);
  Serial.print(" | roll: ");
  Serial.print(roll);
  Serial.print(" | rollOut: ");
  Serial.print(rollOut);
  Serial.print(" | yawOut: ");
  Serial.println(yawOut);
}

// =====================================================
// LEVEL OUT
// =====================================================

void runLevelOut() {
  unsigned long t = millis() - phaseStartTime;

  float progress = (float)t / (float)levelOutDuration;
  progress = constrain(progress, 0.0, 1.0);

  float targetPitch = TARGET_PITCH_CLIMB_DEG +
                      progress * (TARGET_PITCH_CRUISE_DEG - TARGET_PITCH_CLIMB_DEG);

  throttleOut = map(progress * 1000, 0, 1000, THROTTLE_TAKEOFF_US, THROTTLE_CRUISE_US);

  pitchOut = pitchHoldCommand(targetPitch);
  rollOut = rollLevelCommand();
  yawOut = yawHoldCommandFlight();

  if (t >= levelOutDuration) {
    currentPhase = CRUISE_CONTROL;
    phaseStartTime = millis();

    Serial.println("PHASE -> CRUISE_CONTROL");
  }

  Serial.print("LEVEL_OUT | targetPitch: ");
  Serial.print(targetPitch);
  Serial.print(" | pitch: ");
  Serial.print(pitch);
  Serial.print(" | throttle: ");
  Serial.println(throttleOut);
}

// =====================================================
// CRUISE CONTROL
// =====================================================

void runCruiseControl() {
  throttleOut = THROTTLE_CRUISE_US;

  pitchOut = pitchHoldCommand(TARGET_PITCH_CRUISE_DEG);
  rollOut = rollLevelCommand();
  yawOut = yawHoldCommandFlight();

  Serial.print("CRUISE | pitch: ");
  Serial.print(pitch);
  Serial.print(" | roll: ");
  Serial.print(roll);
  Serial.print(" | yaw: ");
  Serial.print(yaw);
  Serial.print(" | throttle: ");
  Serial.println(throttleOut);
}