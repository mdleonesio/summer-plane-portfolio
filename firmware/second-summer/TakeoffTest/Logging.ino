// =====================================================
// LOGGING SWITCH
// =====================================================

void checkLoggingSwitch() {
  bool swdOn = rawSWD > 1800;

  if (swdOn && !lastSWDState) {
    logFile = SD.open("TakeoffTest.csv", FILE_WRITE);

    if (logFile) {
      Serial.println("Logging started: TakeoffTest.csv");

      logFile.println(
        "Time_ms,"
        "Mode,"
        "State,"
        "AbortReason,"
        "TestEnabled,"
        "SWB_SetupMode,"
        "AirspeedValid,"
        "Airspeed_mph,"
        "LastValidAirspeed_mph,"
        "FilteredDynamicPressurePa,"
        "RawDynamicPressurePa,"
        "AirspeedRawAdc,"
        "AirspeedAdcVoltage,"
        "AirspeedSensorVoltage,"
        "AirspeedZeroVoltage,"
        "YawKp,"
        "YawKd,"
        "PreviewRotationAirspeed_mph,"
        "PreviewMaxElevatorOffset_us,"
        "SavedRotationAirspeed_mph,"
        "SavedMaxElevatorOffset_us,"
        "ElevatorRampStartAirspeed_mph,"
        "AirspeedElevatorOffset_us,"
        "Yaw,"
        "TargetYaw,"
        "YawError,"
        "YawRate,"
        "YawCorrection,"
        "Pitch,"
        "PitchRate,"
        "Roll,"
        "TargetRoll,"
        "RollError,"
        "RollRate,"
        "RollCorrection,"
        "RawThrottle_us,"
        "RawYaw_us,"
        "RawPitch_us,"
        "RawRoll_us,"
        "RawSWA_us,"
        "RawSWB_us,"
        "RawSWC_us,"
        "RawSWD_us,"
        "RawKnob1_us,"
        "RawKnob2_us,"
        "Elevator_us,"
        "Aileron_us,"
        "Rudder_us,"
        "NoseWheel_us,"
        "Throttle_us"
      );

      isLogging = true;
    } else {
      Serial.println("Failed to open TakeoffTest.csv");
      isLogging = false;
    }
  }

  if (!swdOn && lastSWDState && isLogging) {
    logFile.println("LOG STOPPED");
    logFile.close();

    isLogging = false;

    Serial.println("Logging stopped.");
  }

  lastSWDState = swdOn;
}

// =====================================================
// DATA LOGGING
// =====================================================

void logFlightData() {
  static unsigned long lastLogTime = 0;
  unsigned long now = millis();

  if (!isLogging) {
    return;
  }

  if (now - lastLogTime < LOG_INTERVAL_MS) {
    return;
  }

  lastLogTime = now;

  bool swbSetupMode = rawSWB > 1800;

  logFile.print(now);
  logFile.print(",");

  logFile.print(getModeName());
  logFile.print(",");

  logFile.print(getStateName());
  logFile.print(",");

  logFile.print(abortReason);
  logFile.print(",");

  logFile.print(testEnabled ? 1 : 0);
  logFile.print(",");

  logFile.print(swbSetupMode ? 1 : 0);
  logFile.print(",");

  logFile.print(airspeedValid ? 1 : 0);
  logFile.print(",");

  logFile.print(airspeedMph);
  logFile.print(",");

  logFile.print(lastValidAirspeedMph);
  logFile.print(",");

  logFile.print(filteredDynamicPressurePa);
  logFile.print(",");

  logFile.print(rawDynamicPressurePa);
  logFile.print(",");

  logFile.print(airspeedRawAdc);
  logFile.print(",");

  logFile.print(airspeedAdcVoltage, 4);
  logFile.print(",");

  logFile.print(airspeedSensorVoltage, 4);
  logFile.print(",");

  logFile.print(airspeedZeroVoltage, 4);
  logFile.print(",");

  logFile.print(yawKp);
  logFile.print(",");

  logFile.print(yawKd);
  logFile.print(",");

  logFile.print(previewRotationAirspeedMph);
  logFile.print(",");

  logFile.print(previewMaxElevatorOffset);
  logFile.print(",");

  logFile.print(savedRotationAirspeedMph);
  logFile.print(",");

  logFile.print(savedMaxElevatorOffset);
  logFile.print(",");

  logFile.print(elevatorRampStartAirspeedMph);
  logFile.print(",");

  logFile.print(airspeedElevatorOffset);
  logFile.print(",");

  logFile.print(yaw);
  logFile.print(",");

  logFile.print(targetYaw);
  logFile.print(",");

  logFile.print(yawError);
  logFile.print(",");

  logFile.print(yawRate);
  logFile.print(",");

  logFile.print(yawCorrection);
  logFile.print(",");

  logFile.print(pitch);
  logFile.print(",");

  logFile.print(pitchRate);
  logFile.print(",");

  logFile.print(roll);
  logFile.print(",");

  logFile.print(targetRoll);
  logFile.print(",");

  logFile.print(rollError);
  logFile.print(",");

  logFile.print(rollRate);
  logFile.print(",");

  logFile.print(rollCorrection);
  logFile.print(",");

  logFile.print(rawThrottle);
  logFile.print(",");

  logFile.print(rawYaw);
  logFile.print(",");

  logFile.print(rawPitch);
  logFile.print(",");

  logFile.print(rawRoll);
  logFile.print(",");

  logFile.print(rawSWA);
  logFile.print(",");

  logFile.print(rawSWB);
  logFile.print(",");

  logFile.print(rawSWC);
  logFile.print(",");

  logFile.print(rawSWD);
  logFile.print(",");

  logFile.print(rawKnob1);
  logFile.print(",");

  logFile.print(rawKnob2);
  logFile.print(",");

  logFile.print(elevatorOut);
  logFile.print(",");

  logFile.print(aileronOut);
  logFile.print(",");

  logFile.print(rudderOut);
  logFile.print(",");

  logFile.print(noseWheelOut);
  logFile.print(",");

  logFile.println(throttleOut);

  logFile.flush();
}