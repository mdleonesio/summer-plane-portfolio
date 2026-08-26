// =====================================================
// LOGGING SWITCH
// =====================================================

void checkLoggingSwitch() {
  bool swdOn = rawSWD > 1800;

  if (swdOn && !lastSWDState) {
    logFile = SD.open("TrueAirspeedTest.csv", FILE_WRITE);

    if (logFile) {
      Serial.println("Logging started: TrueAirspeedTest.csv");

      logFile.println(
        "Time_ms,"
        "Mode,"
        "TestEnabled,"
        "Airspeed_mph,"
        "FilteredDynamicPressurePa,"
        "RawDynamicPressurePa,"
        "AirspeedSensorVoltage,"
        "AirspeedZeroVoltage,"
        "TestStartAirspeed_mph,"
        "TestFullAirspeed_mph,"
        "AirspeedElevatorOffset_us,"
        "Yaw,"
        "TargetYaw,"
        "YawError,"
        "YawRate,"
        "YawCorrection,"
        "ManualNoseWheelTrim_us,"
        "Pitch,"
        "Roll,"
        "RawThrottle_us,"
        "RawYaw_us,"
        "RawSWA_us,"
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
      Serial.println("Failed to open TrueAirspeedTest.csv");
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

  logFile.print(now);
  logFile.print(",");

  logFile.print(getModeName());
  logFile.print(",");

  logFile.print(testEnabled ? 1 : 0);
  logFile.print(",");

  logFile.print(airspeedMph);
  logFile.print(",");

  logFile.print(filteredDynamicPressurePa);
  logFile.print(",");

  logFile.print(rawDynamicPressurePa);
  logFile.print(",");

  logFile.print(airspeedSensorVoltage, 4);
  logFile.print(",");

  logFile.print(airspeedZeroVoltage, 4);
  logFile.print(",");

  logFile.print(testStartAirspeedMph);
  logFile.print(",");

  logFile.print(testFullAirspeedMph);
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

  logFile.print(manualNoseWheelTrim);
  logFile.print(",");

  logFile.print(pitch);
  logFile.print(",");

  logFile.print(roll);
  logFile.print(",");

  logFile.print(rawThrottle);
  logFile.print(",");

  logFile.print(rawYaw);
  logFile.print(",");

  logFile.print(rawSWA);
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