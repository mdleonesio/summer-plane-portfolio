// =====================================================
// LOGGING SWITCH
// =====================================================

void checkLoggingSwitch() {
  int swd = readIbusSafe(CH_SWD, 1000);
  bool swdDown = swd > 1800;

  if (swdDown && !lastSWDState) {
    logFile = SD.open("log.csv", FILE_WRITE);

    if (logFile) {
      Serial.println("Logging started.");

      logFile.println(
        "Time_ms,"
        "Phase,"
        "Pitch,"
        "PitchRate,"
        "Roll,"
        "RollRate,"
        "Yaw,"
        "YawRate,"
        "Elevator_us,"
        "Aileron_us,"
        "Rudder_us,"
        "Throttle_us"
      );

      isLogging = true;
    } else {
      Serial.println("Failed to open log.csv");
      isLogging = false;
    }
  }

  if (!swdDown && lastSWDState && isLogging) {
    logFile.println("LOG STOPPED");
    logFile.close();

    isLogging = false;

    Serial.println("Logging stopped.");
  }

  lastSWDState = swdDown;
}

// =====================================================
// FLIGHT DATA LOGGING
// =====================================================

void logFlightData() {
  static unsigned long lastLogTime = 0;

  unsigned long now = millis();

  if (!isLogging) {
    return;
  }

  if (now - lastLogTime < 50) {
    return;
  }

  lastLogTime = now;

  logFile.print(now);
  logFile.print(",");

  logFile.print(getPhaseName());
  logFile.print(",");

  logFile.print(pitch);
  logFile.print(",");

  logFile.print(pitchRate);
  logFile.print(",");

  logFile.print(roll);
  logFile.print(",");

  logFile.print(rollRate);
  logFile.print(",");

  logFile.print(yaw);
  logFile.print(",");

  logFile.print(yawRate);
  logFile.print(",");

  logFile.print(pitchOut);
  logFile.print(",");

  logFile.print(rollOut);
  logFile.print(",");

  logFile.print(yawOut);
  logFile.print(",");

  logFile.println(throttleOut);

  logFile.flush();
}