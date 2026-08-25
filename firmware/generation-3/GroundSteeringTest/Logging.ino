// =====================================================
// LOGGING SWITCH
// =====================================================

void checkLoggingSwitch() {
  bool swdOn = readIbusSafe(CH_SWD, 1000) > 1800;

  if (swdOn && !lastSWDState) {
    logFile = SD.open("ground.csv", FILE_WRITE);

    if (logFile) {
      Serial.println("Logging started: ground.csv");

      logFile.println(
        "Time_ms,"
        "Mode,"
        "Yaw,"
        "TargetYaw,"
        "YawError,"
        "YawRate,"
        "YawKp,"
        "YawKd,"
        "RudderRange,"
        "Elevator_us,"
        "Aileron_us,"
        "Rudder_us,"
        "Throttle_us"
      );

      isLogging = true;
    } else {
      Serial.println("Failed to open ground.csv");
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

void logGroundData() {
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

  logFile.print(steeringEnabled ? "AUTO_STEER" : "MANUAL");
  logFile.print(",");

  logFile.print(yaw);
  logFile.print(",");

  logFile.print(targetYaw);
  logFile.print(",");

  logFile.print(yawError);
  logFile.print(",");

  logFile.print(yawRate);
  logFile.print(",");

  logFile.print(liveYawKp);
  logFile.print(",");

  logFile.print(liveYawKd);
  logFile.print(",");

  logFile.print(liveRudderRange);
  logFile.print(",");

  logFile.print(elevatorOut);
  logFile.print(",");

  logFile.print(aileronOut);
  logFile.print(",");

  logFile.print(rudderOut);
  logFile.print(",");

  logFile.println(throttleOut);

  logFile.flush();
}