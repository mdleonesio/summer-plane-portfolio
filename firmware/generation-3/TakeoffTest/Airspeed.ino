// =====================================================
// AIRSPEED SENSOR
// =====================================================

float readAirspeedAdcVoltage() {
  airspeedRawAdc = analogRead(PIN_AIRSPEED);

  return ((float)airspeedRawAdc / ADC_COUNTS) * ADC_REF_VOLTAGE;
}

float readAirspeedSensorVoltage() {
  airspeedAdcVoltage = readAirspeedAdcVoltage();

  return airspeedAdcVoltage / AIRSPEED_DIVIDER_RATIO;
}

void calibrateAirspeedZero() {
  float sum = 0.0;

  for (int i = 0; i < AIRSPEED_ZERO_SAMPLES; i++) {
    sum += readAirspeedSensorVoltage();
    delay(5);
  }

  airspeedZeroVoltage = sum / AIRSPEED_ZERO_SAMPLES;
  filteredDynamicPressurePa = 0.0;
}

void updateAirspeedData() {
  airspeedSensorVoltage = readAirspeedSensorVoltage();

  rawDynamicPressurePa =
    (airspeedSensorVoltage - airspeedZeroVoltage) *
    AIRSPEED_SENSOR_PA_PER_VOLT;

  filteredDynamicPressurePa =
    filteredDynamicPressurePa +
    AIRSPEED_FILTER_ALPHA * (rawDynamicPressurePa - filteredDynamicPressurePa);

  float pressureForAirspeed = filteredDynamicPressurePa;

  if (pressureForAirspeed < AIRSPEED_PRESSURE_DEADBAND_PA) {
    pressureForAirspeed = 0.0;
  }

  if (pressureForAirspeed <= 0.0) {
    airspeedValid = false;
    airspeedMps = 0.0;
  } else {
    airspeedValid = true;
    airspeedMps = sqrt((2.0 * pressureForAirspeed) / AIR_DENSITY_KG_M3);
  }

  airspeedFps = airspeedMps * 3.28084;
  airspeedMph = airspeedMps * 2.23694;

  if (airspeedValid) {
    lastValidAirspeedMph = airspeedMph;
    lastAirspeedValidTimeMs = millis();
  }
}

// =====================================================
// TAKEOFF ELEVATOR OUTPUT
// =====================================================

int computeTakeoffElevatorOffset(float controlAirspeedMph, bool controlAirspeedValid) {
  if (!controlAirspeedValid) {
    return 0;
  }

  elevatorRampStartAirspeedMph =
    savedRotationAirspeedMph - TAKEOFF_ELEVATOR_RAMP_WIDTH_MPH;

  if (controlAirspeedMph < elevatorRampStartAirspeedMph) {
    return 0;
  }

  if (controlAirspeedMph >= savedRotationAirspeedMph) {
    return savedMaxElevatorOffset;
  }

  float fraction =
    (controlAirspeedMph - elevatorRampStartAirspeedMph) /
    (savedRotationAirspeedMph - elevatorRampStartAirspeedMph);

  fraction = constrain(fraction, 0.0, 1.0);

  return (int)(fraction * savedMaxElevatorOffset);
}