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
    airspeedMps = 0.0;
  } else {
    airspeedMps = sqrt((2.0 * pressureForAirspeed) / AIR_DENSITY_KG_M3);
  }

  airspeedFps = airspeedMps * 3.28084;
  airspeedMph = airspeedMps * 2.23694;
}

// =====================================================
// AIRSPEED TEST KNOBS
// =====================================================

void updateAirspeedTestKnobs() {
  testStartAirspeedMph = mapFloat(
    rawKnob1,
    1000,
    2000,
    TEST_START_AIRSPEED_MIN_MPH,
    TEST_START_AIRSPEED_MAX_MPH
  );

  testFullAirspeedMph = mapFloat(
    rawKnob2,
    1000,
    2000,
    TEST_FULL_AIRSPEED_MIN_MPH,
    TEST_FULL_AIRSPEED_MAX_MPH
  );

  if (testFullAirspeedMph <= testStartAirspeedMph + 1.0) {
    testFullAirspeedMph = testStartAirspeedMph + 1.0;
  }
}

// =====================================================
// AIRSPEED ELEVATOR TEST OUTPUT
// =====================================================

int computeAirspeedElevatorOffset() {
  if (airspeedMph < testStartAirspeedMph) {
    return 0;
  }

  if (airspeedMph >= testFullAirspeedMph) {
    return AIRSPEED_ELEVATOR_MAX_UP_OFFSET_US;
  }

  float fraction =
    (airspeedMph - testStartAirspeedMph) /
    (testFullAirspeedMph - testStartAirspeedMph);

  fraction = constrain(fraction, 0.0, 1.0);

  return (int)(fraction * AIRSPEED_ELEVATOR_MAX_UP_OFFSET_US);
}