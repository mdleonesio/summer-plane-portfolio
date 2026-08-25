// =====================================================
// AIRSPEED HELPERS
// =====================================================

float readAirspeedAdcVoltage() {
  long adcSum = 0;

  for (int i = 0; i < AIRSPEED_ANALOG_SAMPLES; i++) {
    adcSum += analogRead(PIN_AIRSPEED);
  }

  airspeedRawAdc = adcSum / AIRSPEED_ANALOG_SAMPLES;

  return ((float)airspeedRawAdc / (float)AIRSPEED_ADC_MAX) * AIRSPEED_ADC_REF_VOLTAGE;
}

void calibrateAirspeedZero() {
  Serial.println("Calibrating airspeed zero...");
  Serial.println("Keep pitot/static tubes out of wind.");

  float sumSensorVoltage = 0.0;

  for (int i = 0; i < AIRSPEED_ZERO_SAMPLES; i++) {
    float adcVoltage = readAirspeedAdcVoltage();
    float sensorVoltage = adcVoltage / AIRSPEED_DIVIDER_RATIO;

    sumSensorVoltage += sensorVoltage;

    delay(5);
  }

  airspeedZeroVoltage = sumSensorVoltage / AIRSPEED_ZERO_SAMPLES;

  rawDynamicPressurePa = 0.0;
  filteredDynamicPressurePa = 0.0;
  airspeedMps = 0.0;
  airspeedFps = 0.0;
  airspeedMph = 0.0;
  airspeedFilterInitialized = false;

  Serial.print("Airspeed zero voltage: ");
  Serial.println(airspeedZeroVoltage, 4);
}

void updateAirspeedData() {
  airspeedAdcVoltage = readAirspeedAdcVoltage();

  // Convert divided Teensy A0 voltage back to original sensor output voltage
  airspeedSensorVoltage = airspeedAdcVoltage / AIRSPEED_DIVIDER_RATIO;

  // MPXV7002DP is about 1.0 V per kPa at 5V supply
  float pressureKpa = (airspeedSensorVoltage - airspeedZeroVoltage) / AIRSPEED_SENSOR_VOLTS_PER_KPA;

  rawDynamicPressurePa = pressureKpa * 1000.0;

  // Remove tiny fake readings near zero
  if (abs(rawDynamicPressurePa) < AIRSPEED_PRESSURE_DEADBAND_PA) {
    rawDynamicPressurePa = 0.0;
  }

  // Low-pass filter the pressure.
  // This makes the airspeed reading much less jumpy.
  if (!airspeedFilterInitialized) {
    filteredDynamicPressurePa = rawDynamicPressurePa;
    airspeedFilterInitialized = true;
  } else {
    filteredDynamicPressurePa =
      filteredDynamicPressurePa +
      AIRSPEED_FILTER_ALPHA * (rawDynamicPressurePa - filteredDynamicPressurePa);
  }

  // For basic airspeed logging, do not allow negative speed.
  // Negative pressure can happen from sensor offset, static pressure issues, or noise.
  float positivePressurePa = filteredDynamicPressurePa;

  if (positivePressurePa < AIRSPEED_VALID_PRESSURE_PA) {
    positivePressurePa = 0.0;
  }

  airspeedMps = sqrt((2.0 * positivePressurePa) / AIR_DENSITY_KG_M3);
  airspeedFps = airspeedMps * MPS_TO_FPS;
  airspeedMph = airspeedMps * MPS_TO_MPH;
}