#include <Arduino.h>
#include <Team6Sensors.h>

// Sensor-only sketch. No motor GPIO is configured or driven.
// Disconnect motor power during startup, reinitialization and calibration.
bool printing = false;
uint32_t lastPrint = 0;

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("Team6 sensor monitor: motor power OFF; r=restart c=calibrate p=print on/off");
  bool ok = Team6::beginSensors();
  Serial.printf("begin=%d error=%s\n", ok, Team6::lastSensorError());
}

void loop() {
  Team6::updateSensors();
  if (Serial.available()) {
    const char c = Serial.read();
    if (c == 'r') {
      Serial.println("Restart: motor power must be OFF");
      bool ok = Team6::beginSensors();
      Serial.printf("begin=%d error=%s\n", ok, Team6::lastSensorError());
    } else if (c == 'c') {
      Serial.printf("calibration started=%d\n", Team6::startEdgeCalibration());
    } else if (c == 'p') printing = !printing;
  }
  // Bounded, small CSV lines. Do not wait for a slow/disconnected serial host.
  if (printing && millis() - lastPrint >= 50 && Serial.availableForWrite() >= 100) {
    lastPrint = millis();
    static uint8_t row = 0;
    if (row < 14) {
      const auto d = Team6::getDistanceReadings()[row];
      const auto ir = Team6::getInfraredReadings()[row];
      Serial.printf("ring,%u,%.1f,%u,%u,%u,%u\n", row, d.directionDeg, d.distanceMm, unsigned(d.status), ir.carrierDetected, ir.authorizedDetected);
    } else if (row < 18) {
      const auto e = Team6::getEdgeReadings()[row - 14];
      Serial.printf("edge,%u,%u,%u,%u,%u,%u,risk=%u\n", row - 14, e.distanceMm, e.baselineMm, unsigned(e.status), e.calibrated, e.edgeDetected, Team6::edgeHasFallRisk(e));
    } else {
      const auto m = Team6::getImuReading();
      Serial.printf("imu,%u,%.1f,%.1f,%.1f,link=%u,safe=%u\n", unsigned(m.status), m.angularVelocityDps[0], m.angularVelocityDps[1], m.angularVelocityDps[2], Team6::sensorLinkHealthy(), Team6::allEdgesSafe());
    }
    row = (row + 1) % 19;
  }
}
