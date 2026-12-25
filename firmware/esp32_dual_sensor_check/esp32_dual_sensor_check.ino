#include <Arduino.h>
#include <Team6Sensors.h>

// Bench ONLY: ToF XSHUT=Nano D2/D3, IR=MUX C0/C1, MPU6050=0x68.
// Optional front downward ToF: XSHUT=ESP32 GPIO14; SDA/SCL on shared bus.
// Other ToF sensors must be disconnected. No motor GPIO is driven.
constexpr bool CheckFrontEdge = true; // false for the previous two-ToF-only setup
uint32_t lastOutput = 0;
uint8_t outputRow = 0;

void restartCheck() {
  const bool ok = Team6::beginSensors(CheckFrontEdge ? Team6::SensorLayout::DualSensorFrontBench :
                                                    Team6::SensorLayout::DualSensorBench);
  Serial.printf("begin=%u error=%s\n", ok, Team6::lastSensorError());
  Serial.println("r=retry c=calibrate front (stationary on table). status: 0=not-ready 1=valid 2=invalid 3=stale");
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Dual-sensor bench: ToF0/1 + IR C0/C1 + MPU6050; motor power OFF");
  Serial.printf("frontEdge=%u (XSHUT GPIO14, address 0x3E)\n", CheckFrontEdge);
  restartCheck();
}

void loop() {
  Team6::updateSensors();
  if (Serial.available()) {
    const char c = Serial.read();
    if (c == 'r') restartCheck();
    else if (c == 'c') Serial.printf("frontCalibrationStarted=%u\n", Team6::startEdgeCalibration());
  }
  if (millis() - lastOutput < 100 || Serial.availableForWrite() < 100) return;
  lastOutput = millis();
  if (outputRow < 2) {
    const uint8_t i = outputRow;
    const auto d = Team6::getDistanceReadings()[i];
    const auto ir = Team6::getInfraredReadings()[i];
    Serial.printf("sensor=%u,tofMm=%u,status=%u,ir=%u,auth=%u,irStatus=%u,link=%u\n",
                  i, d.distanceMm, unsigned(d.status), ir.carrierDetected,
                  ir.authorizedDetected, unsigned(ir.status), Team6::sensorLinkHealthy());
  } else if (outputRow == 2) {
    const auto m = Team6::getImuReading();
    Serial.printf("accel,mm/s2=%.1f,%.1f,%.1f,status=%u\n",
                  m.accelerationMmS2[0], m.accelerationMmS2[1], m.accelerationMmS2[2], unsigned(m.status));
  } else if (outputRow == 3) {
    const auto m = Team6::getImuReading();
    Serial.printf("gyro,deg/s=%.2f,%.2f,%.2f,tempC=%.1f,status=%u\n",
                  m.angularVelocityDps[0], m.angularVelocityDps[1], m.angularVelocityDps[2], m.temperatureC, unsigned(m.status));
  } else if (outputRow < 6) {
    const uint8_t i = outputRow - 4;
    const auto raw = Team6::getTofDiagnostic(i);
    Serial.printf("tofraw,sensor=%u,io=%u,ready=%u,seen=%u,rawMm=%u,code=%u,age=%lu\n",
                  i, raw.lastIoOk, raw.readyBits, raw.hasResult, raw.rawMm,
                  raw.rawDeviceStatus, (unsigned long)(millis() - raw.resultAtMs));
  } else if (outputRow == 6) {
    const auto e = Team6::getEdgeReadings()[0];
    Serial.printf("edgeFront,mm=%u,status=%u,baseline=%u,calibrated=%u,detected=%u,risk=%u\n",
                  e.distanceMm, unsigned(e.status), e.baselineMm, e.calibrated, e.edgeDetected, Team6::edgeHasFallRisk(e));
  } else if (outputRow == 7) {
    const auto raw = Team6::getTofDiagnostic(14);
    Serial.printf("edgeRaw,io=%u,ready=%u,seen=%u,rawMm=%u,code=%u,age=%lu\n",
                  raw.lastIoOk, raw.readyBits, raw.hasResult, raw.rawMm,
                  raw.rawDeviceStatus, (unsigned long)(millis() - raw.resultAtMs));
  } else if (outputRow < 10) {
    const uint8_t i = outputRow - 8;
    const auto raw = Team6::getInfraredDiagnostic(i);
    Serial.printf("irraw,sensor=%u,lowUs=%lu,periodUs=%lu,pulses=%u,overflow=%u\n",
                  i, (unsigned long)raw.lowUs, (unsigned long)raw.periodUs,
                  raw.consecutivePulses, raw.captureOverflow);
  } else if (outputRow == 10) {
    const auto raw = Team6::getInfraredDiagnostic();
    Serial.printf("irscan,maxGapUs=%lu,timingResets=%lu\n",
                  (unsigned long)raw.maxTimerGapUs, (unsigned long)raw.timingResets);
  } else {
    Serial.printf("error=%s,edgeSafe=%u (always 0 in bench mode)\n",
                  Team6::lastSensorError(), Team6::allEdgesSafe());
  }
  outputRow = (outputRow + 1) % 12;
}
