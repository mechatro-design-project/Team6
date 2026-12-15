#include <Arduino.h>
#include <Team6Sensors.h>

// Bench ONLY: ToF XSHUT=Nano D2, IR=MUX C0, MPU6050=0x68.
// Other ToF sensors must be disconnected. No motor GPIO is driven.
uint32_t lastOutput = 0;
uint8_t outputRow = 0;

void restartCheck() {
  const bool ok = Team6::beginSensors(Team6::SensorLayout::SingleSensorBench);
  Serial.printf("begin=%u error=%s\n", ok, Team6::lastSensorError());
  Serial.println("r=retry (motor power OFF). status: 0=not-ready 1=valid 2=invalid 3=stale");
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Single-sensor bench: ToF0 + IR C0 + MPU6050; motor power OFF");
  restartCheck();
}

void loop() {
  Team6::updateSensors();
  if (Serial.available() && Serial.read() == 'r') restartCheck();
  if (millis() - lastOutput < 100 || Serial.availableForWrite() < 100) return;
  lastOutput = millis();
  if (outputRow == 0) {
    const auto d = Team6::getDistanceReadings()[0];
    const auto ir = Team6::getInfraredReadings()[0];
    Serial.printf("tof,mm=%u,status=%u,ir=%u,auth=%u,irStatus=%u,link=%u\n",
                  d.distanceMm, unsigned(d.status), ir.carrierDetected,
                  ir.authorizedDetected, unsigned(ir.status), Team6::sensorLinkHealthy());
  } else if (outputRow == 1) {
    const auto m = Team6::getImuReading();
    Serial.printf("accel,mm/s2=%.1f,%.1f,%.1f,status=%u\n",
                  m.accelerationMmS2[0], m.accelerationMmS2[1], m.accelerationMmS2[2], unsigned(m.status));
  } else if (outputRow == 2) {
    const auto m = Team6::getImuReading();
    Serial.printf("gyro,deg/s=%.2f,%.2f,%.2f,tempC=%.1f,status=%u\n",
                  m.angularVelocityDps[0], m.angularVelocityDps[1], m.angularVelocityDps[2], m.temperatureC, unsigned(m.status));
  } else if (outputRow == 3) {
    const auto raw = Team6::getTofDiagnostic();
    Serial.printf("tofraw,io=%u,ready=%u,seen=%u,rawMm=%u,code=%u,age=%lu\n",
                  raw.lastIoOk, raw.readyBits, raw.hasResult, raw.rawMm,
                  raw.rawDeviceStatus, (unsigned long)(millis() - raw.resultAtMs));
  } else {
    Serial.printf("error=%s,edgeSafe=%u (always 0 in bench mode)\n",
                  Team6::lastSensorError(), Team6::allEdgesSafe());
  }
  outputRow = (outputRow + 1) % 5;
}
