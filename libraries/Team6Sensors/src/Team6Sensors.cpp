#if defined(ARDUINO_ARCH_ESP32)
#include "Team6Sensors.h"
#include "Team6Pins.h"
#include "Team6Sync.h"
#include "Team6SensorConfig.h"
#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <driver/gpio.h>
#include <algorithm>

namespace Team6 {
namespace {
constexpr uint32_t RingStaleMs = 300, EdgeStaleMs = 150, ImuStaleMs = 100;
constexpr uint32_t IrStaleMs = 100, IrHoldMs = 200;
constexpr uint16_t EdgeMarginMm = 25, CalibrationMinMm = 10, CalibrationMaxMm = 300;
constexpr uint8_t Samples = 16;
constexpr uint8_t ImuAddress = 0x68;
VL53L0X tof[18];
DistanceReadings distance;
EdgeReadings edge;
InfraredReadings infrared;
ImuReading imu;
std::array<TofDiagnostic, 18> tofDiagnostic;
Team6Sync::Master link;
bool running = false, fault = true, calibrating = false, imuStarted = false;
bool singleSensorBench = false;
const char* error = "not initialized";
uint32_t lastService = 0, lastHeartbeat = 0, lastImu = 0, calibrationStart = 0;
uint8_t scanPhase = 0, edgeIndex = 0, ringIndex = 0, irIndex = 0;
uint32_t irSelectedAt = 0;
uint32_t irLastHit[14]{};
bool irSeen[14]{};
uint16_t calibration[4][Samples]{};
uint8_t sampleCount[4]{};

void holdLow(uint8_t pin) {
  gpio_set_level(static_cast<gpio_num_t>(pin), 0);
  gpio_set_direction(static_cast<gpio_num_t>(pin), GPIO_MODE_OUTPUT);
  gpio_set_pull_mode(static_cast<gpio_num_t>(pin), GPIO_FLOATING);
}
void releasePin(uint8_t pin) {
  gpio_set_direction(static_cast<gpio_num_t>(pin), GPIO_MODE_INPUT);
  gpio_set_pull_mode(static_cast<gpio_num_t>(pin), GPIO_FLOATING);
}
void driveRequest() { gpio_set_level(static_cast<gpio_num_t>(Team6Pins::Request), link.reqLow ? 0 : 1); }
bool ackHigh() { return digitalRead(Team6Pins::Ack) == HIGH; }
void latchFault(const char* why) {
  fault = true; running = false; calibrating = false; error = why;
  link.fail(); driveRequest();
  for (auto& r : distance) r.status = DataStatus::Invalid;
  for (auto& r : edge) { r.status = DataStatus::Invalid; r.calibrated = false; }
  imu.status = DataStatus::Invalid;
}
void tickLink() { link.tick(millis(), ackHigh()); driveRequest(); }
bool command(bool reset) {
  if (!link.start(reset, millis(), ackHigh())) return false;
  driveRequest();
  const uint32_t started = millis();
  while (!link.completed && link.state != Team6Sync::Master::Failed) {
    tickLink();
    if (uint32_t(millis() - started) > 1000) { link.fail(); driveRequest(); return false; }
    delay(1); // only called from beginSensors(), never from updateSensors()
  }
  return link.completed;
}
bool probe(uint8_t address) {
  Wire.beginTransmission(address); return Wire.endTransmission() == 0;
}
bool readBytes(uint8_t address, uint8_t reg, uint8_t* bytes, uint8_t count) {
  Wire.beginTransmission(address); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(address, count) != count) return false;
  for (uint8_t i = 0; i < count; ++i) bytes[i] = Wire.read();
  return true;
}
bool writeByte(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ImuAddress); Wire.write(reg); Wire.write(value);
  return Wire.endTransmission() == 0;
}
bool initializeImu() {
  uint8_t id = 0;
  if (!readBytes(ImuAddress, 0x75, &id, 1) || id != 0x68) return false;
  // PLL X gyro, DLPF=3, 50Hz sample rate, +/-2g and +/-250 deg/s.
  if (!writeByte(0x6B, 0x01)) return false;
  delay(100);
  return writeByte(0x1A, 3) && writeByte(0x19, 19) &&
         writeByte(0x1B, 0) && writeByte(0x1C, 0) &&
         writeByte(0x37, 0x20) && writeByte(0x38, 1); // latched data-ready INT
}
void selectIr(uint8_t channel) {
  for (uint8_t b = 0; b < 4; ++b) digitalWrite(Team6Pins::IrSelect[b], (channel >> b) & 1);
  irSelectedAt = micros();
}
void pollIr(uint32_t now) {
  if (uint32_t(micros() - irSelectedAt) < 50) return; // settle without blocking
  auto& r = infrared[irIndex];
  if (digitalRead(Team6Pins::IrSignal) == LOW) { irLastHit[irIndex] = now; irSeen[irIndex] = true; }
  r.carrierDetected = irSeen[irIndex] && uint32_t(now - irLastHit[irIndex]) <= IrHoldMs;
  r.authorizedDetected = AcceptCarrierAsAuthorization && r.carrierDetected;
  r.sampledAtMs = now; r.status = DataStatus::Valid;
  irIndex = singleSensorBench ? 0 : (irIndex + 1) % 14;
  selectIr(irIndex);
}
int16_t signed16(const uint8_t* p) { return static_cast<int16_t>((uint16_t(p[0]) << 8) | p[1]); }
void pollImu(uint32_t now) {
  if (!imuStarted || uint32_t(now - lastImu) < 20) return;
  lastImu = now;
  uint8_t status = 0, data[14];
  if (!readBytes(ImuAddress, 0x3A, &status, 1)) { imu.status = DataStatus::Invalid; return; }
  if (!(status & 1)) return; // do not refresh timestamp without a new sample
  if (!readBytes(ImuAddress, 0x3B, data, 14)) { imu.status = DataStatus::Invalid; return; }
  for (uint8_t i = 0; i < 3; ++i) {
    imu.accelerationMmS2[i] = signed16(data + i * 2) * (9806.65f / 16384.0f);
    imu.angularVelocityDps[i] = signed16(data + 8 + i * 2) / 131.0f;
  }
  imu.temperatureC = signed16(data + 6) / 340.0f + 36.53f;
  imu.sampledAtMs = millis(); imu.status = DataStatus::Valid;
}
void finishCalibration() {
  for (uint8_t i = 0; i < 4; ++i) if (sampleCount[i] != Samples) return;
  uint16_t baseline[4];
  for (uint8_t i = 0; i < 4; ++i) {
    std::sort(calibration[i], calibration[i] + Samples);
    baseline[i] = (uint32_t(calibration[i][7]) + calibration[i][8]) / 2;
    if (calibration[i][Samples - 1] - calibration[i][0] > 20) {
      calibrating = false; error = "edge calibration unstable"; return;
    }
  }
  for (uint8_t i = 0; i < 4; ++i) {
    edge[i].baselineMm = baseline[i]; edge[i].calibrated = true;
    edge[i].edgeDetected = edge[i].distanceMm > baseline[i] + EdgeMarginMm;
  }
  calibrating = false; error = "none";
}
void pollTof(uint8_t i) {
  // Check readiness once, then read the result block ourselves: the Pololu
  // blocking read method would wait if a sensor stopped responding mid-call.
  const uint8_t address = 0x30 + i;
  uint8_t ready = 0;
  const bool connected = readBytes(address, 0x13, &ready, 1);
  auto& diag = tofDiagnostic[i];
  diag.checkedAtMs = millis();
  diag.lastIoOk = connected;
  diag.readyBits = ready & 7;
  if (connected && !(ready & 7)) return;
  uint8_t block[12];
  bool ok = connected && readBytes(address, 0x14, block, 12);
  diag.lastIoOk = ok;
  uint16_t mm = ok ? (uint16_t(block[10]) << 8) | block[11] : 0;
  if (ok) {
    diag.hasResult = true;
    diag.rawMm = mm;
    diag.rawDeviceStatus = (block[0] & 0x78) >> 3;
    diag.resultAtMs = millis();
  }
  // ST's internal range status 11 corresponds to a valid range result.
  ok = ok && ((block[0] & 0x78) >> 3) == 11 && mm >= 10 && mm <= 2000;
  if (connected && (ready & 7)) {
    Wire.beginTransmission(address); Wire.write(0x0B); Wire.write(1);
    if (Wire.endTransmission() != 0) { ok = false; diag.lastIoOk = false; }
  }
  const uint32_t now = millis();
  if (i < 14) {
    auto& r = distance[i];
    if (ok) { r.distanceMm = mm; r.sampledAtMs = now; r.status = DataStatus::Valid; }
    else r.status = DataStatus::Invalid;
  } else {
    const uint8_t e = i - 14;
    auto& r = edge[e];
    if (ok) {
      r.distanceMm = mm; r.sampledAtMs = now; r.status = DataStatus::Valid;
      r.edgeDetected = r.calibrated && mm > r.baselineMm + EdgeMarginMm;
      if (calibrating && sampleCount[e] < Samples && mm >= CalibrationMinMm && mm <= CalibrationMaxMm) {
        calibration[e][sampleCount[e]++] = mm;
        finishCalibration();
      }
    } else r.status = DataStatus::Invalid;
  }
}
template<class T> T fresh(T copy, uint32_t limit) {
  if (copy.status == DataStatus::Valid && uint32_t(millis() - copy.sampledAtMs) > limit)
    copy.status = DataStatus::Stale;
  return copy;
}
}

bool beginSensors(SensorLayout layout) {
  singleSensorBench = layout == SensorLayout::SingleSensorBench;
  running = false; fault = true; calibrating = false; imuStarted = false;
  distance = {}; edge = {}; infrared = {}; imu = {}; tofDiagnostic = {};
  for (uint8_t i = 0; i < 14; ++i) {
    distance[i].directionDeg = infrared[i].directionDeg = i * 360.0f / 14;
    irSeen[i] = false;
  }
  const float edgeAngles[4] = {0, 180, 270, 90};
  for (uint8_t i = 0; i < 4; ++i) { edge[i].directionDeg = edgeAngles[i]; holdLow(Team6Pins::EdgeXshut[i]); }
  // OD HIGH is release, not driven HIGH. Pull-up is on ESP32's 3.3V rail.
  gpio_set_level(static_cast<gpio_num_t>(Team6Pins::Request), 1);
  gpio_set_direction(static_cast<gpio_num_t>(Team6Pins::Request), GPIO_MODE_INPUT_OUTPUT_OD);
  gpio_set_pull_mode(static_cast<gpio_num_t>(Team6Pins::Request), GPIO_PULLUP_ONLY);
  pinMode(Team6Pins::Ack, INPUT_PULLUP);
  for (uint8_t pin : Team6Pins::IrSelect) { digitalWrite(pin, LOW); pinMode(pin, OUTPUT); }
  pinMode(Team6Pins::IrSignal, INPUT_PULLUP);
  pinMode(Team6Pins::ImuInt, INPUT); // latch is cleared by INT_STATUS polling
  irIndex = 0; selectIr(0);
  bool resetOk = false;
  for (uint8_t attempt = 0; attempt < 6 && !resetOk; ++attempt) {
    link.begin(millis(), ackHigh());
    delay(100); // bounded boot/retry window, only during inhibited startup
    resetOk = command(true);
  }
  if (!resetOk) { latchFault("Nano RESET/ACK failed"); return false; }
  Wire.end();
  if (!Wire.begin(Team6Pins::Sda, Team6Pins::Scl, 100000)) { latchFault("I2C begin failed"); return false; }
  Wire.setTimeOut(5);
  for (uint8_t i = 0; i < 18; ++i) {
    // Advance all 14 Nano slots even on the bench: subsequent STEP requests
    // must be heartbeats, not releases of another physical sensor.
    if (i < 14) {
      if (!command(false)) { latchFault("Nano STEP/ACK failed"); return false; }
    } else if (!singleSensorBench) releasePin(Team6Pins::EdgeXshut[i - 14]);
    if (singleSensorBench && i != 0) {
      // Never release the four downward sensors; only Nano's unused outputs
      // are advanced. Reject an unexpected second sensor at default address.
      delay(10);
      if (probe(0x29) || !probe(0x30)) { latchFault("bench mode: unexpected/missing ToF"); return false; }
      continue;
    }
    delay(10);
    tof[i] = VL53L0X(); // restore object's default address after physical reset
    tof[i].setTimeout(100);
    if (!tof[i].init()) { latchFault("ToF initialization failed"); return false; }
    tof[i].setAddress(0x30 + i);
    if (!probe(0x30 + i) || probe(0x29)) { latchFault("ToF address assignment failed"); return false; }
    if (!tof[i].setMeasurementTimingBudget(20000)) { latchFault("ToF timing budget failed"); return false; }
    tof[i].startContinuous(30);
    // Already assigned sensors must remain at their addresses after each STEP.
    for (uint8_t j = 0; j <= i; ++j) if (!probe(0x30 + j)) { latchFault("ToF lost during assignment"); return false; }
  }
  imuStarted = initializeImu();
  if (!imuStarted) imu.status = DataStatus::Invalid;
  lastService = lastHeartbeat = millis(); lastImu = 0;
  scanPhase = edgeIndex = ringIndex = 0;
  fault = false; running = true;
  error = imuStarted ? "none" : "MPU6050 initialization failed";
  return imuStarted;
}

void updateSensors() {
  const uint32_t now = millis();
  pollIr(now);
  if (!running || fault) return;
  if (uint32_t(now - lastService) > Team6Sync::MaximumServiceGapMs) {
    latchFault("updateSensors service gap >25ms"); return;
  }
  lastService = now;
  tickLink();
  if (link.state == Team6Sync::Master::Failed) { latchFault("Nano link fault; explicit restart required"); return; }
  if (link.completed) { link.completed = false; lastHeartbeat = now; }
  if (link.state == Team6Sync::Master::Idle && uint32_t(now - lastHeartbeat) >= Team6Sync::HeartbeatMs) {
    if (!link.start(false, now, ackHigh())) { latchFault("Nano unexpected ACK"); return; }
    driveRequest();
  }
  // Two edge samples for each ring sample: prioritize all four downward sensors.
  if (singleSensorBench) pollTof(0);
  else if (scanPhase++ % 3 != 2) { pollTof(14 + edgeIndex); edgeIndex = (edgeIndex + 1) % 4; }
  else { pollTof(ringIndex); ringIndex = (ringIndex + 1) % 14; }
  tickLink(); // keep handshake serviced between bounded I2C work
  if (link.state == Team6Sync::Master::Failed) { latchFault("Nano link fault"); return; }
  pollImu(now);
  if (calibrating && uint32_t(now - calibrationStart) > 5000) {
    calibrating = false; error = "edge calibration timeout";
  }
}
DistanceReadings getDistanceReadings() { auto out = distance; for (auto& r : out) r = fresh(r, RingStaleMs); return out; }
EdgeReadings getEdgeReadings() { auto out = edge; for (auto& r : out) r = fresh(r, EdgeStaleMs); return out; }
InfraredReadings getInfraredReadings() {
  auto out = infrared;
  for (uint8_t i = 0; i < 14; ++i) {
    out[i] = fresh(out[i], IrStaleMs);
    out[i].carrierDetected = out[i].status == DataStatus::Valid && irSeen[i] && uint32_t(millis() - irLastHit[i]) <= IrHoldMs;
    out[i].authorizedDetected = AcceptCarrierAsAuthorization && out[i].carrierDetected;
  }
  return out;
}
ImuReading getImuReading() { return fresh(imu, ImuStaleMs); }
TofDiagnostic getTofDiagnostic(uint8_t index) {
  return index < tofDiagnostic.size() ? tofDiagnostic[index] : TofDiagnostic{};
}
bool sensorLinkHealthy() {
  return running && !fault && link.state != Team6Sync::Master::Failed &&
         uint32_t(millis() - lastService) <= Team6Sync::MaximumServiceGapMs;
}
bool startEdgeCalibration() {
  if (singleSensorBench) { error = "bench mode: no downward sensors"; return false; }
  if (!sensorLinkHealthy() || calibrating) return false;
  for (auto& r : edge) r.calibrated = false;
  for (auto& n : sampleCount) n = 0;
  calibrationStart = millis(); calibrating = true; error = "calibrating"; return true;
}
bool edgeCalibrationActive() { return calibrating; }
bool allEdgesSafe() {
  if (singleSensorBench || !sensorLinkHealthy() || calibrating) return false;
  for (const auto& r : getEdgeReadings())
    if (r.status != DataStatus::Valid || !r.calibrated || r.edgeDetected) return false;
  return true;
}
const char* lastSensorError() { return error; }
}
#endif
