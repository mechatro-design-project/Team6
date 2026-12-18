#if defined(ARDUINO_ARCH_ESP32)
#include "Team6Sensors.h"
#include "Team6Pins.h"
#include "Team6Sync.h"
#include "Team6SensorConfig.h"
#include "Team6SensorPolicy.h"
#include "Team6Infrared.h"
#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <driver/gpio.h>
#include <algorithm>

namespace Team6 {
namespace {
using namespace SensorConfig;
constexpr uint8_t Samples = CalibrationSamples;
static_assert(Samples >= 2 && Samples % 2 == 0, "Calibration requires an even sample count");
constexpr uint8_t ImuAddress = 0x68;
VL53L0X tof[18];
DistanceReadings distance;
EdgeReadings edge;
InfraredReadings infrared;
ImuReading imu;
std::array<TofDiagnostic, 18> tofDiagnostic;
std::array<InfraredDiagnostic, 14> irDiagnostic;
Team6Sync::Master link;
bool running = false, fault = true, calibrating = false, imuStarted = false;
uint8_t benchSensorCount = 0; // 0 = full robot; 1 or 2 = bench subset
bool benchFrontEdge = false;
bool irStarted = false;
bool irIsrAttached = false;
const char* error = "not initialized";
uint32_t lastService = 0, lastHeartbeat = 0, lastImu = 0, calibrationStart = 0;
uint8_t scanPhase = 0, edgeIndex = 0, ringIndex = 0, irIndex = 0;
uint32_t irSelectedAt = 0;
uint32_t irLastHit[14]{};
bool irSeen[14]{};
uint32_t irAuthorizedAt[14]{};
bool irAuthorizedSeen[14]{};
struct IrEdge { uint32_t atUs; bool high; };
constexpr uint8_t IrBufferSize = 64;
IrEdge irEdges[IrBufferSize];
uint8_t irEdgeCount = 0;
bool irOverflow = false, irCapturing = false, irWindowOverflow = false;
portMUX_TYPE irMux = portMUX_INITIALIZER_UNLOCKED;
InfraredPatternMatcher irMatcher;
uint16_t calibration[4][Samples]{};
uint8_t sampleCount[4]{};

bool tofEnabled(uint8_t i) {
  return !benchSensorCount || i < benchSensorCount || (benchFrontEdge && i == 14);
}
uint8_t calibrationEdgeCount() { return benchFrontEdge ? 1 : 4; }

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
  for (uint8_t i = 0; i < count; ++i) bytes[i] = static_cast<uint8_t>(Wire.read());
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
void onIrEdge(void*) {
  portENTER_CRITICAL_ISR(&irMux);
  const uint32_t atUs = micros();
  const bool high = digitalRead(Team6Pins::IrSignal) == HIGH;
  if (irCapturing && uint32_t(atUs - irSelectedAt) >= IrSettleUs) {
    if (irEdgeCount < IrBufferSize) irEdges[irEdgeCount++] = {atUs, high};
    else irOverflow = true;
  }
  portEXIT_CRITICAL_ISR(&irMux);
}
void selectIr(uint8_t channel) {
  portENTER_CRITICAL(&irMux);
  irCapturing = false;
  for (uint8_t b = 0; b < 4; ++b) digitalWrite(Team6Pins::IrSelect[b], (channel >> b) & 1);
  irSelectedAt = micros();
  irEdgeCount = 0; irOverflow = false;
  irCapturing = irStarted;
  portEXIT_CRITICAL(&irMux);
  irWindowOverflow = false; irMatcher.reset();
}
bool initializeIr() {
  const auto pin = static_cast<gpio_num_t>(Team6Pins::IrSignal);
  const auto installed = gpio_install_isr_service(0);
  if (installed != ESP_OK && installed != ESP_ERR_INVALID_STATE) return false;
  if (gpio_set_intr_type(pin, GPIO_INTR_ANYEDGE) != ESP_OK) return false;
  if (gpio_isr_handler_add(pin, onIrEdge, nullptr) != ESP_OK) return false;
  irIsrAttached = true;
  return true;
}
void pollIr(uint32_t now) {
  if (!irStarted || uint32_t(micros() - irSelectedAt) < IrSettleUs) return;
  IrEdge pending[IrBufferSize];
  portENTER_CRITICAL(&irMux);
  const uint8_t count = irEdgeCount;
  for (uint8_t i = 0; i < count; ++i) pending[i] = irEdges[i];
  irEdgeCount = 0;
  irWindowOverflow = irWindowOverflow || irOverflow;
  irOverflow = false;
  portEXIT_CRITICAL(&irMux);
  const uint32_t nowUs = micros();
  now = millis();
  for (uint8_t i = 0; i < count; ++i) {
    if (!pending[i].high) { irLastHit[irIndex] = now - (nowUs - pending[i].atUs) / 1000; irSeen[irIndex] = true; }
    if (!irWindowOverflow) irMatcher.onEdge(pending[i].high, pending[i].atUs);
  }
  auto& r = infrared[irIndex];
  if (digitalRead(Team6Pins::IrSignal) == LOW) { irLastHit[irIndex] = now; irSeen[irIndex] = true; }
  if (!irWindowOverflow && irMatcher.matched()) {
    irAuthorizedAt[irIndex] = now - (nowUs - irMatcher.matchedAtUs()) / 1000;
    irAuthorizedSeen[irIndex] = true;
  }
  if (irWindowOverflow) irAuthorizedSeen[irIndex] = false;
  r.carrierDetected = SensorPolicy::carrierActive(irSeen[irIndex], irLastHit[irIndex], now);
  r.authorizedDetected = irAuthorizedSeen[irIndex] && uint32_t(now - irAuthorizedAt[irIndex]) <= IrAuthorizationHoldMs;
  r.sampledAtMs = now; r.status = irWindowOverflow ? DataStatus::Invalid : DataStatus::Valid;
  auto& diag = irDiagnostic[irIndex];
  diag.lowUs = irMatcher.lowWidthUs(); diag.highUs = irMatcher.highWidthUs();
  diag.consecutiveCycles = irMatcher.consecutiveCycles();
  diag.captureOverflow = irWindowOverflow; diag.sampledAtMs = now;
  if (uint32_t(nowUs - irSelectedAt) >= IrChannelWindowUs) {
    irIndex = (irIndex + 1) % (benchSensorCount ? benchSensorCount : 14);
    selectIr(irIndex);
  }
}
int16_t signed16(const uint8_t* p) { return static_cast<int16_t>((uint16_t(p[0]) << 8) | p[1]); }
void pollImu(uint32_t now) {
  if (!imuStarted || uint32_t(now - lastImu) < ImuPeriodMs) return;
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
  const uint8_t count = calibrationEdgeCount();
  for (uint8_t i = 0; i < count; ++i) if (sampleCount[i] != Samples) return;
  uint16_t baseline[4];
  for (uint8_t i = 0; i < count; ++i) {
    std::sort(calibration[i], calibration[i] + Samples);
    baseline[i] = (uint32_t(calibration[i][Samples / 2 - 1]) + calibration[i][Samples / 2]) / 2;
    if (calibration[i][Samples - 1] - calibration[i][0] > CalibrationSpreadMm) {
      calibrating = false; error = "edge calibration unstable"; return;
    }
  }
  for (uint8_t i = 0; i < count; ++i) {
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
  ok = ok && SensorPolicy::validTof((block[0] & 0x78) >> 3, mm);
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
}

bool beginSensors(SensorLayout layout) {
  portENTER_CRITICAL(&irMux);
  irCapturing = false;
  portEXIT_CRITICAL(&irMux);
  if (irIsrAttached) {
    gpio_isr_handler_remove(static_cast<gpio_num_t>(Team6Pins::IrSignal));
    irIsrAttached = false;
  }
  benchFrontEdge = layout == SensorLayout::DualSensorFrontBench;
  benchSensorCount = layout == SensorLayout::SingleSensorBench ? 1 :
                     (layout == SensorLayout::DualSensorBench || benchFrontEdge) ? 2 : 0;
  running = false; fault = true; calibrating = false; imuStarted = false; irStarted = false;
  distance = {}; edge = {}; infrared = {}; imu = {}; tofDiagnostic = {}; irDiagnostic = {};
  for (uint8_t i = 0; i < 14; ++i) {
    distance[i].directionDeg = DistanceDirectionsDeg[i];
    infrared[i].directionDeg = InfraredDirectionsDeg[i];
    irSeen[i] = false;
    irAuthorizedSeen[i] = false;
  }
  for (uint8_t i = 0; i < 4; ++i) { edge[i].directionDeg = EdgeDirectionsDeg[i]; holdLow(Team6Pins::EdgeXshut[i]); }
  // OD HIGH is release, not driven HIGH. Pull-up is on ESP32's 3.3V rail.
  gpio_set_level(static_cast<gpio_num_t>(Team6Pins::Request), 1);
  gpio_set_direction(static_cast<gpio_num_t>(Team6Pins::Request), GPIO_MODE_INPUT_OUTPUT_OD);
  gpio_set_pull_mode(static_cast<gpio_num_t>(Team6Pins::Request), GPIO_PULLUP_ONLY);
  pinMode(Team6Pins::Ack, INPUT_PULLUP);
  for (uint8_t pin : Team6Pins::IrSelect) { digitalWrite(pin, LOW); pinMode(pin, OUTPUT); }
  pinMode(Team6Pins::IrSignal, INPUT_PULLUP);
  pinMode(Team6Pins::ImuInt, INPUT); // latch is cleared by INT_STATUS polling
  irStarted = initializeIr();
  if (!irStarted) for (auto& r : infrared) r.status = DataStatus::Invalid;
  irIndex = 0; selectIr(0);
  bool resetOk = false;
  for (uint8_t attempt = 0; attempt < 6 && !resetOk; ++attempt) {
    link.begin(millis(), ackHigh());
    delay(100); // bounded boot/retry window, only during inhibited startup
    resetOk = command(true);
  }
  if (!resetOk) { latchFault("Nano RESET/ACK failed"); return false; }
  Wire.end();
  if (!Wire.begin(Team6Pins::Sda, Team6Pins::Scl, I2cClockHz)) { latchFault("I2C begin failed"); return false; }
  Wire.setTimeOut(I2cTimeoutMs);
  for (uint8_t i = 0; i < 18; ++i) {
    // Advance all 14 Nano slots even on the bench: subsequent STEP requests
    // must be heartbeats, not releases of another physical sensor.
    if (i < 14) {
      if (!command(false)) { latchFault("Nano STEP/ACK failed"); return false; }
    } else if (tofEnabled(i)) releasePin(Team6Pins::EdgeXshut[i - 14]);
    if (!tofEnabled(i)) {
      // Advance unused Nano outputs, but leave unused ESP32 XSHUT pins LOW.
      // Assigned sensors can have sparse indices (0, 1, 14).
      delay(10);
      if (probe(0x29)) { latchFault("bench mode: unexpected ToF"); return false; }
      for (uint8_t j = 0; j < i; ++j)
        if (tofEnabled(j) && !probe(0x30 + j)) { latchFault("bench mode: missing ToF"); return false; }
      continue;
    }
    delay(10);
    tof[i] = VL53L0X(); // restore object's default address after physical reset
    tof[i].setTimeout(TofTimeoutMs);
    if (!tof[i].init()) { latchFault("ToF initialization failed"); return false; }
    tof[i].setAddress(0x30 + i);
    if (!probe(0x30 + i) || probe(0x29)) { latchFault("ToF address assignment failed"); return false; }
    if (!tof[i].setMeasurementTimingBudget(TofTimingBudgetUs)) { latchFault("ToF timing budget failed"); return false; }
    tof[i].startContinuous(TofPeriodMs);
    // Already assigned sensors must remain at their addresses after each STEP.
    for (uint8_t j = 0; j <= i; ++j)
      if (tofEnabled(j) && !probe(0x30 + j)) { latchFault("ToF lost during assignment"); return false; }
  }
  imuStarted = initializeImu();
  if (!imuStarted) imu.status = DataStatus::Invalid;
  irIndex = 0; selectIr(0); // discard capture accumulated during blocking startup
  lastService = lastHeartbeat = millis(); lastImu = 0;
  scanPhase = edgeIndex = ringIndex = 0;
  fault = false; running = true;
  error = !irStarted ? "IR interrupt initialization failed" :
          !imuStarted ? "MPU6050 initialization failed" : "none";
  return imuStarted && irStarted;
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
  if (calibrating && uint32_t(now - calibrationStart) > CalibrationTimeoutMs) {
    calibrating = false; error = "edge calibration timeout";
  }
  // Do not combine ToF and IMU timeout budgets in one update. At most one
  // device poll per call (ToF <=5 Wire calls, IMU <=4, each bounded by 5ms).
  if (imuStarted && uint32_t(now - lastImu) >= ImuPeriodMs) pollImu(now);
  else if (benchFrontEdge && scanPhase++ % 3 != 2) pollTof(14);
  else if (benchSensorCount) { pollTof(ringIndex); ringIndex = (ringIndex + 1) % benchSensorCount; }
  // Two edge samples for each ring sample: prioritize all four downward sensors.
  else if (scanPhase++ % 3 != 2) { pollTof(14 + edgeIndex); edgeIndex = (edgeIndex + 1) % 4; }
  else { pollTof(ringIndex); ringIndex = (ringIndex + 1) % 14; }
  if (uint32_t(millis() - now) > Team6Sync::MaximumServiceGapMs) {
    latchFault("sensor I/O service gap >25ms"); return;
  }
  tickLink(); // keep handshake serviced between bounded I2C work
  if (link.state == Team6Sync::Master::Failed) { latchFault("Nano link fault"); return; }
  pollIr(millis()); // drain interrupt capture after bounded I2C work
}
DistanceReadings getDistanceReadings() { auto out = distance; const auto now = millis(); for (auto& r : out) r = SensorPolicy::fresh(r, now, RingStaleMs); return out; }
EdgeReadings getEdgeReadings() { auto out = edge; const auto now = millis(); for (auto& r : out) r = SensorPolicy::fresh(r, now, EdgeStaleMs); return out; }
bool edgeHasFallRisk(const EdgeReading& reading) {
  return SensorPolicy::fallRisk(SensorPolicy::fresh(reading, millis(), EdgeStaleMs));
}
InfraredReadings getInfraredReadings() {
  auto out = infrared;
  const auto now = millis();
  for (uint8_t i = 0; i < 14; ++i) {
    out[i] = SensorPolicy::fresh(out[i], now, IrStaleMs);
    out[i].carrierDetected = out[i].status == DataStatus::Valid && SensorPolicy::carrierActive(irSeen[i], irLastHit[i], now);
    out[i].authorizedDetected = out[i].status == DataStatus::Valid && irAuthorizedSeen[i] &&
                              uint32_t(now - irAuthorizedAt[i]) <= IrAuthorizationHoldMs;
  }
  return out;
}
ImuReading getImuReading() { return SensorPolicy::fresh(imu, millis(), ImuStaleMs); }
TofDiagnostic getTofDiagnostic(uint8_t index) {
  return index < tofDiagnostic.size() ? tofDiagnostic[index] : TofDiagnostic{};
}
InfraredDiagnostic getInfraredDiagnostic(uint8_t index) {
  return index < irDiagnostic.size() ? irDiagnostic[index] : InfraredDiagnostic{};
}
bool sensorLinkHealthy() {
  return running && !fault && link.state != Team6Sync::Master::Failed &&
         uint32_t(millis() - lastService) <= Team6Sync::MaximumServiceGapMs;
}
bool startEdgeCalibration() {
  if (benchSensorCount && !benchFrontEdge) { error = "bench mode: no downward sensors"; return false; }
  if (!sensorLinkHealthy() || calibrating) return false;
  for (auto& r : edge) r.calibrated = false;
  for (auto& n : sampleCount) n = 0;
  calibrationStart = millis(); calibrating = true; error = "calibrating"; return true;
}
bool edgeCalibrationActive() { return calibrating; }
bool allEdgesSafe() {
  if (benchSensorCount || !sensorLinkHealthy() || calibrating) return false;
  for (const auto& r : getEdgeReadings())
    if (SensorPolicy::fallRisk(r)) return false;
  return true;
}
const char* lastSensorError() { return error; }
}
#endif
