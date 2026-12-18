// Compile the actual acquisition implementation against simulated I2C/GPIO.
// This checks software contracts; it does not qualify electrical or optical behavior.
#include <cassert>
#include <cstdio>
#include <array>
#include <algorithm>
#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <driver/gpio.h>
#include "../libraries/Team6Sensors/src/Team6Pins.h"
#include "../libraries/Team6Sensors/src/Team6Sync.h"

namespace Fake {
struct Device {
  bool connected = true, enabled = false, ready = false;
  uint8_t address = 0x29, code = 11;
  uint16_t mm = 100;
  uint64_t nextUs = 0;
  uint32_t periodUs = 30000;
};
std::array<Device, 18> devices;
std::array<uint32_t, 14> irHalfUs{}; // 0=no signal; otherwise demodulated pulse half-period
std::array<int, 64> levels{};
Team6Sync::Slave nano;
uint32_t appliedGeneration = 0;
uint8_t appliedCount = 0;
uint64_t nowUs = 0;
unsigned transactions = 0, gpioReads = 0;
bool irqAvailable = true;
void (*irq)(void*) = nullptr;
void* irqArg = nullptr;
bool previousIrHigh = true;
uint8_t txAddress = 0, reg = 0, rxIndex = 0, txCount = 0;
uint8_t tx[16]{}, rx[32]{};

int channel() {
  int result = 0;
  for (unsigned b = 0; b < 4; ++b) result |= levels[Team6Pins::IrSelect[b]] << b;
  return result;
}
bool irHigh() {
  const int c = channel();
  return c >= 14 || !irHalfUs[c] || (nowUs / irHalfUs[c]) % 2 != 0;
}
void emitIr() {
  const bool high = irHigh();
  if (high != previousIrHigh) { previousIrHigh = high; if (irq) irq(irqArg); }
}
void enable(unsigned i, bool enabled) {
  auto& d = devices[i];
  if (d.enabled == enabled) return;
  d.enabled = enabled; d.address = 0x29; d.ready = false; d.nextUs = 0;
}
void advanceUs(uint32_t us) {
  const uint64_t end = nowUs + us;
  while (nowUs < end) {
    nowUs += std::min<uint64_t>(50, end - nowUs);
    nano.tick(uint32_t(nowUs / 1000), levels[Team6Pins::Request] != LOW);
    if (nano.resetGeneration != appliedGeneration) {
      for (unsigned i = 0; i < 14; ++i) enable(i, false);
      appliedCount = 0; appliedGeneration = nano.resetGeneration;
    }
    while (appliedCount < nano.enabledCount) enable(appliedCount++, true);
    for (auto& d : devices) {
      if (d.enabled && d.nextUs && nowUs >= d.nextUs) {
        d.ready = true; d.nextUs = nowUs + d.periodUs;
      }
    }
    emitIr();
  }
}
int find(uint8_t address) {
  int found = -1;
  for (unsigned i = 0; i < devices.size(); ++i) {
    const auto& d = devices[i];
    if (d.connected && d.enabled && d.address == address) {
      if (found != -1) return -1; // address collision
      found = int(i);
    }
  }
  return found;
}
void reset() {
  devices = {}; levels.fill(HIGH); irHalfUs.fill(0);
  nowUs = 0; transactions = gpioReads = 0;
  appliedGeneration = 0; appliedCount = 0;
  irqAvailable = true; irq = nullptr; irqArg = nullptr; previousIrHigh = true;
  nano.begin(0, true);
}
}

uint32_t millis() { return uint32_t(Fake::nowUs / 1000); }
uint32_t micros() { return uint32_t(Fake::nowUs); }
void delay(uint32_t ms) { Fake::advanceUs(ms * 1000); }
void digitalWrite(uint8_t pin, int level) { Fake::levels[pin] = level; Fake::emitIr(); }
int digitalRead(uint8_t pin) {
  ++Fake::gpioReads;
  if (pin == Team6Pins::Ack) return !Fake::nano.ackLow;
  if (pin == Team6Pins::IrSignal) return Fake::irHigh();
  return Fake::levels[pin];
}
void pinMode(uint8_t, int) {}
int gpio_set_level(gpio_num_t pin, int level) { Fake::levels[pin] = level; return ESP_OK; }
int gpio_set_direction(gpio_num_t pin, int mode) {
  for (unsigned e = 0; e < 4; ++e)
    if (pin == Team6Pins::EdgeXshut[e]) Fake::enable(14 + e, mode == GPIO_MODE_INPUT);
  return ESP_OK;
}
int gpio_set_pull_mode(gpio_num_t, int) { return ESP_OK; }
int gpio_install_isr_service(int) { return Fake::irqAvailable ? ESP_OK : 99; }
int gpio_set_intr_type(gpio_num_t, int) { return ESP_OK; }
int gpio_isr_handler_add(gpio_num_t, void (*handler)(void*), void* arg) {
  Fake::irq = handler; Fake::irqArg = arg; return ESP_OK;
}
int gpio_isr_handler_remove(gpio_num_t) { Fake::irq = nullptr; return ESP_OK; }
FakeWire Wire;
void FakeWire::beginTransmission(uint8_t address) { Fake::txAddress = address; Fake::txCount = 0; }
std::size_t FakeWire::write(uint8_t byte) { Fake::tx[Fake::txCount++] = byte; return 1; }
uint8_t FakeWire::endTransmission(bool) {
  ++Fake::transactions;
  if (Fake::txAddress != 0x68 && Fake::find(Fake::txAddress) < 0) return 4;
  if (Fake::txCount) Fake::reg = Fake::tx[0];
  if (Fake::txCount > 1 && Fake::reg == 0x0B && Fake::txAddress != 0x68)
    Fake::devices[Fake::find(Fake::txAddress)].ready = false;
  return 0;
}
uint8_t FakeWire::requestFrom(uint8_t address, uint8_t count) {
  ++Fake::transactions;
  Fake::rxIndex = 0; std::fill(std::begin(Fake::rx), std::end(Fake::rx), uint8_t(0));
  if (address == 0x68) {
    if (Fake::reg == 0x75) Fake::rx[0] = 0x68;
    if (Fake::reg == 0x3A) Fake::rx[0] = 1;
    if (Fake::reg == 0x3B) Fake::rx[4] = 0x40; // +1g Z
  } else {
    const int i = Fake::find(address);
    if (i < 0) return 0;
    const auto& d = Fake::devices[i];
    if (Fake::reg == 0x13) Fake::rx[0] = d.ready ? 4 : 0;
    if (Fake::reg == 0x14) {
      Fake::rx[0] = uint8_t(d.code << 3);
      Fake::rx[10] = uint8_t(d.mm >> 8); Fake::rx[11] = uint8_t(d.mm);
    }
  }
  return count;
}
int FakeWire::read() { return Fake::rx[Fake::rxIndex++]; }
bool VL53L0X::init() { index_ = Fake::find(0x29); return index_ >= 0; }
void VL53L0X::setAddress(uint8_t address) { Fake::devices[index_].address = address; }
void VL53L0X::startContinuous(uint32_t periodMs) {
  auto& d = Fake::devices[index_]; d.periodUs = periodMs * 1000; d.nextUs = Fake::nowUs + d.periodUs;
}

#include "../libraries/Team6Sensors/src/Team6Sensors.cpp"

void run(unsigned ms) {
  for (unsigned i = 0; i < ms; ++i) { Fake::advanceUs(1000); Team6::updateSensors(); }
}

int main() {
  using namespace Team6;
  Fake::reset();
  updateSensors(); // must not read an unconfigured GPIO before beginSensors()
  assert(Fake::gpioReads == 0 && Fake::transactions == 0);
  assert(getDistanceReadings()[0].status == DataStatus::NotReady);
  assert(edgeHasFallRisk(getEdgeReadings()[0]) && !allEdgesSafe());

  for (unsigned i = 14; i < 18; ++i) Fake::devices[i].mm = 40;
  assert(beginSensors());
  for (unsigned i = 0; i < 18; ++i) assert(Fake::devices[i].address == 0x30 + i);
  run(200);
  assert(sensorLinkHealthy());
  for (const auto& d : getDistanceReadings()) assert(d.status == DataStatus::Valid);
  assert(!allEdgesSafe());
  assert(startEdgeCalibration()); run(1000);
  assert(!edgeCalibrationActive() && allEdgesSafe());
  for (const auto& e : getEdgeReadings()) assert(e.calibrated && e.baselineMm == 40);
  Fake::devices[14].mm = 80; run(100);
  assert(getEdgeReadings()[0].edgeDetected && !allEdgesSafe());
  Fake::devices[14].mm = 0; run(100);
  auto front = getEdgeReadings()[0];
  assert(front.status == DataStatus::Invalid && edgeHasFallRisk(front) && !allEdgesSafe());
  assert(front.distanceMm == 80); // explicitly historical, never accepted as safe
  Fake::devices[14].mm = 40; run(100); assert(allEdgesSafe());
  Fake::devices[1].connected = false; run(200);
  assert(getDistanceReadings()[1].status == DataStatus::Invalid);
  assert(getDistanceReadings()[0].status == DataStatus::Valid);
  Fake::devices[1].connected = true;

  // Two authorized directions and one active but wrong-frequency direction.
  Fake::irHalfUs[0] = Fake::irHalfUs[5] = 500; Fake::irHalfUs[1] = 1000;
  run(500);
  auto ir = getInfraredReadings();
  assert(ir[0].authorizedDetected && ir[5].authorizedDetected);
  assert(ir[1].carrierDetected && !ir[1].authorizedDetected);
  assert(ir[2].status == DataStatus::Valid && !ir[2].authorizedDetected);
  Fake::irHalfUs.fill(0); run(500);
  for (const auto& r : getInfraredReadings()) assert(!r.authorizedDetected);

  const unsigned ioBefore = Fake::transactions;
  const auto snapshot = getEdgeReadings();
  getDistanceReadings(); getInfraredReadings(); getImuReading(); getTofDiagnostic();
  assert(Fake::transactions == ioBefore);
  Fake::advanceUs(151000); // no acquisition: getters must reject old data on their own
  assert(getEdgeReadings()[0].status == DataStatus::Stale);
  assert(edgeHasFallRisk(snapshot[0]) && !allEdgesSafe());
  updateSensors();
  assert(!sensorLinkHealthy() && getEdgeReadings()[0].status == DataStatus::Invalid);
  run(100); assert(!sensorLinkHealthy()); // faults require explicit restart
  assert(beginSensors()); run(100); assert(!allEdgesSafe()); // calibration was invalidated

  assert(startEdgeCalibration());
  for (unsigned i = 0; i < 30; ++i) { Fake::devices[14].mm = i % 2 ? 40 : 100; run(35); }
  assert(!edgeCalibrationActive() && !getEdgeReadings()[0].calibrated && !allEdgesSafe());
  Fake::devices[14].mm = 40;
  Fake::devices[17].nextUs = 0; Fake::devices[17].ready = false;
  assert(startEdgeCalibration()); run(5100);
  assert(!edgeCalibrationActive() && !getEdgeReadings()[0].calibrated && !allEdgesSafe());

  // Capture overflow must revoke permission instead of interpreting lost edges.
  const int overflowChannel = Fake::channel();
  Fake::irHalfUs.fill(100); Fake::advanceUs(50000); updateSensors();
  assert(getInfraredReadings()[overflowChannel].status == DataStatus::Invalid);
  assert(!getInfraredReadings()[overflowChannel].authorizedDetected);

  // Sparse bench addresses and front-only calibration use the same implementation.
  Fake::reset();
  for (unsigned i = 2; i < 18; ++i) Fake::devices[i].connected = i == 14;
  Fake::devices[14].mm = 39;
  assert(beginSensors(SensorLayout::DualSensorFrontBench));
  assert(Fake::devices[0].address == 0x30 && Fake::devices[1].address == 0x31 && Fake::devices[14].address == 0x3E);
  assert(startEdgeCalibration()); run(700);
  assert(getEdgeReadings()[0].calibrated && getEdgeReadings()[0].baselineMm == 39);
  assert(!getEdgeReadings()[1].calibrated && !allEdgesSafe());

  // All channels unmonitorable when interrupt initialization fails.
  Fake::irqAvailable = false;
  assert(!beginSensors(SensorLayout::DualSensorFrontBench)); run(100);
  for (const auto& r : getInfraredReadings()) assert(r.status == DataStatus::Invalid && !r.authorizedDetected);
  std::puts("PASS: actual acquisition, 18 addresses, four-edge calibration, invalid/range failure, stale data, faults, IR directions and sparse bench");
}
