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
#include <driver/gptimer.h>
#include <soc/gpio_struct.h>
#include "../libraries/Team6Sensors/src/Team6Pins.h"
#include "../libraries/Team6Sensors/src/Team6Sync.h"

struct FakeTimer {
  bool running = false, enabled = false, allocated = false;
  uint64_t nextUs = 0, periodUs = 20;
  gptimer_alarm_cb_t callback = nullptr;
  void* arg = nullptr;
} timer;
gpio_dev_t GPIO;
namespace Fake {
struct Device {
  bool connected = true, enabled = false, ready = false;
  uint8_t address = 0x29, code = 11;
  uint16_t mm = 100;
  uint64_t nextUs = 0;
  uint32_t periodUs = 30000;
};
std::array<Device, 18> devices;
struct IrSignal { uint32_t periodUs = 0, lowUs = 700, phaseUs = 0; bool stuckLow = false; };
std::array<IrSignal, 14> irSignals;
std::array<int, 64> levels{};
Team6Sync::Slave nano;
uint32_t appliedGeneration = 0;
uint8_t appliedCount = 0;
uint64_t nowUs = 0;
unsigned transactions = 0, gpioReads = 0;
int timerFailure = 0;
bool suppressTimer = false;
uint8_t txAddress = 0, reg = 0, rxIndex = 0, txCount = 0;
uint8_t tx[16]{}, rx[32]{};

int channel() {
  int result = 0;
  for (unsigned b = 0; b < 4; ++b) result |= levels[Team6Pins::IrSelect[b]] << b;
  return result;
}
bool irHigh() {
  const int c = channel();
  if (c >= 14) return true;
  const auto& s = irSignals[c];
  return !s.stuckLow && (!s.periodUs || (nowUs + s.phaseUs) % s.periodUs >= s.lowUs);
}
void enable(unsigned i, bool enabled) {
  auto& d = devices[i];
  if (d.enabled == enabled) return;
  d.enabled = enabled; d.address = 0x29; d.ready = false; d.nextUs = 0;
}
void advanceUs(uint32_t us) {
  const uint64_t end = nowUs + us;
  while (nowUs < end) {
    nowUs += std::min<uint64_t>(20, end - nowUs);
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
    if (timer.running && nowUs >= timer.nextUs) {
      timer.nextUs = nowUs + timer.periodUs;
      if (!suppressTimer && timer.callback) timer.callback(&timer, nullptr, timer.arg);
    }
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
  devices = {}; levels.fill(HIGH); irSignals = {};
  nowUs = 0; transactions = gpioReads = 0;
  appliedGeneration = 0; appliedCount = 0;
  timerFailure = 0; suppressTimer = false; timer = {};
  nano.begin(0, true);
}
}

uint32_t millis() { return uint32_t(Fake::nowUs / 1000); }
uint32_t micros() { return uint32_t(Fake::nowUs); }
void delay(uint32_t ms) { Fake::advanceUs(ms * 1000); }
void digitalWrite(uint8_t pin, int level) { Fake::levels[pin] = level; }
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
int gptimer_new_timer(const gptimer_config_t*, gptimer_handle_t* out) {
  if (Fake::timerFailure == 1) return 99;
  timer.allocated = true; *out = &timer; return ESP_OK;
}
int gptimer_register_event_callbacks(gptimer_handle_t t, const gptimer_event_callbacks_t* callbacks, void* arg) {
  if (Fake::timerFailure == 2) return 99;
  t->callback = callbacks->on_alarm; t->arg = arg; return ESP_OK;
}
int gptimer_set_alarm_action(gptimer_handle_t t, const gptimer_alarm_config_t* alarm) {
  if (Fake::timerFailure == 3) return 99;
  t->periodUs = alarm->alarm_count; return ESP_OK;
}
int gptimer_enable(gptimer_handle_t t) { if (Fake::timerFailure == 4) return 99; t->enabled = true; return ESP_OK; }
int gptimer_start(gptimer_handle_t t) {
  if (Fake::timerFailure == 5) return 99;
  t->running = true; t->nextUs = Fake::nowUs + t->periodUs; return ESP_OK;
}
int gptimer_stop(gptimer_handle_t t) { t->running = false; return ESP_OK; }
int gptimer_disable(gptimer_handle_t t) { t->enabled = false; return ESP_OK; }
int gptimer_del_timer(gptimer_handle_t t) { t->allocated = false; return ESP_OK; }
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

  // All 14 receivers can qualify concurrently despite independent burst phases.
  for (unsigned i = 0; i < 14; ++i) Fake::irSignals[i] = {25000, 700, i * 1373, false};
  run(90);
  auto ir = getInfraredReadings();
  for (const auto& r : ir) assert(r.status == DataStatus::Valid && r.authorizedDetected);
  // Keep all directions refreshed across repeated periods and 20ms main-loop work.
  for (unsigned i = 0; i < 30; ++i) {
    Fake::advanceUs(20000); updateSensors();
    for (const auto& r : getInfraredReadings()) assert(r.authorizedDetected);
  }
  Fake::irSignals[1].periodUs = 50000; // valid width, wrong frequency
  Fake::irSignals[2].lowUs = 2500;    // valid frequency, wrong width
  Fake::irSignals[3] = {1000, 500, 0, false}; // old 1kHz waveform must be rejected
  Fake::irSignals[4].stuckLow = true;
  run(150); ir = getInfraredReadings();
  assert(ir[0].authorizedDetected && ir[5].authorizedDetected);
  for (unsigned i = 1; i <= 4; ++i) assert(!ir[i].authorizedDetected);
  Fake::irSignals = {}; run(101);
  for (const auto& r : getInfraredReadings()) assert(!r.authorizedDetected);

  // A delayed timer scan cannot invent a pulse or preserve old qualification.
  for (auto& s : Fake::irSignals) s = {25000, 700, 0, false};
  run(90); assert(getInfraredReadings()[0].authorizedDetected);
  Fake::suppressTimer = true; run(101);
  for (const auto& r : getInfraredReadings()) assert(r.status == DataStatus::Stale && !r.authorizedDetected);
  Fake::suppressTimer = false; run(1);
  for (const auto& r : getInfraredReadings()) assert(!r.authorizedDetected);
  assert(getInfraredDiagnostic(0).timingResets > 0);
  run(90); assert(getInfraredReadings()[0].authorizedDetected);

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
  for (auto& s : Fake::irSignals) s = {500, 250, 0, false};
  Fake::advanceUs(50000); updateSensors();
  for (const auto& r : getInfraredReadings()) assert(r.status == DataStatus::Invalid && !r.authorizedDetected);

  // Sparse bench addresses and front-only calibration use the same implementation.
  Fake::reset();
  for (unsigned i = 2; i < 18; ++i) Fake::devices[i].connected = i == 14;
  Fake::devices[14].mm = 39;
  assert(beginSensors(SensorLayout::DualSensorFrontBench));
  assert(Fake::devices[0].address == 0x30 && Fake::devices[1].address == 0x31 && Fake::devices[14].address == 0x3E);
  assert(startEdgeCalibration()); run(700);
  assert(getEdgeReadings()[0].calibrated && getEdgeReadings()[0].baselineMm == 39);
  assert(!getEdgeReadings()[1].calibrated && !allEdgesSafe());

  // Every timer setup failure must invalidate IR and release its timer resource.
  for (int stage = 1; stage <= 5; ++stage) {
    Fake::timerFailure = stage;
    assert(!beginSensors(SensorLayout::DualSensorFrontBench)); run(100);
    assert(!timer.allocated && !timer.running && !timer.enabled);
    for (const auto& r : getInfraredReadings()) assert(r.status == DataStatus::Invalid && !r.authorizedDetected);
  }
  std::puts("PASS: actual acquisition, 18 addresses, four-edge calibration, invalid/range failure, stale data, faults, IR directions and sparse bench");
}
