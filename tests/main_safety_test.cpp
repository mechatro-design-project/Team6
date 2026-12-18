#include <Arduino.h>
#include <Team6Sensors.h>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

constexpr float PI = 3.14159265358979323846f;
static uint32_t clockMs = 0;
static std::array<uint32_t, 4> pinDuty{};
static bool calibrating = false;
static bool calibrated = false;
static bool safe = false;
static bool initialized = true;
static unsigned threatSensor = 0;

struct FakeSerial {
  int next = -1;

  void begin(unsigned) {}
  void println(const char*) {}
  int availableForWrite() { return 128; }
  size_t write(const uint8_t*, size_t length) { return length; }
  int available() { return next >= 0; }
  int read() {
    const int value = next;
    next = -1;
    return value;
  }
} Serial;

uint32_t millis() { return clockMs; }
void delayMicroseconds(uint32_t us) { clockMs += us / 1000; }
void pinMode(uint8_t, int) {}
void digitalWrite(uint8_t, int) {}
bool ledcAttach(uint8_t, uint32_t, uint8_t) { return true; }
bool ledcDetach(uint8_t) { return true; }
bool ledcWrite(uint8_t pin, uint32_t duty) {
  assert(pin >= 10 && pin <= 13);
  pinDuty[pin - 10] = duty;
  return true;
}

namespace Team6 {
bool beginSensors(SensorLayout layout) {
  assert(layout == SensorLayout::FullRobot);
  return initialized;
}
void updateSensors() {}
bool sensorLinkHealthy() { return initialized; }
bool startEdgeCalibration() {
  calibrating = true;
  return true;
}
bool edgeCalibrationActive() { return calibrating; }
bool allEdgesSafe() { return initialized && calibrated && !calibrating && safe; }
const char* lastSensorError() { return "fake sensor fault"; }

EdgeReadings getEdgeReadings() {
  EdgeReadings readings{};
  for (auto& edge : readings) edge.calibrated = calibrated;
  return readings;
}

DistanceReadings getDistanceReadings() {
  DistanceReadings readings{};
  for (size_t i = 0; i < readings.size(); ++i) {
    readings[i].distanceMm = i == threatSensor ? 300 : 1500;
    readings[i].status = DataStatus::Valid;
    readings[i].sampledAtMs = millis();
  }
  return readings;
}

InfraredReadings getInfraredReadings() { return {}; }
}  // namespace Team6

#include "../mekatoro_6.ino"

static bool braking() {
  return pinDuty == std::array<uint32_t, 4>{256, 256, 256, 256};
}

int main(int argc, char** argv) {
  assert(argc == 2);
  if (strcmp(argv[1], "initialization-failure") == 0) initialized = false;
  const bool turn = strcmp(argv[1], "turn") == 0;
  const bool forward = strcmp(argv[1], "forward") == 0;
  if (turn) threatSensor = 3;
  if (forward) threatSensor = 7;

  setup();
  assert(braking());
  if (!initialized) {
    loop();
    assert(robotMode == MODE_FAULT && braking() && !escapeActive());
    return 0;
  }

  loop();
  assert(robotMode == MODE_CALIBRATING && braking() && !escapeActive());
  clockMs += kCalibrationDelayMs;
  loop();
  assert(calibrating && braking() && !escapeActive());
  loop();
  assert(braking() && !escapeActive());

  if (strcmp(argv[1], "manual-stop-during-calibration") == 0) {
    Serial.next = 'x';
    loop();
    assert(robotMode == MODE_STOP);
  }
  calibrating = false;
  if (strcmp(argv[1], "calibration-failure") == 0) {
    loop();
    assert(robotMode == MODE_FAULT && braking() && !escapeActive());
    return 0;
  }

  calibrated = true;
  safe = true;
  loop();
  if (robotMode == MODE_STOP) {
    assert(braking() && !escapeActive());
    return 0;
  }
  assert(robotMode == MODE_ESCAPE && !braking());
  assert(escCtl.phase == (turn ? ESC_TURN : ESC_BURST));
  if (!turn) assert(escCtl.forward == forward);

  safe = false;
  loop();
  assert(robotMode == MODE_EDGE_STOP && braking() && !escapeActive());
  safe = true;
  Serial.next = 'g';
  loop();
  assert(robotMode == MODE_EDGE_STOP && braking() && !escapeActive());
  std::printf("main safety: %s OK\n", argv[1]);
}
