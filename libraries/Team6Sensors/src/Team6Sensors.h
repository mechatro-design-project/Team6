#pragma once
#include <array>
#include <cstddef>
#include <stdint.h>

namespace Team6 {
constexpr std::size_t DISTANCE_SENSOR_COUNT = 14, EDGE_SENSOR_COUNT = 4, IR_SENSOR_COUNT = 14;
enum class DataStatus : uint8_t { NotReady, Valid, Invalid, Stale };
enum class SensorLayout : uint8_t { FullRobot, SingleSensorBench };
struct DistanceReading {
  float directionDeg = 0;
  uint16_t distanceMm = 0;
  DataStatus status = DataStatus::NotReady;
  uint32_t sampledAtMs = 0;
};
struct EdgeReading {
  float directionDeg = 0;
  uint16_t distanceMm = 0, baselineMm = 0;
  bool calibrated = false, edgeDetected = false;
  DataStatus status = DataStatus::NotReady;
  uint32_t sampledAtMs = 0;
};
struct InfraredReading {
  float directionDeg = 0;
  bool carrierDetected = false; // KY-022 output activity, held for 200ms
  bool authorizedDetected = false; // explicit policy; false by default, NOT sender authentication
  DataStatus status = DataStatus::NotReady;
  uint32_t sampledAtMs = 0;
};
struct ImuReading {
  std::array<float, 3> accelerationMmS2{}; // module X/Y/Z; not world coordinates
  std::array<float, 3> angularVelocityDps{};
  float temperatureC = 0;
  DataStatus status = DataStatus::NotReady;
  uint32_t sampledAtMs = 0;
};
// Raw diagnostic data is NOT a usable/safe distance reading.
struct TofDiagnostic {
  bool lastIoOk = false, hasResult = false;
  uint8_t readyBits = 0, rawDeviceStatus = 255;
  uint16_t rawMm = 0;
  uint32_t checkedAtMs = 0, resultAtMs = 0;
};
using DistanceReadings = std::array<DistanceReading, DISTANCE_SENSOR_COUNT>;
using EdgeReadings = std::array<EdgeReading, EDGE_SENSOR_COUNT>;
using InfraredReadings = std::array<InfraredReading, IR_SENSOR_COUNT>;

// Blocking startup only: motor power must be disconnected / driving inhibited.
// Bench: ONLY ToF 0 on Nano D2, KY-022 on MUX C0, and MPU6050.
// Other Nano XSHUT pins must be disconnected from sensors in this mode.
bool beginSensors(SensorLayout layout = SensorLayout::FullRobot);
void updateSensors(); // call continuously; no delay/serial printing in the acquisition loop
DistanceReadings getDistanceReadings();
EdgeReadings getEdgeReadings();
InfraredReadings getInfraredReadings();
ImuReading getImuReading();
TofDiagnostic getTofDiagnostic(uint8_t index = 0);
bool sensorLinkHealthy();
// Explicit, asynchronous calibration; call only on stationary, supported robot.
bool startEdgeCalibration();
bool edgeCalibrationActive();
bool allEdgesSafe(); // all four fresh + calibrated + below threshold + Nano healthy
const char* lastSensorError();
}
