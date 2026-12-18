#pragma once
#include "Team6Sensors.h"
#include "Team6SensorConfig.h"

// Pure data rules shared by the ESP32 acquisition code and native tests.
namespace Team6 {
namespace SensorPolicy {
template<class T> T fresh(T reading, uint32_t now, uint32_t limitMs) {
  if (reading.status == DataStatus::Valid && uint32_t(now - reading.sampledAtMs) > limitMs)
    reading.status = DataStatus::Stale;
  return reading;
}
inline bool validTof(uint8_t deviceStatus, uint16_t mm) {
  return deviceStatus == 11 && mm >= SensorConfig::MinDistanceMm && mm <= SensorConfig::MaxDistanceMm;
}
inline bool fallRisk(const EdgeReading& reading) {
  return reading.status != DataStatus::Valid || !reading.calibrated || reading.edgeDetected ||
         reading.distanceMm > uint32_t(reading.baselineMm) + SensorConfig::EdgeMarginMm;
}
inline bool carrierActive(bool seen, uint32_t lastHitMs, uint32_t now) {
  return seen && uint32_t(now - lastHitMs) <= SensorConfig::IrHoldMs;
}
}
}
