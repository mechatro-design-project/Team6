#pragma once
#include <stdint.h>

namespace Team6 {
namespace SensorConfig {
// Provisional limits: validate refresh periods and stopping distance with all sensors.
constexpr uint32_t RingStaleMs = 300, EdgeStaleMs = 150, ImuStaleMs = 100;
constexpr uint32_t IrStaleMs = 400, IrHoldMs = 200, IrSettleUs = 50;
// Bracelet: 38kHz carrier gated ON 500us / OFF 500us (1kHz envelope).
// Compare the demodulated KY-022 output, not the 38kHz carrier itself.
constexpr uint32_t IrHalfPeriodUs = 500, IrToleranceUs = 150;
constexpr uint32_t IrPeriodToleranceUs = 100;
constexpr uint8_t IrRequiredCycles = 6;
constexpr uint32_t IrChannelWindowUs = 12000, IrAuthorizationHoldMs = 400;
constexpr uint32_t I2cClockHz = 100000, ImuPeriodMs = 20;
constexpr uint16_t I2cTimeoutMs = 5, TofTimeoutMs = 100;
constexpr uint32_t TofTimingBudgetUs = 20000, TofPeriodMs = 30;
constexpr uint16_t MinDistanceMm = 10, MaxDistanceMm = 2000;
constexpr uint16_t EdgeMarginMm = 25, CalibrationMinMm = 10, CalibrationMaxMm = 300;
constexpr uint16_t CalibrationSpreadMm = 20;
constexpr uint8_t CalibrationSamples = 16;
constexpr uint32_t CalibrationTimeoutMs = 5000;
// Clockwise from the front; edit these arrays when mounting angles change.
constexpr float DistanceDirectionsDeg[14] = {
  0, 360.0f/14, 720.0f/14, 1080.0f/14, 1440.0f/14, 1800.0f/14, 2160.0f/14,
  180, 2880.0f/14, 3240.0f/14, 3600.0f/14, 3960.0f/14, 4320.0f/14, 4680.0f/14
};
constexpr float InfraredDirectionsDeg[14] = {
  0, 360.0f/14, 720.0f/14, 1080.0f/14, 1440.0f/14, 1800.0f/14, 2160.0f/14,
  180, 2880.0f/14, 3240.0f/14, 3600.0f/14, 3960.0f/14, 4320.0f/14, 4680.0f/14
};
constexpr float EdgeDirectionsDeg[4] = {0, 180, 270, 90};
}
}
