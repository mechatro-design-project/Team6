#pragma once
#include <stdint.h>

namespace Team6 {
namespace SensorConfig {
// Provisional limits: validate refresh periods and stopping distance with all sensors.
constexpr uint32_t RingStaleMs = 300, EdgeStaleMs = 150, ImuStaleMs = 100;
constexpr uint32_t IrStaleMs = 100, IrHoldMs = 200;
// Measured bracelet: 37.7-37.8kHz carrier, ~750us burst every ~25ms.
// KY-022 demodulates the carrier; qualify its active-LOW pulse envelope only.
constexpr uint32_t IrMinLowUs = 300, IrMaxLowUs = 1200;
constexpr uint32_t IrMinPeriodUs = 22200, IrMaxPeriodUs = 28600;
constexpr uint8_t IrRequiredPulses = 3;
constexpr uint32_t IrAuthorizationHoldMs = 100;
// Sample the settled MUX output, then select the NEXT channel on each timer tick.
// 14 channels revisit every 280us nominally; measured pulse widths are quantized.
constexpr uint32_t IrScanSlotUs = 20, IrMaximumTimerGapUs = 100;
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
