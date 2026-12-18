#pragma once
#include "Team6SensorConfig.h"

namespace Team6 {
static_assert(SensorConfig::IrToleranceUs < SensorConfig::IrHalfPeriodUs, "IR tolerance must be smaller than the half-period");
static_assert(SensorConfig::IrRequiredCycles > 0, "IR pattern requires consecutive cycles");
static_assert(SensorConfig::IrChannelWindowUs > (SensorConfig::IrRequiredCycles + 1) * 2 * SensorConfig::IrHalfPeriodUs + SensorConfig::IrSettleUs,
              "IR channel window must accommodate complete cycles after settling");
// Feed actual level changes from ONE selected KY-022. No hardware calls or waits.
// The first edge establishes a boundary; partial pulses never count as a cycle.
class InfraredPatternMatcher {
 public:
  void reset() { *this = InfraredPatternMatcher{}; }
  void onEdge(bool high, uint32_t atUs) {
    if (haveEdge_ && high == high_) return;
    if (haveEdge_) {
      const uint32_t width = atUs - edgeAtUs_;
      const bool validHalf = width >= SensorConfig::IrHalfPeriodUs - SensorConfig::IrToleranceUs &&
                             width <= SensorConfig::IrHalfPeriodUs + SensorConfig::IrToleranceUs;
      if (high) {
        lowWidthUs_ = width; validLow_ = validHalf;
        if (!validHalf) cycles_ = 0;
      } else {
        highWidthUs_ = width;
        const uint64_t period = uint64_t(lowWidthUs_) + width;
        if (validLow_ && validHalf &&
            period >= 2 * SensorConfig::IrHalfPeriodUs - SensorConfig::IrPeriodToleranceUs &&
            period <= 2 * SensorConfig::IrHalfPeriodUs + SensorConfig::IrPeriodToleranceUs) {
          if (cycles_ < SensorConfig::IrRequiredCycles) ++cycles_;
          if (cycles_ >= SensorConfig::IrRequiredCycles) { matched_ = true; matchedAtUs_ = atUs; }
        } else cycles_ = 0;
        validLow_ = false;
      }
    }
    high_ = high; edgeAtUs_ = atUs; haveEdge_ = true;
  }
  bool matched() const { return matched_; }
  uint32_t matchedAtUs() const { return matchedAtUs_; }
  uint32_t lowWidthUs() const { return lowWidthUs_; }
  uint32_t highWidthUs() const { return highWidthUs_; }
  uint8_t consecutiveCycles() const { return cycles_; }
 private:
  bool haveEdge_ = false, high_ = true, matched_ = false, validLow_ = false;
  uint8_t cycles_ = 0;
  uint32_t edgeAtUs_ = 0, matchedAtUs_ = 0;
  uint32_t lowWidthUs_ = 0, highWidthUs_ = 0;
};
}
