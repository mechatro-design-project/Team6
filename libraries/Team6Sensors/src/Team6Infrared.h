#pragma once
#include "Team6SensorConfig.h"

namespace Team6 {
static_assert(SensorConfig::IrMinLowUs <= SensorConfig::IrMaxLowUs, "Invalid IR LOW limits");
static_assert(SensorConfig::IrMinPeriodUs > SensorConfig::IrMaxLowUs &&
              SensorConfig::IrMinPeriodUs <= SensorConfig::IrMaxPeriodUs, "Invalid IR period limits");
static_assert(SensorConfig::IrRequiredPulses >= 2, "IR qualification requires pulse intervals");
// One instance per receiver. Three complete LOW pulses and two falling-to-falling
// periods qualify a signal. Initial LOW/partial pulses cannot count.
class InfraredPatternMatcher {
 public:
  void reset() { *this = InfraredPatternMatcher{}; }
  void onEdge(bool high, uint32_t atUs) {
    if (haveLevel_ && high == high_) return;
    haveLevel_ = true; high_ = high;
    if (!high) {
      periodUs_ = haveFall_ ? uint32_t(atUs - fallAtUs_) : 0;
      highUs_ = haveRise_ ? uint32_t(atUs - riseAtUs_) : 0;
      joinsPrevious_ = previousPulseValid_ && periodUs_ >= SensorConfig::IrMinPeriodUs &&
                       periodUs_ <= SensorConfig::IrMaxPeriodUs;
      if (!joinsPrevious_) invalidate();
      fallAtUs_ = atUs; haveFall_ = waitingForRise_ = true;
    } else {
      riseAtUs_ = atUs; haveRise_ = true;
      if (!waitingForRise_) return;
      waitingForRise_ = false;
      lowUs_ = atUs - fallAtUs_;
      if (lowUs_ < SensorConfig::IrMinLowUs || lowUs_ > SensorConfig::IrMaxLowUs) {
        invalidate(); return;
      }
      pulses_ = joinsPrevious_ ? uint8_t(pulses_ + (pulses_ < SensorConfig::IrRequiredPulses)) : 1;
      previousPulseValid_ = true;
      if (pulses_ >= SensorConfig::IrRequiredPulses) { matched_ = true; matchedAtUs_ = atUs; }
    }
  }
  void expire(uint32_t nowUs) {
    if (waitingForRise_ && uint32_t(nowUs - fallAtUs_) > SensorConfig::IrMaxLowUs) {
      waitingForRise_ = false; invalidate();
    }
    if (matched_ && uint32_t(nowUs - matchedAtUs_) >= SensorConfig::IrAuthorizationHoldMs * 1000) invalidate();
    if (haveFall_ && uint32_t(nowUs - fallAtUs_) > SensorConfig::IrMaxPeriodUs + SensorConfig::IrMaxLowUs) {
      pulses_ = 0; previousPulseValid_ = false;
    }
  }
  bool matched() const { return matched_; }
  uint32_t matchedAtUs() const { return matchedAtUs_; }
  uint32_t lowWidthUs() const { return lowUs_; }
  uint32_t highWidthUs() const { return highUs_; }
  uint32_t periodUs() const { return periodUs_; }
  uint8_t consecutivePulses() const { return pulses_; }
 private:
  void invalidate() { pulses_ = 0; previousPulseValid_ = false; matched_ = false; }
  bool haveLevel_ = false, high_ = true, haveFall_ = false, haveRise_ = false;
  bool waitingForRise_ = false, joinsPrevious_ = false, previousPulseValid_ = false, matched_ = false;
  uint8_t pulses_ = 0;
  uint32_t fallAtUs_ = 0, riseAtUs_ = 0, matchedAtUs_ = 0;
  uint32_t lowUs_ = 0, highUs_ = 0, periodUs_ = 0;
};
}
