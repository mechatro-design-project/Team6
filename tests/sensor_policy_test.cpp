#include <cassert>
#include <cstdio>
#include "../libraries/Team6Sensors/src/Team6SensorPolicy.h"
#include "../libraries/Team6Sensors/src/Team6Infrared.h"

using namespace Team6;

void pulse(InfraredPatternMatcher& matcher, uint32_t fall, uint32_t lowUs) {
  matcher.onEdge(false, fall); matcher.onEdge(true, fall + lowUs);
}
void train(InfraredPatternMatcher& matcher, uint32_t first, uint32_t periodUs, uint32_t lowUs, unsigned count) {
  for (unsigned i = 0; i < count; ++i) pulse(matcher, first + i * periodUs, lowUs);
}

int main() {
  assert(!SensorPolicy::validTof(11, 0));
  assert(!SensorPolicy::validTof(11, 9));
  assert(SensorPolicy::validTof(11, 10));
  assert(SensorPolicy::validTof(11, 2000));
  assert(!SensorPolicy::validTof(11, 2001));
  assert(!SensorPolicy::validTof(6, 8190));
  assert(!SensorPolicy::validTof(6, 100));

  EdgeReading e;
  assert(SensorPolicy::fallRisk(e));
  e.status = DataStatus::Valid; e.distanceMm = e.baselineMm = 39;
  assert(SensorPolicy::fallRisk(e)); // uncalibrated
  e.calibrated = true;
  assert(!SensorPolicy::fallRisk(e));
  e.distanceMm = 64; assert(!SensorPolicy::fallRisk(e));
  e.distanceMm = 65; assert(SensorPolicy::fallRisk(e));
  e.distanceMm = 39;
  for (auto status : {DataStatus::NotReady, DataStatus::Invalid, DataStatus::Stale}) {
    e.status = status; e.edgeDetected = false; assert(SensorPolicy::fallRisk(e));
  }
  e.status = DataStatus::Valid; e.sampledAtMs = UINT32_MAX - 50;
  assert(SensorPolicy::fresh(e, 99, 150).status == DataStatus::Valid);
  const auto stale = SensorPolicy::fresh(e, 100, 150);
  assert(stale.status == DataStatus::Stale && SensorPolicy::fallRisk(stale));
  assert(e.status == DataStatus::Valid); // getter policy does not mutate its input
  e.status = DataStatus::Invalid;
  assert(SensorPolicy::fresh(e, 1000, 150).status == DataStatus::Invalid);
  assert(!SensorPolicy::carrierActive(false, 0, 0));
  assert(SensorPolicy::carrierActive(true, UINT32_MAX - 50, 149));
  assert(!SensorPolicy::carrierActive(true, UINT32_MAX - 50, 150));

  InfraredPatternMatcher match;
  train(match, 100, 25000, 700, 2);
  assert(match.consecutivePulses() == 2 && !match.matched());
  pulse(match, 50100, 700);
  assert(match.matched() && match.matchedAtUs() == 50800);
  assert(match.periodUs() == 25000 && match.lowWidthUs() == 700 && match.highWidthUs() == 24300);
  match.expire(150799); assert(match.matched());
  match.expire(150800); assert(!match.matched()); // exactly 100ms after last complete match
  match.reset(); assert(!match.matched());

  for (const auto period : {22200u, 25000u, 28600u}) {
    for (const auto low : {300u, 700u, 1200u}) {
      match.reset(); train(match, 1000, period, low, 3); assert(match.matched());
    }
  }
  for (const auto period : {22199u, 28601u, 20000u, 30000u, 50000u}) {
    match.reset(); train(match, 1000, period, 700, 10); assert(!match.matched());
  }
  for (const auto low : {0u, 299u, 1201u, 3000u}) {
    match.reset(); train(match, 1000, 25000, low, 10); assert(!match.matched());
  }
  match.reset(); train(match, 0, 1000, 500, 20); assert(!match.matched()); // old 1kHz must fail
  match.reset(); match.onEdge(true, 700); assert(match.consecutivePulses() == 0); // initial partial LOW
  pulse(match, 25000, 700); pulse(match, 50000, 700); assert(!match.matched());
  pulse(match, 75000, 700); assert(match.matched());
  pulse(match, 100000, 2000); assert(!match.matched() && match.consecutivePulses() == 0);
  train(match, 125000, 25000, 700, 2); assert(!match.matched());
  pulse(match, 175000, 700); assert(match.matched());
  pulse(match, 225000, 700); assert(!match.matched() && match.consecutivePulses() == 1); // missing burst
  match.reset(); match.onEdge(false, 100); match.expire(1301); assert(!match.matched()); // stuck LOW
  match.onEdge(true, 2000); assert(match.consecutivePulses() == 0);
  // Qualification and its timeout both survive micros() rollover.
  match.reset(); const uint32_t start = UINT32_MAX - 10000;
  train(match, start, 25000, 700, 3); assert(match.matched());
  const uint32_t matchedAt = start + 50700;
  match.expire(matchedAt + 99999); assert(match.matched());
  match.expire(matchedAt + 100000); assert(!match.matched());
  // Separate receivers cannot combine two partial sequences into one match.
  InfraredPatternMatcher other;
  match.reset(); train(match, 1000, 25000, 700, 2);
  train(other, 1000, 25000, 700, 2); assert(!match.matched() && !other.matched());
  pulse(other, 51000, 700); assert(other.matched() && !match.matched());
  std::puts("PASS: ToF/fall risk, stale data, 40Hz pulse/period boundaries, three pulses, noise, timeout, rollover and receiver isolation");
}
