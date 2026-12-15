#include <cassert>
#include <cstdio>
#include "../libraries/Team6Sensors/src/Team6SensorPolicy.h"
#include "../libraries/Team6Sensors/src/Team6Infrared.h"

using namespace Team6;

void pulses(InfraredPatternMatcher& matcher, uint32_t& at, uint32_t lowUs, uint32_t highUs, unsigned cycles) {
  matcher.onEdge(false, at);
  for (unsigned i = 0; i < cycles; ++i) {
    at += lowUs; matcher.onEdge(true, at);
    at += highUs; matcher.onEdge(false, at);
  }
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
  uint32_t at = 100;
  pulses(match, at, 500, 500, 5); assert(!match.matched());
  pulses(match, at, 500, 500, 1); assert(match.matched());
  assert(match.matchedAtUs() == at);
  at += 10000; match.onEdge(true, at);
  assert(match.matchedAtUs() != at); // a long gap cannot refresh authorization
  match.reset(); assert(!match.matched());

  // Wrong repetition frequency, wrong duty ratio, isolated activity, and noise.
  for (const auto width : {200u, 650u, 1000u, 1500u}) {
    match.reset(); at = 0; pulses(match, at, width, width, 20); assert(!match.matched());
  }
  match.reset(); at = 0; pulses(match, at, 500, 2000, 20); assert(!match.matched());
  match.reset(); at = 0; match.onEdge(false, at); assert(!match.matched());
  match.onEdge(true, 500); assert(!match.matched());
  // A bad half-period breaks the consecutive-cycle requirement.
  match.reset(); at = 0; pulses(match, at, 500, 500, 5);
  at += 100; match.onEdge(true, at); at += 100; match.onEdge(false, at);
  pulses(match, at, 500, 500, 5); assert(!match.matched());
  pulses(match, at, 500, 500, 1); assert(match.matched());
  // Inclusive tolerance boundaries and micros() rollover.
  match.reset(); at = UINT32_MAX - 2000;
  pulses(match, at, 350, 650, 6); assert(match.matched());
  match.reset(); at = 0; pulses(match, at, 349, 500, 20); assert(!match.matched());
  // Separate receiver windows cannot combine partial signals into authorization.
  match.reset(); at = 0; pulses(match, at, 500, 500, 5); match.reset();
  pulses(match, at, 500, 500, 5); assert(!match.matched());
  std::puts("PASS: ToF limits, fall risk, stale data, rollover, 1kHz pattern, rejection and channel isolation");
}
