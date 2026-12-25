#pragma once

#include <Team6Sensors.h>
#include "config.h"

static_assert(RING_COUNT == Team6::DISTANCE_SENSOR_COUNT &&
              RING_COUNT == Team6::IR_SENSOR_COUNT, "Ring layout mismatch");

struct TofState {
  float filteredMm = 0.0f;
  bool valid = false;
  uint32_t stampMs = 0;
  uint16_t previousMm = 0;
  int16_t closingMmS = 0;
};

struct IrDirection {
  bool active = false;
  float angleDeg = 0.0f;
  float concentration = 0.0f;
};

TofState tofState[RING_COUNT];
bool authorizedIr[RING_COUNT]{};

inline void refreshRingReadings() {
  const auto distances = Team6::getDistanceReadings();
  const auto infrared = Team6::getInfraredReadings();

  for (uint8_t i = 0; i < RING_COUNT; ++i) {
    authorizedIr[i] = infrared[i].status == Team6::DataStatus::Valid &&
                      infrared[i].authorizedDetected;
    const auto& reading = distances[i];
    auto& state = tofState[i];
    if (reading.status != Team6::DataStatus::Valid) {
      state = {};
      continue;
    }

    // A getter can return the same sample on consecutive calls.
    const uint32_t elapsed = reading.sampledAtMs - state.stampMs;
    if (state.valid && elapsed == 0) continue;
    if (state.valid) {
      state.filteredMm = 0.65f * state.filteredMm + 0.35f * reading.distanceMm;
      const int32_t delta = int32_t(state.previousMm) - reading.distanceMm;
      state.closingMmS = elapsed >= 10
          ? static_cast<int16_t>(clampInt(delta * 1000 / int32_t(elapsed), -30000, 30000))
          : 0;
    } else {
      state.filteredMm = reading.distanceMm;
    }
    state.valid = true;
    state.previousMm = reading.distanceMm;
    state.stampMs = reading.sampledAtMs;
  }
}

inline IrDirection irDirection() {
  IrDirection d;
  float sx = 0.0f, sy = 0.0f;
  uint8_t n = 0;

  for (uint8_t i = 0; i < RING_COUNT; i++) {
    if (!authorizedIr[i]) continue;
    float a = ringAngleDeg(i) * PI / 180.0f;
    sx += cosf(a);
    sy += sinf(a);
    n++;
  }

  if (n == 0) return d;

  d.active = true;

  float ang = atan2f(sy, sx) * 180.0f / PI;
  if (ang < 0.0f) ang += 360.0f;
  d.angleDeg = ang;

  d.concentration = sqrtf(sx * sx + sy * sy) / (float)n;
  return d;
}

// 注文者のIRリングが「その方向」で見えているか。
// 複数の受光器にまたがるのは1つのIRリングとして許容するが、
// 離れた2方向に分かれている場合は「別の光源・曖昧」として除外しない。
inline bool ownerConfirmed(uint8_t sector) {
  int idx[RING_COUNT];
  int n = 0;
  for (int i = 0; i < RING_COUNT; i++) {
    if (authorizedIr[i]) idx[n++] = i;
  }

  if (n == 0) return false;
  if (n == 1) return angularDistance14(sector, idx[0]) <= 1;
  if (n > 5)  return false;   // 広すぎる = 複数光源として扱う

  int largestGap = 0;
  for (int k = 0; k < n; k++) {
    int a = idx[k];
    int b = idx[(k + 1) % n];
    int gap = (b - a + RING_COUNT) % RING_COUNT;
    if (gap > largestGap) largestGap = gap;
  }

  int arcWidth = RING_COUNT - largestGap;   // 連続している範囲の幅
  if (arcWidth > 4) return false;

  for (int k = 0; k < n; k++) {
    if (angularDistance14(sector, idx[k]) <= 1) return true;
  }
  return false;
}
