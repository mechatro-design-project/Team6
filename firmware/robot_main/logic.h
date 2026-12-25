/*
 * logic.h  -  注文者判定・16方向スコアで逃げ先選択・非ブロッキング逃走・端停止
 */
#pragma once

#include "config.h"
#include "sensors.h"
#include "motion.h"

RobotMode robotMode = MODE_MONITOR;
uint32_t  lastLoopMs = 0;
uint16_t  loopPeriodMs = 0;

inline void setMode(RobotMode m) {
  if (robotMode != m) {
    robotMode = m;
  }
}

// 逃げる対象になる手を全部集める（複数方向に対応）
struct ThreatSet {
  uint8_t  count    = 0;
  bool     anyOwner = false;          // 注文者の手も近くにある
  uint8_t  sector[RING_COUNT];
  uint16_t mm[RING_COUNT];
};

struct EscapePlan {
  bool     valid      = false;
  uint8_t  dir        = 0;      // 0..ESCAPE_DIRS-1
  float    headingDeg = 0.0f;
  int16_t  score      = 0;
};

// ============================================================================
//  逃走シーケンスの状態（非ブロッキング）
// ============================================================================
// 逃走を「1回のloopで1段だけ進める」方式にする。
// これにより逃走中も毎ループで ToF / IR / シリアル(x) を処理できる。
enum EscapePhase : uint8_t {
  ESC_IDLE,
  ESC_TURN,
  ESC_BURST
};

struct EscapeCtl {
  EscapePhase phase   = ESC_IDLE;
  uint32_t    startMs = 0;
  uint32_t    durMs   = 0;
  int8_t      turnDir = 0;
  bool        forward = true;
  float targetDeg = 0, turnedDeg = 0;
  uint32_t imuStamp = 0;
};

EscapeCtl escCtl;

inline bool escapeActive() {
  return escCtl.phase != ESC_IDLE;
}

inline bool escapeStop() {
  escCtl.phase = ESC_IDLE;
  return stopMotors();
}

// ============================================================================
//  逃げるべき手を全部集める
// ============================================================================
inline ThreatSet collectThreats() {
  ThreatSet ts;

  for (uint8_t i = 0; i < RING_COUNT; i++) {
    if (!tofState[i].valid) continue;

    uint16_t mm = (uint16_t)tofState[i].filteredMm;
    bool close = (mm <= escapeDistanceMm);
    bool fast  = false;
#if ENABLE_FAST_APPROACH
    fast = (mm <= approachDistanceMm) &&
           (tofState[i].closingMmS >= fastApproachMmS);
#endif

    if (!close && !fast) continue;

    // 注文者のIRリングが同じ方向で見えている手は、逃げる対象から外す。
    if (ownerConfirmed(i)) {
      ts.anyOwner = true;
      continue;
    }

    ts.sector[ts.count] = i;
    ts.mm[ts.count] = mm;
    ts.count++;
  }

  return ts;
}

// ============================================================================
//  方向ごとの安全チェック
// ============================================================================
// その方向の外周ToF（±1ch）で一番近い距離。1つでも無効なら0。
inline uint16_t headingClearanceMm(float headingDeg) {
  uint8_t sec = 0;
  for (uint8_t i = 1; i < RING_COUNT; ++i) {
    if (fabsf(wrap180(headingDeg - ringAngleDeg(i))) <
        fabsf(wrap180(headingDeg - ringAngleDeg(sec)))) sec = i;
  }
  uint16_t minMm = 0xFFFF;
  for (int d = -1; d <= 1; d++) {
    int j = (sec + d + RING_COUNT) % RING_COUNT;
    if (!tofState[j].valid) return 0;
    uint16_t m = (uint16_t)tofState[j].filteredMm;
    if (tofState[j].previousMm < m) m = tofState[j].previousMm;
    if (m < minMm) minMm = m;
  }

  return minMm;
}

// ============================================================================
//  16方向をスコアリングして逃げ先を選ぶ
// ============================================================================
inline EscapePlan chooseEscape(const ThreatSet &th) {
  EscapePlan best;
  float bestScore = -1e9f;

  IrDirection owner = irDirection();
  bool ownerKnown = owner.active && (owner.concentration >= IR_DIR_MIN_CONC);

  const float step = 360.0f / (float)ESCAPE_DIRS;

  for (uint8_t k = 0; k < ESCAPE_DIRS; k++) {
    float h = (float)k * step;

    // 障害物もハード制約（CLEARANCE_MM 未満は却下）
    uint16_t clr = headingClearanceMm(h);
    if (clr < CLEARANCE_MM) continue;

    float score = 0.0f;
    float separation = 0;

    // 障害物から遠いほど高い
    uint16_t clrCap = (clr > 1500) ? 1500 : clr;
    score += (float)clrCap * ESCAPE_CLEAR_GAIN;

    // すべての手から離れる方向を高く評価する。
    // 手の方向を向く（align>0）と減点、反対（align<0）なら加点。
    for (uint8_t t = 0; t < th.count; t++) {
      float ta   = ringAngleDeg(th.sector[t]);
      float sep  = fabsf(wrap180(h - ta));
      float align = cosf(sep * PI / 180.0f);
      uint16_t d = (th.mm[t] > 2000) ? 2000 : th.mm[t];
      float prox = 1.0f - (float)d / 2000.0f;   // 1=近い
      separation -= align * prox;
    }

    // 注文者の方向へは「少しだけ」寄る（弱い重み、逃走を妨げない範囲）。
    if (separation <= 0.01f) continue;
    score += separation * ESCAPE_THREAT_GAIN;
    if (ownerKnown) {
      float sep = fabsf(wrap180(h - owner.angleDeg));
      score += cosf(sep * PI / 180.0f) * (float)OWNER_ATTRACT;
    }

    if (score > bestScore) {
      bestScore = score;
      best.valid = true;
      best.dir = k;
      best.headingDeg = h;
      best.score = (int16_t)bestScore;
    }
  }

  if (!best.valid || bestScore < (float)ESCAPE_MIN_SCORE) {
    best.valid = false;   // 囲まれた等。呼び出し側で停止する
  }
  return best;
}

// ============================================================================
//  逃げ動作（非ブロッキング）
// ============================================================================
// 逃走中に至近距離（EMERGENCY_STOP_MM 未満）の手があるか。注文者も停止対象。
inline bool anyRingTooClose() {
  for (uint8_t i = 0; i < RING_COUNT; i++) {
    if (!tofState[i].valid) continue;
    if (tofState[i].previousMm >= EMERGENCY_STOP_MM) continue;
    return true;
  }
  return false;
}

// 選んだ方向で逃走フェーズを開始する。
// スコアで選んだ方位と実際の進行方位を一致させるため、
// 斜めなら旋回し、停止後に再計画する。
inline void escapeBegin(const EscapePlan &p) {
  float err = wrap180(p.headingDeg);
  escCtl.startMs = millis();

  if (fabsf(err) <= 12.0f) {
    escCtl.phase   = ESC_BURST;
    escCtl.forward = true;
    escCtl.durMs   = ESCAPE_BURST_MS;
  } else if (fabsf(err) >= 168.0f) {
    escCtl.phase   = ESC_BURST;
    escCtl.forward = false;
    escCtl.durMs   = ESCAPE_BURST_MS;
  } else {
    escCtl.phase   = ESC_TURN;
    escCtl.turnDir = (err > 0.0f) ? +1 : -1;
    escCtl.targetDeg = fabsf(err);
    escCtl.turnedDeg = 0;
    escCtl.imuStamp = Team6::getImuReading().sampledAtMs;
  }
}

inline bool escapeStep() {
  if (escCtl.phase == ESC_TURN) {
    return setMotors(escCtl.turnDir * TURN_PWM, -escCtl.turnDir * TURN_PWM);
  }
  if (uint32_t(millis() - escCtl.startMs) >= escCtl.durMs) return escapeStop();
  const int pwm = escCtl.forward ? ESCAPE_PWM : -ESCAPE_PWM;
  return setMotors(pwm, pwm);
}
