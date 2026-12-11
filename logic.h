/*
 * logic.h  -  注文者判定・16方向スコアで逃げ先選択・非ブロッキング逃走・端停止/復帰
 */
#pragma once

#include "config.h"
#include "sensors.h"
#include "motion.h"

RobotMode robotMode = MODE_MONITOR;
uint32_t  modeSinceMs = 0;
uint32_t  lastLoopMs = 0;
uint16_t  loopPeriodMs = 0;

inline void setMode(RobotMode m) {
  if (robotMode != m) {
    robotMode = m;
    modeSinceMs = millis();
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
};

EscapeCtl escCtl;

inline bool escapeActive() {
  return escCtl.phase != ESC_IDLE;
}

inline void escapeStop() {
  stopMotors();
  escCtl.phase = ESC_IDLE;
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
inline bool headingEdgesSafe(float headingDeg) {
  float c = cosf(headingDeg * PI / 180.0f);

  // 前後に机面があるか。斜め・真横に動く場合は両方を確認する。
  if (c > -0.2f && !edgeSafe(0)) return false;
  if (c <  0.2f && !edgeSafe(1)) return false;
  return true;
}

// その方向の外周ToF（±1ch）で一番近い距離。有効値がなければ 0xFFFF。
inline uint16_t headingClearanceMm(float headingDeg) {
  int sec = (int)lroundf(headingDeg / (360.0f / (float)RING_COUNT));
  if (RING_ANGLE_SIGN < 0) sec = RING_COUNT - sec;
  sec %= RING_COUNT;
  if (sec < 0) sec += RING_COUNT;

  uint16_t minMm = 0xFFFF;
  bool anyValid = false;
  for (int d = -1; d <= 1; d++) {
    int j = (sec + d + RING_COUNT) % RING_COUNT;
    if (!tofState[j].valid) continue;
    anyValid = true;
    uint16_t m = (uint16_t)tofState[j].filteredMm;
    if (m < minMm) minMm = m;
  }
  // 3chとも無効なら「不明」なので安全側に倒す（0 = 走行不可）
  return anyValid ? minMm : 0;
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

    // 端はハード制約
    if (!headingEdgesSafe(h)) continue;

    // 障害物もハード制約（CLEARANCE_MM 未満は却下）
    uint16_t clr = headingClearanceMm(h);
    if (clr < CLEARANCE_MM) continue;

    float score = 0.0f;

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
      score -= align * prox * ESCAPE_THREAT_GAIN;
    }

    // 注文者の方向へは「少しだけ」寄る（弱い重み、逃走を妨げない範囲）。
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
//  端停止・復帰
// ============================================================================
inline void enterEdgeStop() {
  escapeStop();   // 逃走シーケンスも中断する
  if (robotMode != MODE_EDGE_STOP) {
    setMode(MODE_EDGE_STOP);
    Serial.println("[SAFE] 机の端を検知 -> 停止ラッチ");
  }
}

inline void clearEdgeLatch() {
  if (edgeSafe(0) && edgeSafe(1)) {
    setMode(MODE_MONITOR);
    Serial.println("[OK] 端停止ラッチを解除");
  } else {
    Serial.println("[NG] まだ机面が足りない。'r' で復帰を試す");
  }
}

inline void recoverFromEdge() {
  if (robotMode != MODE_EDGE_STOP && robotMode != MODE_STOP) {
    Serial.println("[NG] 停止状態ではありません");
    return;
  }

  bool f = edgeSafe(0);
  bool b = edgeSafe(1);

  if (f && b) {
    clearEdgeLatch();
    return;
  }

  bool ok = false;
  if (!f && b) {
    Serial.println("[RECOVER] 後ろへ少し下がる");
    ok = driveBurst(false, 300);
  } else if (!b && f) {
    Serial.println("[RECOVER] 前へ少し出る");
    ok = driveBurst(true, 300);
  } else {
    Serial.println("[NG] 前後とも端。手で移動させる");
    return;
  }

  stopMotors();
  readAllTof();

  if (ok && edgeSafe(0) && edgeSafe(1)) {
    setMode(MODE_MONITOR);
    Serial.println("[OK] 復帰");
  } else {
    setMode(MODE_EDGE_STOP);
    Serial.println("[NG] まだ端。停止を継続");
  }
}

// ============================================================================
//  逃げ動作（非ブロッキング）
// ============================================================================
// 逃走中に至近距離（EMERGENCY_STOP_MM 未満）の手があるか。注文者の手は除外。
inline bool anyRingTooClose() {
  for (uint8_t i = 0; i < RING_COUNT; i++) {
    if (!tofState[i].valid) continue;
    if (tofState[i].filteredMm >= (float)EMERGENCY_STOP_MM) continue;
    if (ownerConfirmed(i)) continue;
    return true;
  }
  return false;
}

// 選んだ方向で逃走フェーズを開始する。
// スコアで選んだ方位と実際の進行方位を一致させるため、
// 少しでも斜めなら必ず旋回してから直進する。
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
    int32_t d = (int32_t)(fabsf(err) / TURN_RATE_DPS * 1000.0f);
    escCtl.durMs = (uint32_t)clampInt(d, 50, 1500);
  }
}

// 毎ループ呼ぶ。残り時間だけモータを回し、時間が来たら次の段へ進める。
inline void escapeStep() {
  if (escCtl.phase == ESC_IDLE) return;

  // ループ周期の半分だけ早めに切り上げ、周期ぶんのオーバーシュートを抑える。
  uint32_t elapsed = (uint32_t)(millis() - escCtl.startMs);
  uint32_t guard   = (uint32_t)loopPeriodMs / 2;
  if (guard > 25) guard = 25;   // 長いループの直後でも暴発しないように

  if (elapsed + guard >= escCtl.durMs) {
    stopMotors();
    if (escCtl.phase == ESC_TURN) {
      // 旋回が終わったら前進バーストへ
      escCtl.phase   = ESC_BURST;
      escCtl.forward = true;
      escCtl.startMs = millis();
      escCtl.durMs   = ESCAPE_BURST_MS;
    } else {
      // バースト完了。次のループで手を読み直して再計画する。
      escCtl.phase = ESC_IDLE;
    }
    return;
  }

  if (escCtl.phase == ESC_TURN) {
    setMotors(escCtl.turnDir * TURN_PWM, -escCtl.turnDir * TURN_PWM);
  } else {
    int pwm = escCtl.forward ? ESCAPE_PWM : -ESCAPE_PWM;
    setMotors(pwm, pwm);
  }
}
