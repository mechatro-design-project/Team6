/*
 * config.h  -  逃げる皿 / mekatoro_6
 *
 * 走行ロジックの調整値をまとめたファイル。
 * 実機に合わせて最初に書き換えるのはこのファイル。
 */
#pragma once

#include <Arduino.h>

// 外周ToFと赤外線アレイ。方向の並びはTeam6SensorConfig.hと合わせる。
constexpr uint8_t RING_COUNT = 14;
#include <Team6SensorConfig.h>

// ============================================================================
//  逃げる判定
// ============================================================================
// 「逃げ始める距離」は設計時に未確定。まず500mmで実験し、シリアル 'e' で変更する。
uint16_t escapeDistanceMm   = 500;
uint16_t approachDistanceMm = 1800;  // 速く近づいてくる手はこの距離から警戒
int16_t  fastApproachMmS    = 200;   // 接近速度 [mm/s]

// 速い手を早めに警戒する機能。IRリングの赤外線が遠距離まで届かない場合、
// 注文者の手にも反応してしまうので、最初は無効にしておく。
// 実機でIRの到達距離を確認してから 1 にする。
#define ENABLE_FAST_APPROACH 0

constexpr uint16_t CLEARANCE_MM        = 250;  // 逃げる方向にこれより近い物があれば却下
constexpr uint16_t EMERGENCY_STOP_MM   = 120;  // 走行中にこれより近い物で停止

// 逃げ先の候補スコアリング（16方向・22.5度刻み）
constexpr uint8_t  ESCAPE_DIRS        = 16;
constexpr float    ESCAPE_CLEAR_GAIN  = 0.30f;  // 障害物クリアランスの重み (mm)
constexpr float    ESCAPE_THREAT_GAIN = 500.0f; // 手から離れる方向の重み
constexpr int16_t  ESCAPE_MIN_SCORE   = 0;      // これ未満なら逃げ先なし (BLOCKED)
constexpr int16_t  OWNER_ATTRACT      = 150;    // 注文者の方向へ少し寄る重み
constexpr float    IR_DIR_MIN_CONC    = 0.35f;  // IRリング方向を信用する最低集中度

// ============================================================================
//  モータ
// ============================================================================
constexpr int16_t  ESCAPE_PWM     = 96;
constexpr int16_t  TURN_PWM       = 96;
constexpr uint16_t ESCAPE_BURST_MS = 120;   // 1回の逃げ動作。短いほど頻繁に再計画する
constexpr float CLOCKWISE_Z_SIGN = -1.0f; // 旋回速度。実機で必ず校正する
// ============================================================================
//  状態
// ============================================================================
enum RobotMode : uint8_t {
  MODE_READY, MODE_CALIBRATING,
  MODE_MONITOR,
  MODE_OWNER,
  MODE_ESCAPE,
  MODE_BLOCKED,
  MODE_EDGE_STOP,
  MODE_STOP,
  MODE_FAULT
};

inline const char* modeName(RobotMode m) {
  switch (m) {
    case MODE_READY: return "READY";
    case MODE_CALIBRATING: return "CALIBRATING";
    case MODE_FAULT:       return "FAULT";
    case MODE_MONITOR:   return "MONITOR";
    case MODE_OWNER:     return "OWNER";
    case MODE_ESCAPE:    return "ESCAPE";
    case MODE_BLOCKED:   return "BLOCKED";
    case MODE_EDGE_STOP: return "EDGE_STOP";
    case MODE_STOP:      return "STOP";
    default:             return "?";
  }
}

// ============================================================================
//  小さなユーティリティ
// ============================================================================
inline int clampInt(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

inline float wrap180(float a) {
  while (a > 180.0f)  a -= 360.0f;
  while (a <= -180.0f) a += 360.0f;
  return a;
}

// 外周センサ i の車体座標での向き [deg]。0=前, 時計回り正。
inline float ringAngleDeg(uint8_t i) {
  return Team6::SensorConfig::DistanceDirectionsDeg[i];
}

// 14方向の円周上の距離 (0〜7)
inline int angularDistance14(int a, int b) {
  int d = a - b;
  if (d < 0) d = -d;
  int e = RING_COUNT - d;
  return (d < e) ? d : e;
}
