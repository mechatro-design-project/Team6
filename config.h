/*
 * config.h  -  逃げる皿 / mekatoro_6
 *
 * ピン配置と調整値をまとめたファイル。
 * 実機に合わせて最初に書き換えるのはこのファイル。
 */
#pragma once

#include <Arduino.h>

// ============================================================================
//  ピン配置 (ESP32-S3-DevKitC-1 想定)
// ============================================================================
//  GPIO0 = BOOT ボタン, GPIO3/45/46 = strapping。
//  GPIO0 は BOOT ボタンと直結しているため使わない。
//  GPIO45/46 は strapping なので避け、GPIO3（モータDIR）だけ起動後に出力として使う。
//  GPIO38/48 はボードによってオンボードRGB LEDに使われている場合がある。
//  その場合は空いているピンに変更する。
//
//  ※ 基板やモータドライバに合わせて必ず見直すこと。

constexpr uint8_t PIN_I2C_SDA = 8;
constexpr uint8_t PIN_I2C_SCL = 9;

// --- ToF の XSHUT は 74HC595 ×2 で駆動する ---
// 16本のXSHUTを3本のGPIOに圧縮する。
//   595(1) Q0..Q7 -> ToF ch0..ch7
//   595(2) Q0..Q7 -> ToF ch8..ch15
//   SRCLR(10) は 3.3V、OE(13) は GND に固定。
//   SRCLK/RCLK/DS には 10k のプルダウンを入れると起動時に出力がLOWで安定する。
constexpr uint8_t PIN_SR_DATA  = 4;   // DS   (14)
constexpr uint8_t PIN_SR_CLOCK = 5;   // SHCP (11)
constexpr uint8_t PIN_SR_LATCH = 6;   // STCP (12)
constexpr uint8_t XSHUT_COUNT  = 16;  // 0〜13=外周, 14=前, 15=後ろ

// --- KY-022 は 2個の CD74HC4067 で読む ---
// S0..S3 は2個で共通。SIG1 が前半(ch0..6)、SIG2 が後半(ch7..13)。
// 同じ選択番号で2chを同時に読むので、走査回数が半分で済む。
constexpr uint8_t PIN_MUX_S0   = 40;
constexpr uint8_t PIN_MUX_S1   = 41;
constexpr uint8_t PIN_MUX_S2   = 42;
constexpr uint8_t PIN_MUX_S3   = 10;   // 旧45(strapping)から移動
constexpr uint8_t PIN_MUX_SIG1 = 1;
constexpr uint8_t PIN_MUX_SIG2 = 7;
constexpr int8_t  PIN_MUX_EN   = -1;   // 2個とも EN は GND 固定

// 左右のモータ (MOTOR_IN_IN_MODE で意味が変わる)
constexpr uint8_t PIN_MOTOR_L_PWM = 47;
constexpr uint8_t PIN_MOTOR_L_DIR = 48;
constexpr uint8_t PIN_MOTOR_R_PWM = 2;
constexpr uint8_t PIN_MOTOR_R_DIR = 3;

constexpr uint8_t PIN_STATUS_LED = 11;  // 旧46(strapping)から移動

// ============================================================================
//  ToF (VL53L0X) 設定
// ============================================================================
constexpr uint8_t  TOF_COUNT              = 16;
constexpr uint8_t  RING_COUNT             = 14;
constexpr uint8_t  EDGE_FRONT             = 14;
constexpr uint8_t  EDGE_BACK              = 15;
constexpr uint8_t  TOF_ADDR_BASE           = 0x30;   // 0x30〜0x3F
constexpr uint32_t TOF_TIMING_BUDGET_US    = 33000;  // 20ms以上。長いほど遠くまで測れる
constexpr uint16_t TOF_PERIOD_MS           = 40;     // 連続測定の周期
constexpr uint16_t TOF_INVALID             = 0xFFFF;
constexpr uint16_t TOF_MIN_VALID_MM        = 20;
constexpr uint16_t TOF_MAX_VALID_MM        = 2000;   // 設計上の最大検知距離
constexpr uint8_t  TOF_FAIL_LIMIT          = 5;      // 連続タイムアウトで切り離す

// 外周センサ0番の向き。車体の前を0°とし、時計回りを正とする。
// 配線を反時計回りにした場合は -1 にする。
constexpr int8_t RING_ANGLE_SIGN = +1;

// ============================================================================
//  机の端 (下向きToF) 設定
// ============================================================================
constexpr uint16_t EDGE_MARGIN_MM   = 25;   // キャリブレーション値 + この値より遠ければ「端」
constexpr uint16_t EDGE_CAL_MIN_MM  = 10;
constexpr uint16_t EDGE_CAL_MAX_MM  = 300;
constexpr uint32_t EDGE_STALE_MS    = 300;  // これ以上古い値は安全とみなさない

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
// 1 = IN1/IN2 (TB6612, L298N など。2本ともPWM)
// 0 = PWM + DIR (DIRはデジタル)
#define MOTOR_IN_IN_MODE 1

constexpr uint16_t MOTOR_PWM_FREQ = 20000;
constexpr uint8_t  MOTOR_PWM_RES  = 8;
constexpr int16_t  ESCAPE_PWM     = 170;
constexpr int16_t  TURN_PWM       = 200;
constexpr uint16_t ESCAPE_BURST_MS = 200;   // 1回の逃げ動作。短いほど頻繁に再計画する
constexpr float    TURN_RATE_DPS  = 270.0f; // 旋回速度。実機で必ず校正する
constexpr uint16_t EDGE_CHECK_MS  = 30;     // 走行中の端センサ再確認周期

// ============================================================================
//  IRリング受光 (KY-022 / 38kHz)
// ============================================================================
// KY-022 は 38kHz を復調したデジタル出力。アイドルHigh、受光時Low。
// VCC は 3.3V を使うこと。5V給電すると出力Highが5Vになり、MUX/ESP32を壊す。
constexpr uint32_t IR_HOLD_MS   = 250;  // 受光を保持する時間
constexpr uint16_t IR_MIN_HITS  = 2;    // ノイズ除去のための最低ヒット数
constexpr uint32_t IR_WINDOW_MS = 100;  // ヒット数を数える窓
constexpr bool     IR_ACTIVE_LOW = true; // KY-022 はアイドルHigh / 受光時Low

// ============================================================================
//  状態
// ============================================================================
enum RobotMode : uint8_t {
  MODE_MONITOR,
  MODE_OWNER,
  MODE_ESCAPE,
  MODE_BLOCKED,
  MODE_EDGE_STOP,
  MODE_STOP
};

inline const char* modeName(RobotMode m) {
  switch (m) {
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
  float a = (float)i * (360.0f / (float)RING_COUNT);
  if (RING_ANGLE_SIGN >= 0) return a;
  return (a == 0.0f) ? 0.0f : (360.0f - a);
}

// 14方向の円周上の距離 (0〜7)
inline int angularDistance14(int a, int b) {
  int d = a - b;
  if (d < 0) d = -d;
  int e = RING_COUNT - d;
  return (d < e) ? d : e;
}
