/*
 * sensors.h  -  VL53L0X 16個 + KY-022 14個
 *
 *  ToF  : VL53L0X を I2C にぶら下げ、74HC595×2 経由の XSHUT で1個ずつ起動して
 *         アドレスを 0x30〜0x3F に割り当てる。その後は連続測定。
 *  IR   : KY-022 14個を CD74HC4067×2（SIG1/SIG2）で2本のGPIOに集約し、
 *         前半 ch0〜6 / 後半 ch7〜13 を同時に読む。
 */
#pragma once

#include "config.h"
#include <Wire.h>
#include <VL53L0X.h>

// ============================================================================
//  データ構造
// ============================================================================
struct TofState {
  uint16_t rawMm       = TOF_INVALID;
  float    filteredMm  = TOF_INVALID;
  bool     valid       = false;
  bool     filterInit  = false;
  uint32_t stampMs     = 0;
  int16_t  closingMmS  = 0;   // 正 = 近づいている
  uint16_t prevMm      = 0;
  uint32_t prevMs      = 0;
};

struct EdgeState {
  uint16_t baselineMm = 0;
  bool     calibrated = false;
  uint16_t rawMm      = TOF_INVALID;
  bool     valid      = false;
  uint32_t stampMs    = 0;
};

struct IrState {
  uint32_t lastHitMs     = 0;
  uint32_t windowStartMs = 0;
  uint16_t hits          = 0;
  bool     active        = false;
};

// IRリング（注文者の手）の推定方向。
// 受光しているチャンネルの円周方向の重心から求める。
struct IrDirection {
  bool    active        = false;
  uint8_t sector        = 0;      // 0〜RING_COUNT-1。外周ToFと同じ番号
  float   angleDeg      = 0.0f;   // 0〜360。0=前、時計回り正
  uint8_t count         = 0;      // 受光しているチャンネル数
  float   concentration = 0.0f;   // 1に近いほど1方向に集中。低いと曖昧
};

VL53L0X   tof[TOF_COUNT];
bool      tofOk[TOF_COUNT]   = {false};
uint8_t   tofFail[TOF_COUNT] = {0};
TofState  tofState[TOF_COUNT];
EdgeState edgeState[2];
IrState   irState[RING_COUNT];

uint32_t lastIrPollMs = 0;
uint8_t  irScanStart = 0;

// ============================================================================
//  XSHUT (74HC595 ×2)
// ============================================================================
uint16_t xshutMask = 0;   // bit i = ToF i の XSHUT

inline void srWrite16(uint16_t v) {
  digitalWrite(PIN_SR_LATCH, LOW);
  for (int8_t b = 15; b >= 0; b--) {
    digitalWrite(PIN_SR_DATA, (v >> b) & 1);
    digitalWrite(PIN_SR_CLOCK, HIGH);
    digitalWrite(PIN_SR_CLOCK, LOW);
  }
  digitalWrite(PIN_SR_LATCH, HIGH);
  digitalWrite(PIN_SR_LATCH, LOW);
}

inline void xshutSet(uint8_t i, bool on) {
  if (i >= XSHUT_COUNT) return;
  if (on) xshutMask |=  (uint16_t)(1u << i);
  else    xshutMask &= (uint16_t)~(1u << i);
  srWrite16(xshutMask);
}

inline void xshutAllOff() {
  xshutMask = 0;
  srWrite16(0);
}

// ============================================================================
//  マルチプレクサ
// ============================================================================
inline void muxSelect(uint8_t ch) {
  digitalWrite(PIN_MUX_S0, (ch >> 0) & 1);
  digitalWrite(PIN_MUX_S1, (ch >> 1) & 1);
  digitalWrite(PIN_MUX_S2, (ch >> 2) & 1);
  digitalWrite(PIN_MUX_S3, (ch >> 3) & 1);
  delayMicroseconds(30);   // CD74HC4067 の切り替え待ち
}

// ============================================================================
//  初期化
// ============================================================================
inline void initSensorPins() {
  // 74HC595 を初期化し、全ToFをOFFにする (アドレス衝突防止)
  pinMode(PIN_SR_DATA, OUTPUT);
  pinMode(PIN_SR_CLOCK, OUTPUT);
  pinMode(PIN_SR_LATCH, OUTPUT);
  digitalWrite(PIN_SR_DATA, LOW);
  digitalWrite(PIN_SR_CLOCK, LOW);
  digitalWrite(PIN_SR_LATCH, LOW);
  xshutAllOff();

  pinMode(PIN_MUX_S0, OUTPUT);
  pinMode(PIN_MUX_S1, OUTPUT);
  pinMode(PIN_MUX_S2, OUTPUT);
  pinMode(PIN_MUX_S3, OUTPUT);
  digitalWrite(PIN_MUX_S0, LOW);
  digitalWrite(PIN_MUX_S1, LOW);
  digitalWrite(PIN_MUX_S2, LOW);
  digitalWrite(PIN_MUX_S3, LOW);

  if (PIN_MUX_EN >= 0) {
    pinMode(PIN_MUX_EN, OUTPUT);
    digitalWrite(PIN_MUX_EN, LOW);   // CD74HC4067 の EN は Low で有効
  }

  pinMode(PIN_MUX_SIG1, INPUT_PULLUP);
  pinMode(PIN_MUX_SIG2, INPUT_PULLUP);
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW);

  delay(20);
}

inline void initTofArray() {
  Serial.println("[ToF] XSHUTでアドレスを割り当てます...");
  uint8_t okCount = 0;

  for (uint8_t i = 0; i < TOF_COUNT; i++) {
    xshutSet(i, true);
    delay(5);   // t_boot (1.2ms) 以上

    tof[i].setBus(&Wire);
    tof[i].setTimeout(100);

    if (!tof[i].init()) {
      Serial.printf("[ToF] ch%02u init FAIL -> OFF\n", i);
      xshutSet(i, false);
      tofOk[i] = false;
      continue;
    }

    uint8_t addr = TOF_ADDR_BASE + i;
    tof[i].setAddress(addr);
    delay(2);

    // 新しいアドレスで本当に応答するか確認
    if (tof[i].readReg(VL53L0X::IDENTIFICATION_MODEL_ID) != 0xEE) {
      Serial.printf("[ToF] ch%02u address 0x%02X FAIL -> OFF\n", i, addr);
      xshutSet(i, false);
      tofOk[i] = false;
      continue;
    }

    if (!tof[i].setMeasurementTimingBudget(TOF_TIMING_BUDGET_US)) {
      Serial.printf("[ToF] ch%02u timing budget warning\n", i);
    }

    tofOk[i] = true;
    okCount++;
    Serial.printf("[ToF] ch%02u -> 0x%02X OK\n", i, addr);
  }

  for (uint8_t i = 0; i < TOF_COUNT; i++) {
    if (tofOk[i]) tof[i].startContinuous(TOF_PERIOD_MS);
  }
  delay((uint32_t)TOF_PERIOD_MS * 2);

  Serial.printf("[ToF] %u / %u sensors ready\n", okCount, TOF_COUNT);
}

// ============================================================================
//  赤外線受光器 (KY-022 / CD74HC4067 ×2)
// ============================================================================
// 1回の muxSelect で、SIG1（前半）と SIG2（後半）の2chを同時に読む。
// 前半 = ring 0..6、後半 = ring 7..13。
inline uint8_t irGroupCount() {
  return (uint8_t)((RING_COUNT + 1) / 2);   // 14chなら7
}

inline void irSample(uint8_t i, bool levelLow, uint32_t now) {
  if (i >= RING_COUNT) return;
  IrState &s = irState[i];

  if (now - s.windowStartMs >= IR_WINDOW_MS) {
    s.windowStartMs = now;
    if (now - s.lastHitMs > IR_WINDOW_MS) s.hits = 0;
  }

  bool hit = IR_ACTIVE_LOW ? levelLow : !levelLow;
  if (hit) {
    s.lastHitMs = now;
    if (s.hits < 1000) s.hits++;
  }

  s.active = (s.hits >= IR_MIN_HITS) && (now - s.lastHitMs <= IR_HOLD_MS);
}

inline void pollIr() {
  uint32_t now = millis();
  if (now - lastIrPollMs < 1) return;   // 最高1kHz
  lastIrPollMs = now;

  const uint8_t groups = irGroupCount();

  // 走査開始位置を毎回ずらし、38kHzバーストとの同期による
  // 特定チャンネルの取りこぼしを避ける。
  for (uint8_t k = 0; k < groups; k++) {
    uint8_t g = (uint8_t)((irScanStart + k) % groups);
    muxSelect(g);

    uint8_t ia = g;
    uint8_t ib = (uint8_t)(g + groups);

    irSample(ia, digitalRead(PIN_MUX_SIG1) == LOW, now);
    if (ib < RING_COUNT) {
      irSample(ib, digitalRead(PIN_MUX_SIG2) == LOW, now);
    }
  }

  irScanStart = (uint8_t)((irScanStart + 1) % groups);
}

inline uint16_t irMask() {
  uint16_t m = 0;
  for (uint8_t i = 0; i < RING_COUNT; i++) {
    if (irState[i].active) m |= (uint16_t)(1u << i);
  }
  return m;
}

// IRリングの方向を推定する。
// 受光中のチャンネルを単位ベクトルにして足し合わせ、その向きを角度にする。
// concentration が低い（例: 0.3未満）ときは、反射や複数光源で曖昧な可能性が高い。
inline IrDirection irDirection() {
  IrDirection d;
  float sx = 0.0f, sy = 0.0f;
  uint8_t n = 0;

  for (uint8_t i = 0; i < RING_COUNT; i++) {
    if (!irState[i].active) continue;
    float a = ringAngleDeg(i) * PI / 180.0f;
    sx += cosf(a);
    sy += sinf(a);
    n++;
  }

  if (n == 0) return d;

  d.active = true;
  d.count  = n;

  float ang = atan2f(sy, sx) * 180.0f / PI;
  if (ang < 0.0f) ang += 360.0f;
  d.angleDeg = ang;

  // 重心角度に一番近い物理チャンネルを sector にする。
  float best = 1e9f;
  for (uint8_t i = 0; i < RING_COUNT; i++) {
    float dd = fabsf(wrap180(ringAngleDeg(i) - ang));
    if (dd < best) {
      best = dd;
      d.sector = i;
    }
  }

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
    if (irState[i].active) idx[n++] = i;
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

// ============================================================================
//  距離読み取り
// ============================================================================
inline uint16_t readOneTof(uint8_t idx) {
  if (!tofOk[idx]) return TOF_INVALID;

  uint16_t mm = tof[idx].readRangeContinuousMillimeters();

  if (tof[idx].timeoutOccurred()) {
    if (tofFail[idx] < 255) tofFail[idx]++;
    if (tofFail[idx] >= TOF_FAIL_LIMIT) {
      tofOk[idx] = false;
      xshutSet(idx, false);
      Serial.printf("[ToF] ch%02u timeout -> OFF\n", idx);
    }
    return TOF_INVALID;
  }

  tofFail[idx] = 0;

  if (mm < TOF_MIN_VALID_MM || mm > TOF_MAX_VALID_MM) {
    return TOF_INVALID;   // 8190 (対象なし) など
  }
  return mm;
}

inline void updateTofState(uint8_t idx, uint16_t mm, uint32_t now) {
  TofState &s = tofState[idx];
  s.rawMm = mm;
  s.stampMs = now;
  s.valid = (mm != TOF_INVALID);

  if (!s.valid) {
    s.closingMmS = 0;
    s.prevMs = 0;
    // 見失ったあとに復帰したとき、古い距離と混ぜない。
    s.filterInit = false;
    s.filteredMm = TOF_INVALID;
    return;
  }

  if (!s.filterInit) {
    s.filteredMm = (float)mm;
    s.filterInit = true;
  } else {
    s.filteredMm = 0.65f * s.filteredMm + 0.35f * (float)mm;
  }

  if (s.prevMs != 0 && now > s.prevMs + 9) {
    int32_t delta = (int32_t)s.prevMm - (int32_t)mm;   // 正 = 接近
    int32_t dt = (int32_t)(now - s.prevMs);
    int32_t c = (delta * 1000) / dt;
    s.closingMmS = (int16_t)clampInt(c, -30000, 30000);
  } else {
    s.closingMmS = 0;
  }

  s.prevMm = mm;
  s.prevMs = now;
}

inline void readAllTof() {
  for (uint8_t i = 0; i < TOF_COUNT; i++) {
    pollIr();   // ToFの待ち時間中も赤外線を見る
    uint16_t mm = readOneTof(i);
    uint32_t now = millis();
    updateTofState(i, mm, now);

    if (i >= EDGE_FRONT) {
      uint8_t e = i - EDGE_FRONT;
      edgeState[e].rawMm = mm;
      edgeState[e].valid = tofState[i].valid;
      edgeState[e].stampMs = now;
    }
  }
}

// 走行中に片方の端センサだけを更新する
inline uint16_t readEdgeNow(uint8_t e) {
  uint8_t idx = EDGE_FRONT + e;
  uint16_t mm = readOneTof(idx);
  uint32_t now = millis();
  updateTofState(idx, mm, now);
  edgeState[e].rawMm = mm;
  edgeState[e].valid = tofState[idx].valid;
  edgeState[e].stampMs = now;
  return mm;
}

// ============================================================================
//  机の端
// ============================================================================
inline bool edgeSafe(uint8_t e) {
  uint8_t idx = EDGE_FRONT + e;
  if (!tofOk[idx]) return false;
  if (!edgeState[e].calibrated) return false;
  if (!edgeState[e].valid) return false;
  if (millis() - edgeState[e].stampMs > EDGE_STALE_MS) return false;
  return edgeState[e].rawMm <= (uint16_t)(edgeState[e].baselineMm + EDGE_MARGIN_MM);
}

inline bool calibrateEdge(uint8_t e) {
  const uint8_t N = 41;
  uint16_t samples[N];
  uint8_t n = 0;
  uint32_t start = millis();

  Serial.printf("[EDGE] %s calibration...\n", (e == 0) ? "front" : "back");

  while (millis() - start < 2500 && n < N) {
    uint8_t idx = EDGE_FRONT + e;
    uint16_t mm = readOneTof(idx);
    uint32_t now = millis();
    updateTofState(idx, mm, now);

    if (mm != TOF_INVALID && mm >= EDGE_CAL_MIN_MM && mm <= EDGE_CAL_MAX_MM) {
      samples[n++] = mm;
    }
    delay(20);
  }

  if (n < 10) {
    edgeState[e].calibrated = false;
    Serial.printf("[EDGE] %s FAIL (%u samples)\n", (e == 0) ? "front" : "back", n);
    return false;
  }

  for (uint8_t i = 1; i < n; i++) {
    uint16_t v = samples[i];
    int j = (int)i - 1;
    while (j >= 0 && samples[j] > v) {
      samples[j + 1] = samples[j];
      j--;
    }
    samples[j + 1] = v;
  }

  edgeState[e].baselineMm = samples[n / 2];
  edgeState[e].calibrated = true;
  edgeState[e].rawMm = samples[n / 2];
  edgeState[e].valid = true;
  edgeState[e].stampMs = millis();

  Serial.printf("[EDGE] %s baseline = %u mm (%u samples)\n",
                (e == 0) ? "front" : "back", edgeState[e].baselineMm, n);
  return true;
}
