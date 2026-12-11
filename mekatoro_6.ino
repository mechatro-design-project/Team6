/*
 * ============================================================================
 *  逃げる皿 / mekatoro_6
 *  プロジェクト科目6班  -  2026-12-04 設計版（KY-022 / 16方向・非ブロッキング逃走）
 * ============================================================================
 *
 *  対象 : ESP32-S3 (Arduino-ESP32 3.x 推奨)
 *  必要 : Pololu VL53L0X ライブラリ
 *         Arduino IDE -> ライブラリマネージャ -> "VL53L0X" (Pololu)
 *
 *  このスケッチと同じフォルダに以下を置くこと。
 *    config.h   ピン配置・調整値・状態 enum
 *    sensors.h  VL53L0X 16個（74HC595経由のXSHUT）、KY-022 14個（CD74HC4067×2）
 *    motion.h   2輪差動駆動・旋回・端を見ながらの走行
 *    logic.h    注文者判定・16方向スコアで逃げ先選択・非ブロッキング逃走・端停止
 *    ui.h       シリアル操作・状態表示・LED
 *
 *  起動時の流れ
 *    1. 74HC595×2 経由の XSHUT で全ToFを1個ずつ起動し、0x30〜0x3F を割り当てる
 *    2. 3秒のカウントダウン
 *    3. 下向きToF 2個で「机面までの距離」を校正する
 *    4. 外周ToF と KY-022（IRリング、CD74HC4067×2 で同時読み）の監視を開始
 *
 *  逃走の考え方
 *    ・16方向（22.5°刻み）をスコアリングし、「全手から離れる」「障害物クリアランス」
 *      「端の安全」「注文者方向への弱い加点」で逃げ先を選ぶ。
 *    ・逃走は非ブロッキング。旋回→前進/後退バーストを1ループずつ進めるので、
 *      逃走中も毎ループ全ToF・IR・シリアル（'x'）を更新できる。
 *    ・至近距離の手、または進行方向のクリアランス悪化で即中断して再計画する。
 *
 *  安全設計
 *    ・前後どちらかの下向きToFが「机面なし」と判定したら、その場で停止して
 *      ラッチする。自動では再発進しない。
 *    ・停止中に 'r' を送ると、安全な方向へ少しだけ下がって復帰を試す。
 *    ・'x' は非常停止。
 *
 *  注意
 *    ・IRリングは NE555 の 38kHz 連続発振、受光は KY-022 を想定している。
 *      その場合、赤外線に固有IDは乗らない。このコードは「KY-022が受けた方向」と
 *      「VL53L0Xが手を見た方向・時刻」を照合して注文者と判定する。
 *      固有IDが必要ならIRリング側にマイコンを追加し、受信側にデコードを足す。
 *
 *    ・机の端センサの校正は、必ず皿を机の中央に置いた状態で行う。
 *    ・TURN_RATE_DPS と ESCAPE_PWM は実機で必ず調整する。
 * ============================================================================
 */

#include "config.h"
#include "sensors.h"
#include "motion.h"
#include "logic.h"
#include "ui.h"

// ============================================================================
//  セットアップ
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.println();
  Serial.println("==============================================");
  Serial.println("  mekatoro_6 : 逃げる皿");
  Serial.println("  ESP32-S3 / VL53L0X x16 / IR x14");
  Serial.println("==============================================");

  initSensorPins();
  initMotors();
  stopMotors();

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  Wire.setClock(400000);

  initTofArray();

  Serial.println();
  Serial.println("[EDGE] 皿を机の中央に置いてください。3秒後に机面を校正します。");
  for (int i = 3; i >= 1; i--) {
    Serial.printf("  %d...\n", i);
    digitalWrite(PIN_STATUS_LED, HIGH);
    delay(200);
    digitalWrite(PIN_STATUS_LED, LOW);
    delay(800);
  }

  bool frontOk = calibrateEdge(0);
  bool backOk  = calibrateEdge(1);

  // 校正直後の値を全センサ分そろえる
  readAllTof();

  if (frontOk && backOk) {
    setMode(MODE_MONITOR);
    Serial.println("[OK] 机面の校正完了。監視を開始します。");
  } else {
    setMode(MODE_EDGE_STOP);
    Serial.println("[NG] 机面の校正に失敗。机の上に置いてリセットしてください。");
  }

  printHelp();
  printStatus();
}

// ============================================================================
//  メインループ
// ============================================================================
void loop() {
  uint32_t now = millis();
  if (lastLoopMs != 0) loopPeriodMs = (uint16_t)(now - lastLoopMs);
  lastLoopMs = now;

  handleSerial();

  // 赤外線と全ToFを更新
  pollIr();
  readAllTof();
  updateLed();

  // 安全最優先 : 前後どちらかが端なら停止
  bool frontSafe = edgeSafe(0);
  bool backSafe  = edgeSafe(1);

  if ((!frontSafe || !backSafe) &&
      robotMode != MODE_EDGE_STOP && robotMode != MODE_STOP) {
    enterEdgeStop();
  }

  if (robotMode == MODE_EDGE_STOP || robotMode == MODE_STOP) {
    stopMotors();
    return;
  }

  // 逃げるべき手を全部集める（複数方向対応）
  ThreatSet threats = collectThreats();

  if (threats.count == 0) {
    escapeStop();             // 逃走中でも即停止
    if (threats.anyOwner) {
      setMode(MODE_OWNER);    // 注文者の手 : その場にとどまる
    } else {
      setMode(MODE_MONITOR);
    }
    return;
  }

  // 逃走中も危険を再チェックする。
  //  - 至近距離の手が現れた
  //  - 進行方向のクリアランスが CLEARANCE_MM を切った
  // のどちらかなら、いったん止めて次のループで再計画する。
  if (escapeActive()) {
    bool abortEscape = anyRingTooClose();

    if (!abortEscape && escCtl.phase == ESC_BURST) {
      float travelDeg = escCtl.forward ? 0.0f : 180.0f;
      if (headingClearanceMm(travelDeg) < CLEARANCE_MM) abortEscape = true;
    }

    if (abortEscape) escapeStop();
  }

  if (!escapeActive()) {
    // 16方向をスコアリングして逃げ先を選ぶ
    EscapePlan plan = chooseEscape(threats);

    if (!plan.valid) {
      stopMotors();
      setMode(MODE_BLOCKED);  // 囲まれた / 安全に走れる方向がない
      return;
    }

    setMode(MODE_ESCAPE);
    escapeBegin(plan);
  }

  // 逃走状態を1段だけ進める（ブロッキングしない）。
  // ここで戻るので、次のループで ToF / IR / シリアル(x) を更新できる。
  escapeStep();
}
