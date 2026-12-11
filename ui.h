/*
 * ui.h  -  シリアル操作とステータスLED
 */
#pragma once

#include "logic.h"

String commandBuffer = "";

// ============================================================================
//  表示
// ============================================================================
inline void printHelp() {
  Serial.println();
  Serial.println("=== mekatoro_6 ===");
  Serial.println(" h       : このヘルプ");
  Serial.println(" p       : 状態を1行表示");
  Serial.println(" s       : ToF / IR の一覧");
  Serial.println(" e<mm>   : 逃げ始める距離 (100-1900, 例 e500)");
  Serial.println(" a<mm>   : 接近警戒距離 (200-2000, 例 a1800)");
  Serial.println(" b       : 机面キャリブレーション値");
  Serial.println(" c       : 端停止ラッチ解除 (前後とも安全なとき)");
  Serial.println(" r       : 端から少し離れる復帰動作");
  Serial.println(" t       : 90度旋回テスト (TURN_RATE_DPSの校正用)");
  Serial.println(" x       : 非常停止 / g : 再開");
  Serial.println("==================");
  Serial.println();
}

inline void printStatus() {
  uint8_t tofReady = 0;
  for (uint8_t i = 0; i < TOF_COUNT; i++) if (tofOk[i]) tofReady++;

  IrDirection ird = irDirection();

  Serial.printf("[%s] loop=%ums tof=%u/%u IR=0x%04X irdir=%d(%.0fdeg,n%u,c%.2f) esc=%umm app=%umm edgeF=%s(%u/%u) edgeB=%s(%u/%u)\n",
                modeName(robotMode),
                loopPeriodMs,
                tofReady, TOF_COUNT,
                irMask(),
                ird.active ? (int)ird.sector : -1,
                ird.active ? ird.angleDeg : -1.0f,
                ird.count,
                ird.concentration,
                escapeDistanceMm,
                approachDistanceMm,
                edgeSafe(0) ? "OK" : "NG",
                edgeState[0].rawMm,
                edgeState[0].baselineMm,
                edgeSafe(1) ? "OK" : "NG",
                edgeState[1].rawMm,
                edgeState[1].baselineMm);
}

inline void printBaselines() {
  Serial.printf("[EDGE] front: calibrated=%d baseline=%umm raw=%umm safe=%d\n",
                edgeState[0].calibrated, edgeState[0].baselineMm,
                edgeState[0].rawMm, edgeSafe(0));
  Serial.printf("[EDGE] back : calibrated=%d baseline=%umm raw=%umm safe=%d\n",
                edgeState[1].calibrated, edgeState[1].baselineMm,
                edgeState[1].rawMm, edgeSafe(1));
}

inline void printSensorTable() {
  Serial.println(" idx  deg    raw  filt  close  ok ir hit");
  for (uint8_t i = 0; i < RING_COUNT; i++) {
    int raw = tofState[i].valid ? (int)tofState[i].rawMm : -1;
    int fil = tofState[i].valid ? (int)tofState[i].filteredMm : -1;
    Serial.printf("%4u %5.1f %6d %5d %6d %3d %2d %3u\n",
                  i, ringAngleDeg(i), raw, fil,
                  (int)tofState[i].closingMmS,
                  tofState[i].valid ? 1 : 0,
                  irState[i].active ? 1 : 0,
                  irState[i].hits);
  }
  Serial.println(" edge  raw  base  ok safe");
  for (uint8_t e = 0; e < 2; e++) {
    Serial.printf("  %s %5u %5u %3d %4d\n",
                  (e == 0) ? "F" : "B",
                  edgeState[e].rawMm,
                  edgeState[e].baselineMm,
                  edgeState[e].valid ? 1 : 0,
                  edgeSafe(e) ? 1 : 0);
  }

  IrDirection ird = irDirection();
  if (ird.active) {
    Serial.printf(" IR dir: sector=%u angle=%.1fdeg count=%u concentration=%.2f\n",
                  ird.sector, ird.angleDeg, ird.count, ird.concentration);
  } else {
    Serial.println(" IR dir: none");
  }
}

// ============================================================================
//  LED
// ============================================================================
inline void updateLed() {
  uint32_t t = millis() - modeSinceMs;
  bool on = false;

  switch (robotMode) {
    case MODE_MONITOR:   on = ((t % 2000) < 30);  break;  // 2秒に1回まばたき
    case MODE_OWNER:     on = ((t % 1000) < 500); break;  // ゆっくり
    case MODE_ESCAPE:    on = ((t % 120) < 60);   break;  // 速い
    case MODE_BLOCKED:   on = ((t % 400) < 150);  break;
    case MODE_EDGE_STOP: on = ((t % 100) < 50);   break;  // とても速い
    case MODE_STOP:      on = true;                break;
    default:             on = false;               break;
  }

  digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW);
}

// ============================================================================
//  シリアルコマンド
// ============================================================================
inline void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  char c = cmd[0];

  switch (c) {
    case 'h':
    case '?':
      printHelp();
      break;

    case 'p':
      printStatus();
      break;

    case 's':
      printSensorTable();
      break;

    case 'b':
      printBaselines();
      break;

    case 'e': {
      long v = cmd.substring(1).toInt();
      if (v >= 100 && v <= 1900) {
        escapeDistanceMm = (uint16_t)v;
        Serial.printf("[OK] escapeDistance = %u mm\n", escapeDistanceMm);
      } else {
        Serial.println("[NG] e は 100〜1900 mm");
      }
      break;
    }

    case 'a': {
      long v = cmd.substring(1).toInt();
      if (v >= 200 && v <= 2000) {
        approachDistanceMm = (uint16_t)v;
        Serial.printf("[OK] approachDistance = %u mm\n", approachDistanceMm);
      } else {
        Serial.println("[NG] a は 200〜2000 mm");
      }
      break;
    }

    case 'c':
      if (robotMode == MODE_EDGE_STOP || robotMode == MODE_STOP) {
        clearEdgeLatch();
      } else {
        Serial.println("[NG] 停止状態ではありません");
      }
      break;

    case 'r':
      recoverFromEdge();
      break;

    case 't':
      Serial.println("[TEST] 90度旋回。実際の角度を測って TURN_RATE_DPS を調整する。");
      {
        bool ok = turnInPlace(90.0f);
        stopMotors();
        Serial.printf("[TEST] %s\n", ok ? "done" : "aborted (edge?)");
      }
      break;

    case 'x':
      escapeStop();            // 逃走シーケンスも中断
      setMode(MODE_STOP);
      Serial.println("[STOP] 非常停止。'g' で再開");
      break;

    case 'g':
      if (edgeSafe(0) && edgeSafe(1)) {
        escapeStop();
        setMode(MODE_MONITOR);
        Serial.println("[OK] 再開");
      } else {
        Serial.println("[NG] 机面が安全ではありません");
      }
      break;

    default:
      Serial.printf("[NG] 不明なコマンド: %s\n", cmd.c_str());
      printHelp();
      break;
  }
}

inline void handleSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (commandBuffer.length() > 0) processCommand(commandBuffer);
      commandBuffer = "";
    } else if (commandBuffer.length() < 40) {
      commandBuffer += c;
    }
  }
}
