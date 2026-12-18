/*
 * 逃げる皿 / Team6
 * ESP32-S3 (Arduino-ESP32 3.x), Team6Sensors, Pololu VL53L0X.
 * 配線とNanoの書き込み手順は WIRING.md / firmware/README.md を参照。
 * 機体は机の中央で静止させてから起動する。
 */

#include <Team6Sensors.h>
#include "logic.h"
#include "ui.h"

constexpr uint32_t kCalibrationDelayMs = 3000;
bool sensorsStarted = false;
bool calibrationStarted = false;
uint32_t sensorStartedAtMs = 0;
const char* stopReason = "";

void latchStop(RobotMode mode, const char* reason) {
  escCtl.phase = ESC_IDLE;
  if (!motors.requestSafetyStop()) {
    mode = MODE_FAULT;
    reason = "motor brake output failed";
  }
  stopReason = reason;
  setMode(mode);
}

void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  // USB output must not wait for the host while the robot is moving.
  Serial.setTxTimeoutMs(0);
#endif
  if (!initMotors()) {
    latchStop(MODE_FAULT, "motor initialization failed");
    return;
  }

  setMode(MODE_CALIBRATING);
  Serial.println("Keep robot stationary at the center of the table. p=status, x=stop");
  sensorsStarted = Team6::beginSensors(Team6::SensorLayout::FullRobot);
  if (!sensorsStarted) {
    latchStop(MODE_FAULT, Team6::lastSensorError());
    return;
  }
  sensorStartedAtMs = millis();
}

// Initial false readings are expected during calibration. Any false reading once
// operating, including invalid/stale readings or loss of Nano sync, latches stop.
bool serviceEdgeSafety() {
  if (robotMode == MODE_STOP || robotMode == MODE_EDGE_STOP ||
      robotMode == MODE_FAULT) return false;

  if (robotMode == MODE_CALIBRATING) {
    if (!Team6::sensorLinkHealthy()) {
      latchStop(MODE_FAULT, Team6::lastSensorError());
      return false;
    }
    if (!calibrationStarted) {
      if (millis() - sensorStartedAtMs >= kCalibrationDelayMs) {
        calibrationStarted = Team6::startEdgeCalibration();
        if (!calibrationStarted) latchStop(MODE_FAULT, "could not start edge calibration");
      }
      return false;
    }
    if (Team6::edgeCalibrationActive()) return false;
    for (const auto& edge : Team6::getEdgeReadings()) {
      if (edge.calibrated) continue;
      latchStop(MODE_FAULT, Team6::lastSensorError());
      return false;
    }
    if (Team6::allEdgesSafe()) {
      setMode(MODE_MONITOR);
      return true;
    }
  } else if (Team6::allEdgesSafe()) {
    return true;
  }

  latchStop(MODE_EDGE_STOP, "edge unsafe; reset to restart");
  return false;
}

void serviceEscape() {
  const ThreatSet threats = collectThreats();
  if (threats.count == 0) {
    if (!escapeStop()) {
      latchStop(MODE_FAULT, "motor output failed");
      return;
    }
    setMode(threats.anyOwner ? MODE_OWNER : MODE_MONITOR);
    return;
  }

  if (escapeActive()) {
    const float travelDeg = escCtl.forward ? 0.0f : 180.0f;
    if (anyRingTooClose() ||
        (escCtl.phase == ESC_BURST && headingClearanceMm(travelDeg) < CLEARANCE_MM)) {
      if (!escapeStop()) latchStop(MODE_FAULT, "motor output failed");
      return;
    }
  }

  if (!escapeActive()) {
    const EscapePlan plan = chooseEscape(threats);
    if (!plan.valid) {
      if (stopMotors()) {
        setMode(MODE_BLOCKED);
      } else {
        latchStop(MODE_FAULT, "motor output failed");
      }
      return;
    }
    setMode(MODE_ESCAPE);
    escapeBegin(plan);
  }

  if (!escapeStep()) {
    if (!motors.isReady()) {
      latchStop(MODE_FAULT, "motor output failed");
    } else {
      latchStop(MODE_EDGE_STOP, "edge unsafe; reset to restart");
    }
  }
}

void loop() {
  const uint32_t now = millis();
  if (lastLoopMs != 0) loopPeriodMs = static_cast<uint16_t>(now - lastLoopMs);
  lastLoopMs = now;

  if (sensorsStarted) Team6::updateSensors();
  const bool driveAllowed = serviceEdgeSafety();
  const bool canStop = driveAllowed || robotMode == MODE_CALIBRATING;
  if (readSerialStop(stopReason) && canStop) {
    latchStop(MODE_STOP, "manual stop; reset to restart");
    return;
  }
  // An x during startup must prevent the calibration from enabling movement.
  if (!driveAllowed) return;

  refreshRingReadings();
  serviceEscape();
}
