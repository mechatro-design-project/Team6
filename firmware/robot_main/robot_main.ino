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
float gyroBias = 0;
uint32_t biasStamp = 0, settledAt = 0;
unsigned biasSamples = 0;
bool settling = false;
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
  Serial.println("Keep robot stationary at the center of the table. g=start after READY, p=status, x=stop");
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
    const auto imu = Team6::getImuReading();
    if (imu.status == Team6::DataStatus::Valid && imu.sampledAtMs != biasStamp) {
      biasStamp = imu.sampledAtMs;
      const float z = imu.angularVelocityDps[2];
      if (fabsf(z) > 8) {
        latchStop(MODE_FAULT, "keep robot still during calibration");
        return false;
      }
      gyroBias += (z - gyroBias) / ++biasSamples;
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
      if (biasSamples < 20 || imu.status != Team6::DataStatus::Valid) {
        latchStop(MODE_FAULT, "gyro calibration failed");
        return false;
      }
      setMode(MODE_READY);
      printIfWritable("READY: g to start\n");
      return true;
    }
  } else if (Team6::allEdgesSafe()) {
    return true;
  }

  latchStop(MODE_EDGE_STOP, "edge unsafe; reset to restart");
  return false;
}

void serviceEscape() {
  const auto imu = Team6::getImuReading();
  if (imu.status != Team6::DataStatus::Valid) {
    latchStop(MODE_FAULT, "IMU unavailable");
    return;
  }
  static bool pending = false;
  static uint32_t firstSeen = 0;
  if (settling) {
    if (uint32_t(millis() - settledAt) < 100) return;
    for (auto& t : tofState) {
      if (t.valid && int32_t(t.stampMs - settledAt) <= 0) t = {};
    }
    settling = false;
  }
  if (anyRingTooClose()) {
    pending = false;
    if (!escapeStop()) latchStop(MODE_FAULT, "motor output failed");
    else setMode(MODE_BLOCKED);
    return;
  }
  const ThreatSet threats = collectThreats();
  // Allow a new bracelet three complete pulses before the first movement.
  if (!threats.count || escapeActive()) pending = false;
  if (threats.count && !escapeActive()) {
    if (!pending) {
      firstSeen = millis();
      pending = true;
      setMode(MODE_MONITOR);
    }
    if (uint32_t(millis() - firstSeen) < 90) return;
    pending = false;
  }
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
    if (escCtl.phase == ESC_TURN) {
      const uint32_t dt = imu.sampledAtMs - escCtl.imuStamp;
      escCtl.imuStamp = imu.sampledAtMs;
      escCtl.turnedDeg += CLOCKWISE_Z_SIGN * escCtl.turnDir *
          (imu.angularVelocityDps[2] - gyroBias) * dt * 0.001f;
      if (dt > 100 || millis() - escCtl.startMs >= 2000 || escCtl.turnedDeg < -10) {
        latchStop(MODE_FAULT, "turn feedback fault");
        return;
      }
      if (escCtl.turnedDeg >= escCtl.targetDeg - 5) {
        if (!escapeStop()) latchStop(MODE_FAULT, "motor output failed");
        return;
      }
    } else if (headingClearanceMm(travelDeg) < CLEARANCE_MM) {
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
  if (!driveAllowed || robotMode == MODE_READY) return;

  refreshRingReadings();
  const bool moving = escapeActive();
  serviceEscape();
  if (moving && !escapeActive()) {
    if (robotMode == MODE_ESCAPE) setMode(MODE_MONITOR);
    settling = true;
    settledAt = millis();
    for (auto& t : tofState) t = {};
  }
}
