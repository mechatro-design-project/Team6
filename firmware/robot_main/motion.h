#pragma once

#include <Team6Sensors.h>
#include "motor_output.h"

static_assert(motor_control::MotorController::usesHardware(),
              "mekatoro_6 requires ESP32-S3 and Arduino-ESP32 3.x");

motor_control::MotorController motors;

// The motor controller starts with both wheels in Brake.
inline bool initMotors() {
  return motors.beginMotors();
}

inline bool stopMotors() {
  return motors.setMotorOutputs(0, 0, motor_control::StopMode::Brake);
}

inline bool setMotors(int left, int right) {
  // A cached reading can expire while the escape direction is being computed.
  if (!Team6::allEdgesSafe()) {
    motors.requestSafetyStop();
    return false;
  }
  return motors.setMotorOutputs(left, right);
}
