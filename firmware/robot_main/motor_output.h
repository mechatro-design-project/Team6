#pragma once

#include <Arduino.h>

#if defined(ARDUINO_ARCH_ESP32)
#include <esp_arduino_version.h>
#include <sdkconfig.h>
#endif

#if defined(CONFIG_IDF_TARGET_ESP32S3) && ESP_ARDUINO_VERSION_MAJOR >= 3
#define TEAM6_MOTOR_HARDWARE 1
#else
#define TEAM6_MOTOR_HARDWARE 0
#endif

namespace motor_control {

enum class StopMode { Brake, Coast };
enum class WheelMode { Forward, Reverse, Brake, Coast };

struct WheelCommand {
  WheelMode mode;
  uint8_t duty;
};

class MotorController {
 public:
  static constexpr bool usesHardware() { return TEAM6_MOTOR_HARDWARE != 0; }

  bool beginMotors() {
    if (safetyStopped_) return false;
    if (ready_) return true;
#if TEAM6_MOTOR_HARDWARE
    for (size_t i = 0; i < kPinCount; ++i) {
      const uint8_t pin = motorPin(i);
      if (!ledcAttach(pin, kPwmFrequencyHz, kPwmResolution)) {
        disableMotorOutputs(i);
        return false;
      }
      if (!ledcWrite(pin, 0)) {
        disableMotorOutputs(i + 1);
        return false;
      }
    }
#endif
    ready_ = true;
    return setMotorOutputs(0, 0);
  }

  bool setMotorOutputs(int left, int right, StopMode mode = StopMode::Brake) {
    if (left < -256 || left > 256 || right < -256 || right > 256 ||
        (mode != StopMode::Brake && mode != StopMode::Coast)) {
      applyMotorOutputs(brakeCommand(), brakeCommand());
      return false;
    }
    if (safetyStopped_ && (left != 0 || right != 0 || mode != StopMode::Brake)) {
      return false;
    }
    return applyMotorOutputs(makeWheelCommand(left, mode), makeWheelCommand(right, mode));
  }

  bool requestSafetyStop() {
    safetyStopped_ = true;
    return applyMotorOutputs(brakeCommand(), brakeCommand());
  }

  WheelCommand leftCommand() const { return left_; }
  WheelCommand rightCommand() const { return right_; }
  bool isReady() const { return ready_; }

 private:
  static constexpr WheelCommand brakeCommand() { return {WheelMode::Brake, 0}; }
  static constexpr WheelCommand coastCommand() { return {WheelMode::Coast, 0}; }

  static WheelCommand makeWheelCommand(int output, StopMode mode) {
    if (output == 0) return mode == StopMode::Brake ? brakeCommand() : coastCommand();
    const int magnitude = output > 0 ? output : -output;
    const uint8_t duty = static_cast<uint8_t>((magnitude * 255UL + 128UL) / 256UL);
    return {output > 0 ? WheelMode::Forward : WheelMode::Reverse, duty};
  }

  bool applyMotorOutputs(WheelCommand left, WheelCommand right) {
    if (!ready_) return false;
    if (left.mode == left_.mode && right.mode == right_.mode &&
        left.duty == left_.duty && right.duty == right_.duty) return true;
#if TEAM6_MOTOR_HARDWARE
    if (left.mode != left_.mode || right.mode != right_.mode) {
      // Enter the TA7267BP's Stop state before changing direction or braking.
      if (!writeMotorPair(coastCommand(), coastCommand())) {
        disableMotorOutputs(kPinCount);
        return false;
      }
      delayMicroseconds(kStopIntervalUs);
    }
    if (!writeMotorPair(left, right)) {
      disableMotorOutputs(kPinCount);
      return false;
    }
#endif
    left_ = left;
    right_ = right;
    return true;
  }

#if TEAM6_MOTOR_HARDWARE
  static constexpr size_t kPinCount = 4;
  static constexpr bool kInvertLeft = false;
  static constexpr bool kInvertRight = false;
  static constexpr uint32_t kPwmFrequencyHz = 500; // Verify on hardware.
  static constexpr uint8_t kPwmResolution = 8;
  static constexpr uint32_t kFullDuty = 1U << kPwmResolution;
  static constexpr uint32_t kStopIntervalUs = 4000;

  static uint8_t motorPin(size_t index) {
    static constexpr uint8_t pins[kPinCount] = {10, 11, 12, 13};
    return pins[index];
  }

  static bool writeWheel(uint8_t in1, uint8_t in2, WheelCommand command, bool inverted) {
    const uint32_t driveDuty = command.duty == 255 ? kFullDuty : command.duty;
    uint32_t duty1 = 0;
    uint32_t duty2 = 0;
    switch (command.mode) {
      case WheelMode::Forward: duty1 = driveDuty; break;
      case WheelMode::Reverse: duty2 = driveDuty; break;
      case WheelMode::Brake: duty1 = duty2 = kFullDuty; break;
      case WheelMode::Coast: break;
    }
    const bool firstOk = ledcWrite(in1, inverted ? duty2 : duty1);
    const bool secondOk = ledcWrite(in2, inverted ? duty1 : duty2);
    return firstOk && secondOk;
  }

  static bool writeMotorPair(WheelCommand left, WheelCommand right) {
    const bool leftOk = writeWheel(motorPin(0), motorPin(1), left, kInvertLeft);
    const bool rightOk = writeWheel(motorPin(2), motorPin(3), right, kInvertRight);
    return leftOk && rightOk;
  }

  void disableMotorOutputs(size_t attachedPins) {
    for (size_t i = 0; i < kPinCount; ++i) {
      const uint8_t pin = motorPin(i);
      if (i < attachedPins) ledcDetach(pin);
      pinMode(pin, OUTPUT);
      digitalWrite(pin, LOW);
    }
    ready_ = false;
    safetyStopped_ = true;
    left_ = right_ = coastCommand();
  }
#endif

  WheelCommand left_ = coastCommand();
  WheelCommand right_ = coastCommand();
  bool ready_ = false;
  bool safetyStopped_ = false;
};

}  // namespace motor_control

#undef TEAM6_MOTOR_HARDWARE
