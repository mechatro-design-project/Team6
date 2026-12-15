#include <Arduino.h>
#include <stdlib.h>

enum class StopMode { Brake, Coast };
enum class WheelMode { Forward, Reverse, Brake, Coast };

struct WheelCommand {
  WheelMode mode;
  uint8_t duty;
};

constexpr uint8_t kMotorPins[] = {10, 11, 12, 13};  // Left IN1/IN2, right IN1/IN2.
constexpr bool kInvertLeft = false;
constexpr bool kInvertRight = false;
constexpr uint32_t kPwmFrequencyHz = 500;  // Initial bench value. Verify on hardware.
constexpr uint8_t kPwmResolution = 8;
constexpr uint32_t kFullDuty = 1U << kPwmResolution;
constexpr uint32_t kStopIntervalUs = 4000; // Two bench PWM periods; validate on hardware.
constexpr uint32_t kCommandDurationMs = 500;
constexpr WheelCommand kBrake{WheelMode::Brake, 0};
constexpr WheelCommand kCoast{WheelMode::Coast, 0};

WheelCommand leftWheel = kCoast;
WheelCommand rightWheel = kCoast;
bool motorsReady = false;
bool safetyStopped = false;
bool driveActive = false;
uint32_t driveStartedMs = 0;
char commandLine[24];
size_t commandSize = 0;
bool discardLine = false;

WheelCommand makeWheelCommand(int output, StopMode stopMode) {
  if (output == 0) {
    return stopMode == StopMode::Brake ? kBrake : kCoast;
  }

  const int magnitude = output > 0 ? output : -output;
  const uint8_t pwmDuty = static_cast<uint8_t>((magnitude * 255UL + 128UL) / 256UL);
  return {output > 0 ? WheelMode::Forward : WheelMode::Reverse, pwmDuty};
}

bool writeWheel(uint8_t in1, uint8_t in2, WheelCommand command, bool inverted) {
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

void disableMotorOutputs(size_t attachedPins) {
  for (size_t i = 0; i < sizeof(kMotorPins); ++i) {
    if (i < attachedPins) ledcDetach(kMotorPins[i]);
    pinMode(kMotorPins[i], OUTPUT);
    digitalWrite(kMotorPins[i], LOW);
  }
  motorsReady = false;
  safetyStopped = true;
  driveActive = false;
  Serial.println("Motor output fault. Drive disabled.");
}

bool writeMotorPair(WheelCommand left, WheelCommand right) {
  const bool leftOk = writeWheel(kMotorPins[0], kMotorPins[1], left, kInvertLeft);
  const bool rightOk = writeWheel(kMotorPins[2], kMotorPins[3], right, kInvertRight);
  return leftOk && rightOk;
}

bool applyMotorOutputs(WheelCommand left, WheelCommand right) {
  if (!motorsReady) return false;

  if (left.mode != leftWheel.mode || right.mode != rightWheel.mode) {
    // Enter the TA7267BP's Stop state before changing direction or braking.
    if (!writeMotorPair(kCoast, kCoast)) {
      disableMotorOutputs(sizeof(kMotorPins));
      return false;
    }
    delayMicroseconds(kStopIntervalUs);
  }

  if (!writeMotorPair(left, right)) {
    disableMotorOutputs(sizeof(kMotorPins));
    return false;
  }
  leftWheel = left;
  rightWheel = right;
  return true;
}

void requestSafetyStop() {
  safetyStopped = true;
  driveActive = false;
  applyMotorOutputs(kBrake, kBrake);
}

bool setMotorOutputs(int left, int right, StopMode mode = StopMode::Brake) {
  if (left < -256 || left > 256 || right < -256 || right > 256 ||
      (mode != StopMode::Brake && mode != StopMode::Coast)) {
    driveActive = false;
    applyMotorOutputs(kBrake, kBrake);
    return false;
  }
  if (safetyStopped && (left != 0 || right != 0 || mode != StopMode::Brake)) {
    return false;
  }

  return applyMotorOutputs(makeWheelCommand(left, mode), makeWheelCommand(right, mode));
}

void processMotorCommand() {
  char* separator;
  const long left = strtol(commandLine, &separator, 10);
  char* end = separator;
  long right = 0;
  if (separator != commandLine && *separator == ',') {
    right = strtol(separator + 1, &end, 10);
  }

  if (end == separator || end == separator + 1 || *end != '\0' ||
      left < -256 || left > 256 || right < -256 || right > 256) {
    setMotorOutputs(0, 0);
    driveActive = false;
    Serial.println("Invalid command. Use LEFT,RIGHT in -256..256.");
  } else if (setMotorOutputs(static_cast<int>(left), static_cast<int>(right))) {
    driveActive = left != 0 || right != 0;
    driveStartedMs = millis();
    Serial.println(driveActive ? "Drive (500 ms max)" : "Brake");
  } else {
    Serial.println("Command rejected.");
  }
}

void setup() {
  Serial.begin(115200);
  for (size_t i = 0; i < sizeof(kMotorPins); ++i) {
    if (!ledcAttach(kMotorPins[i], kPwmFrequencyHz, kPwmResolution)) {
      disableMotorOutputs(i);
      return;
    }
    if (!ledcWrite(kMotorPins[i], 0)) {
      disableMotorOutputs(i + 1);
      return;
    }
  }

  motorsReady = true;
  if (setMotorOutputs(0, 0)) {
    Serial.println("Bench test. Send LEFT,RIGHT with newline; 0,0 = brake; ! = latch stop.");
  }
}

void loop() {
  if (driveActive && millis() - driveStartedMs >= kCommandDurationMs) {
    driveActive = false;
    setMotorOutputs(0, 0);
  }

  // Consume at most one byte per iteration so serial traffic cannot postpone braking.
  if (!Serial.available()) return;
  const char input = static_cast<char>(Serial.read());
  if (input == '!') {
    requestSafetyStop();
    commandSize = 0;
    discardLine = true;
    Serial.println("Safety stop latched. Reset the board to clear it.");
  } else if (input == '\n') {
    if (!discardLine && commandSize != 0) {
      commandLine[commandSize] = '\0';
      processMotorCommand();
    }
    commandSize = 0;
    discardLine = false;
  } else if (input != '\r' && !discardLine) {
    const bool validCharacter = (input >= '0' && input <= '9') || input == '+' ||
                                input == '-' || input == ',' || input == ' ';
    if (validCharacter && commandSize < sizeof(commandLine) - 1) {
      commandLine[commandSize++] = input;
    } else {
      setMotorOutputs(0, 0);
      driveActive = false;
      discardLine = true;
    }
  }
}
