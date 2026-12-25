#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

constexpr int kI2cSda = 8;
constexpr int kI2cScl = 9;
constexpr uint8_t kMpuAddress = 0x68;
constexpr uint8_t kSampleRateDivider = 0x19;
constexpr uint8_t kFilterConfig = 0x1A;
constexpr uint8_t kGyroConfig = 0x1B;
constexpr uint8_t kGyroZHigh = 0x47;
constexpr uint8_t kPowerManagement = 0x6B;
constexpr uint8_t kWhoAmI = 0x75;
constexpr double kGyroCountsPerDegreePerSecond = 131.0;  // ±250 deg/s.
constexpr double kClockwiseSign = -1.0;  // Assumes the sensor's +Z points up.
// Robot GY-521: one-turn estimates before correction were 357.5 deg right and 357.7 deg left.
constexpr double kGyroZGain = 1.0067;
constexpr uint32_t kSampleIntervalUs = 10000;
constexpr uint32_t kMaximumSampleGapUs = 50000;
constexpr int kCalibrationSamples = 100;
constexpr uint32_t kCalibrationSettleMs = 1000;
constexpr double kCalibrationMaxSpreadDps = 3.0;
constexpr double kDegToRad = 3.141592653589793 / 180.0;

struct TravelCalibration {
  int pwm;
  int distanceMm;
};

TravelCalibration calibrations[8]{};
double xMm = 0.0;
double yMm = 0.0;
bool havePositionEstimate = false;
bool positionLost = false;
double pendingTravelMm = 0.0;  // Zero means no pending straight move.
double startHeadingDeg = 0.0;
char command[40];
size_t commandLength = 0;
bool discardCommand = false;

bool headingValid = false;
double headingDeg = 0.0;
double biasDps = 0.0;
double previousDps = 0.0;
int32_t latestGyZRaw = 0;
uint32_t lastSampleUs = 0;
uint32_t lastPrintMs = 0;
const char* headingError = nullptr;

void reportHeadingError(const char* message) {
  headingValid = false;
  headingError = message;
  lastPrintMs = millis();
  Serial.println(headingError);
}

bool readRegisters(uint8_t firstRegister, uint8_t* bytes, size_t count) {
  Wire.beginTransmission(kMpuAddress);
  Wire.write(firstRegister);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(kMpuAddress, count, true) != count) return false;

  for (size_t i = 0; i < count; ++i) {
    const int value = Wire.read();
    if (value < 0) return false;
    bytes[i] = static_cast<uint8_t>(value);
  }
  return true;
}

bool writeRegister(uint8_t address, uint8_t value) {
  Wire.beginTransmission(kMpuAddress);
  Wire.write(address);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readGyroZRaw(int32_t& raw) {
  uint8_t bytes[2];
  if (!readRegisters(kGyroZHigh, bytes, sizeof(bytes))) return false;

  const uint16_t bits = (static_cast<uint16_t>(bytes[0]) << 8) | bytes[1];
  raw = bits < 0x8000 ? bits : static_cast<int32_t>(bits) - 65536;
  return true;
}

bool calibrateGyro() {
  double sum = 0.0;
  double minRate = 250.0;
  double maxRate = -250.0;
  for (int i = 0; i < kCalibrationSamples; ++i) {
    int32_t raw;
    if (!readGyroZRaw(raw)) {
      Serial.print("Gyro calibration read failed at sample ");
      Serial.println(i + 1);
      reportHeadingError("Calibration failed: GyZ read error. Check I2C wiring and reset.");
      return false;
    }
    const double rateDps = raw / kGyroCountsPerDegreePerSecond;
    sum += rateDps;
    if (rateDps < minRate) minRate = rateDps;
    if (rateDps > maxRate) maxRate = rateDps;
    delay(kSampleIntervalUs / 1000);
  }
  const double spreadDps = maxRate - minRate;
  if (spreadDps > kCalibrationMaxSpreadDps) {
    Serial.print("GyZ spread during calibration: ");
    Serial.print(spreadDps, 2);
    Serial.print(" deg/s (limit: ");
    Serial.print(kCalibrationMaxSpreadDps, 2);
    Serial.println(" deg/s).");
    reportHeadingError("Calibration failed: GyZ varied too much. Keep the board still and reset.");
    return false;
  }
  biasDps = sum / kCalibrationSamples;
  return true;
}

bool setTravelCalibration(int pwm, int distanceMm) {
  if (pendingTravelMm != 0.0 || pwm == 0 || pwm < -256 || pwm > 256 ||
      distanceMm <= 0) {
    return false;
  }
  for (TravelCalibration& entry : calibrations) {
    if (entry.pwm == pwm || entry.pwm == 0) {
      entry = {pwm, distanceMm};
      return true;
    }
  }
  return false;
}

bool startEstimatedMove(int pwm) {
  if (!headingValid || positionLost || pendingTravelMm != 0.0 || pwm == 0) return false;
  for (const TravelCalibration& entry : calibrations) {
    if (entry.pwm == pwm) {
      startHeadingDeg = headingDeg;
      pendingTravelMm = pwm > 0 ? entry.distanceMm : -entry.distanceMm;
      return true;
    }
  }
  return false;
}

bool finishEstimatedMove() {
  if (!headingValid || positionLost || pendingTravelMm == 0.0) return false;

  double turnDeg = headingDeg - startHeadingDeg;
  if (turnDeg > 180.0) turnDeg -= 360.0;
  if (turnDeg < -180.0) turnDeg += 360.0;
  const double midHeadingRad = (startHeadingDeg + 0.5 * turnDeg) * kDegToRad;
  xMm += pendingTravelMm * cos(midHeadingRad);
  yMm += pendingTravelMm * sin(midHeadingRad);
  pendingTravelMm = 0.0;
  havePositionEstimate = true;
  return true;
}

void printPosition() {
  Serial.print("Heading deg: ");
  Serial.print(headingDeg, 1);
  Serial.print("  GyZ: ");
  Serial.print(latestGyZRaw / kGyroCountsPerDegreePerSecond, 2);
  Serial.print(" deg/s  raw: ");
  Serial.print(latestGyZRaw);
  Serial.print("  Yaw rate: ");
  Serial.print(previousDps, 2);
  Serial.print(" deg/s");
  if (pendingTravelMm != 0.0) {
    Serial.println("  X/Y: move pending");
  } else if (positionLost || !havePositionEstimate) {
    Serial.println("  X/Y: NotReady");
  } else {
    Serial.print("  X mm (est): ");
    Serial.print(xMm, 1);
    Serial.print("  Y mm (est): ");
    Serial.println(yMm, 1);
  }
}

void processCommand() {
  int pwm, distanceMm;
  char extra;
  if (sscanf(command, "cal %4d %6d %c", &pwm, &distanceMm, &extra) == 2) {
    Serial.println(setTravelCalibration(pwm, distanceMm) ? "Calibration recorded"
                                                         : "Calibration rejected");
  } else if (sscanf(command, "start %4d %c", &pwm, &extra) == 1) {
    Serial.println(startEstimatedMove(pwm) ? "Move recorded. Drive the calibrated pulse now."
                                         : "Start rejected. Check calibration and status.");
  } else if (strcmp(command, "end") == 0) {
    if (finishEstimatedMove()) {
      printPosition();
    } else {
      Serial.println("No move to finish.");
    }
  } else if (strcmp(command, "abort") == 0 && pendingTravelMm != 0.0) {
    pendingTravelMm = 0.0;
    positionLost = true;
    Serial.println("Move interrupted. Reset at the origin to re-estimate X/Y.");
  } else {
    Serial.println("Commands: cal PWM DISTANCE_MM | start PWM | end | abort");
  }
}

void pollCommands() {
  if (!Serial.available()) return;
  const char input = static_cast<char>(Serial.read());
  if (input == '\n') {
    if (!discardCommand && commandLength > 0) {
      command[commandLength] = '\0';
      processCommand();
    }
    commandLength = 0;
    discardCommand = false;
  } else if (input != '\r' && !discardCommand) {
    if (commandLength < sizeof(command) - 1) {
      command[commandLength++] = input;
    } else {
      discardCommand = true;
    }
  }
}

void setup() {
  Serial.begin(115200);
  if (!Wire.begin(kI2cSda, kI2cScl, 100000)) {
    reportHeadingError("I2C initialization failed.");
    return;
  }
  Wire.setTimeOut(20);

  // This standalone sketch polls I2C; the optional INT pin is not needed.
  uint8_t deviceId = 0;
  if (!readRegisters(kWhoAmI, &deviceId, 1) || deviceId != kMpuAddress ||
      !writeRegister(kPowerManagement, 0x01)) {
    reportHeadingError("MPU6050 not found at 0x68 or wake-up failed.");
    return;
  }
  delay(100);
  if (!writeRegister(kFilterConfig, 0x03) ||
      !writeRegister(kGyroConfig, 0x00) ||
      !writeRegister(kSampleRateDivider, 9)) {
    reportHeadingError("MPU6050 configuration failed.");
    return;
  }
  delay(100);

  Serial.println("Keep the board still. Gyro calibration starts in 1 second.");
  delay(kCalibrationSettleMs);
  if (!calibrateGyro()) return;
  Serial.print("GyZ offset: ");
  Serial.print(biasDps, 2);
  Serial.println(" deg/s");
  Serial.println("Heading origin set to 0 deg. X and Y: NotReady.");
  Serial.println("Register measured distance per 500 ms straight motor pulse, including braking.");
  Serial.println("Commands: cal PWM DISTANCE_MM | start PWM | end | abort");

  // Start measuring sample intervals after the startup messages.
  lastSampleUs = micros();
  lastPrintMs = millis();
  headingValid = true;
}

void loop() {
  if (!headingValid) {
    const uint32_t nowMs = millis();
    if (headingError && nowMs - lastPrintMs >= 1000) {
      lastPrintMs = nowMs;
      Serial.println(headingError);
    }
    return;
  }
  const uint32_t sampleUs = micros();
  const uint32_t elapsedUs = sampleUs - lastSampleUs;
  if (elapsedUs >= kSampleIntervalUs) {
    if (elapsedUs > kMaximumSampleGapUs) {
      static char message[112];
      snprintf(message, sizeof(message),
               "Heading invalid: sample timeout (%lu.%03lu ms, limit %lu ms). Reset to set a new origin.",
               static_cast<unsigned long>(elapsedUs / 1000),
               static_cast<unsigned long>(elapsedUs % 1000),
               static_cast<unsigned long>(kMaximumSampleGapUs / 1000));
      reportHeadingError(message);
      return;
    }
    int32_t raw;
    if (!readGyroZRaw(raw)) {
      reportHeadingError("Heading invalid: I2C GyZ read failed. Check wiring and reset.");
      return;
    }
    const double rawDps = raw / kGyroCountsPerDegreePerSecond;
    if (fabs(rawDps) >= 249.0) {
      reportHeadingError("Heading invalid: saturated gyro sample. Reset to set a new origin.");
      return;
    }
    latestGyZRaw = raw;
    const double rateDps = kClockwiseSign * (rawDps - biasDps) * kGyroZGain;
    headingDeg = fmod(headingDeg + (previousDps + rateDps) * 0.5 * elapsedUs / 1000000.0,
                      360.0);
    if (headingDeg < 0.0) headingDeg += 360.0;
    previousDps = rateDps;
    lastSampleUs = sampleUs;
  }

  pollCommands();

  if (millis() - lastPrintMs >= 200) {
    lastPrintMs = millis();
    printPosition();
  }
}
