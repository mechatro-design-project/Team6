/*
 * motion.h  -  2輪差動駆動と、端を監視しながらの旋回・前進・後退
 */
#pragma once

#include "config.h"
#include "sensors.h"

// ============================================================================
//  PWM (Arduino-ESP32 2.x/3.x 両対応)
// ============================================================================
inline void pwmSetup(uint8_t pin, uint8_t ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(pin, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
#else
  ledcSetup(ch, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  ledcAttachPin(pin, ch);
#endif
}

inline void stopMotors();

inline void pwmWrite(uint8_t pin, uint8_t ch, uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ch;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ch, duty);
#endif
}

inline void initMotors() {
#if MOTOR_IN_IN_MODE
  // IN1/IN2 方式: 4本ともPWM
  pwmSetup(PIN_MOTOR_L_PWM, 0);
  pwmSetup(PIN_MOTOR_L_DIR, 1);
  pwmSetup(PIN_MOTOR_R_PWM, 2);
  pwmSetup(PIN_MOTOR_R_DIR, 3);
#else
  // PWM + DIR 方式
  pwmSetup(PIN_MOTOR_L_PWM, 0);
  pwmSetup(PIN_MOTOR_R_PWM, 1);
  pinMode(PIN_MOTOR_L_DIR, OUTPUT);
  pinMode(PIN_MOTOR_R_DIR, OUTPUT);
  digitalWrite(PIN_MOTOR_L_DIR, LOW);
  digitalWrite(PIN_MOTOR_R_DIR, LOW);
#endif
  stopMotors();
}

// speed: -255〜+255。正 = 前進
inline void setMotor(uint8_t pwmPin, uint8_t dirPin,
                     uint8_t pwmCh, uint8_t dirCh, int speed) {
  int mag = speed;
  if (mag < 0) mag = -mag;
  if (mag > 255) mag = 255;

#if MOTOR_IN_IN_MODE
  if (speed >= 0) {
    pwmWrite(pwmPin, pwmCh, (uint8_t)mag);
    pwmWrite(dirPin, dirCh, 0);
  } else {
    pwmWrite(pwmPin, pwmCh, 0);
    pwmWrite(dirPin, dirCh, (uint8_t)mag);
  }
#else
  digitalWrite(dirPin, (speed >= 0) ? HIGH : LOW);
  pwmWrite(pwmPin, pwmCh, (uint8_t)mag);
  (void)dirCh;
#endif
}

inline void setMotors(int left, int right) {
  setMotor(PIN_MOTOR_L_PWM, PIN_MOTOR_L_DIR, 0, 1, left);
  setMotor(PIN_MOTOR_R_PWM, PIN_MOTOR_R_DIR, 2, 3, right);
}

inline void stopMotors() {
  setMotors(0, 0);
}

// ============================================================================
//  旋回
// ============================================================================
// errorDeg: 目標方位 - 現在方位 [deg]。正 = 時計回り(右)。
// 時間制御なので、TURN_RATE_DPS を実機で必ず校正する。
inline bool turnInPlace(float errorDeg) {
  float absErr = fabs(errorDeg);
  if (absErr < 3.0f) return true;

  int32_t duration = (int32_t)(absErr / TURN_RATE_DPS * 1000.0f);
  duration = clampInt(duration, 50, 1500);
  int dir = (errorDeg > 0.0f) ? +1 : -1;

  uint32_t start = millis();
  uint32_t lastCheck = 0;

  while ((int32_t)(millis() - start) < duration) {
    setMotors(dir * TURN_PWM, -dir * TURN_PWM);

    uint32_t now = millis();
    if (now - lastCheck >= EDGE_CHECK_MS) {
      readEdgeNow(0);
      readEdgeNow(1);
      if (!edgeSafe(0) || !edgeSafe(1)) {
        stopMotors();
        return false;
      }
      lastCheck = now;
    }

    pollIr();
    delay(2);
  }

  stopMotors();
  delay(40);
  return true;
}

// ============================================================================
//  前進/後退の短いバースト
// ============================================================================
// 進行方向の端センサと、進行方向の外周ToFだけを監視する。
inline bool driveBurst(bool forward, uint16_t ms) {
  uint8_t edge = forward ? 0 : 1;
  uint8_t ringSec = forward ? 0 : (RING_COUNT / 2);   // 0=前, 7=後ろ

  uint32_t start = millis();
  uint32_t lastCheck = 0;

  while ((int32_t)(millis() - start) < (int32_t)ms) {
    int pwm = forward ? ESCAPE_PWM : -ESCAPE_PWM;
    setMotors(pwm, pwm);

    uint32_t now = millis();
    if (now - lastCheck >= EDGE_CHECK_MS) {
      readEdgeNow(edge);
      if (!edgeSafe(edge)) {
        stopMotors();
        return false;
      }

      uint16_t mm = readOneTof(ringSec);
      updateTofState(ringSec, mm, millis());
      if (mm != TOF_INVALID && mm < EMERGENCY_STOP_MM) {
        stopMotors();
        return false;
      }
      lastCheck = now;
    }

    pollIr();
    delay(2);
  }

  stopMotors();
  delay(30);
  return true;
}
