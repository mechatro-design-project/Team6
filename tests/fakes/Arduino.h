#pragma once
#include <stdint.h>
constexpr int LOW = 0, HIGH = 1, INPUT = 1, OUTPUT = 2, INPUT_PULLUP = 3;
using portMUX_TYPE = int;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define portENTER_CRITICAL_ISR(x) ((void)(x))
#define portEXIT_CRITICAL_ISR(x) ((void)(x))
#define IRAM_ATTR
uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);
void digitalWrite(uint8_t pin, int level);
int digitalRead(uint8_t pin);
void pinMode(uint8_t pin, int mode);
