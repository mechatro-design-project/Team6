#pragma once
#include <Arduino.h>
#include <soc/gpio_struct.h>
inline int gpio_ll_get_level(gpio_dev_t*, uint32_t pin) { return digitalRead(uint8_t(pin)); }
inline void gpio_ll_set_level(gpio_dev_t*, uint32_t pin, uint32_t level) { digitalWrite(uint8_t(pin), int(level)); }
