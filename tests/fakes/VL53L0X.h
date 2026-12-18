#pragma once
#include <stdint.h>
class VL53L0X {
 public:
  void setTimeout(uint16_t) {}
  bool init();
  void setAddress(uint8_t address);
  bool setMeasurementTimingBudget(uint32_t) { return true; }
  void startContinuous(uint32_t periodMs);
 private:
  int index_ = -1;
};
