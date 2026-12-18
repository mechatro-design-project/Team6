#pragma once
#include <stdint.h>
#include <cstddef>
class FakeWire {
 public:
  void end() {}
  bool begin(int, int, uint32_t) { return true; }
  void setTimeOut(uint16_t) {}
  void beginTransmission(uint8_t address);
  std::size_t write(uint8_t byte);
  uint8_t endTransmission(bool stop = true);
  uint8_t requestFrom(uint8_t address, uint8_t count);
  int read();
};
extern FakeWire Wire;
