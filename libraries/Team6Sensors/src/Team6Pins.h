#pragma once
#include <stdint.h>

namespace Team6Pins {
constexpr uint8_t IrSignal = 1;
constexpr uint8_t IrSelect[4] = {4, 5, 6, 7};
constexpr uint8_t Sda = 8, Scl = 9;
constexpr uint8_t Motor[4] = {10, 11, 12, 13};
constexpr uint8_t EdgeXshut[4] = {14, 15, 21, 38}; // front, back, left, right
constexpr uint8_t ImuInt = 16, Request = 17, Ack = 18;
// Classic Nano: A0=14, A1=15, A2=16, A3=17, A4=18.
constexpr uint8_t NanoXshut[14] = {2,3,4,5,6,7,8,9,10,11,12,14,15,16};
constexpr uint8_t NanoRequest = 17, NanoAck = 18;
}
