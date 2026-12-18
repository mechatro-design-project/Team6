#include <Arduino.h>
#include <Team6Pins.h>
#include <Team6Sync.h>

#if !defined(__AVR_ATmega328P__)
#error This sketch requires the classic ATmega328P Nano.
#endif

Team6Sync::Slave control;
uint32_t appliedGeneration = 0;
uint8_t appliedCount = 0;

void holdLow(uint8_t pin) {
  digitalWrite(pin, LOW); // NEVER write HIGH or enable the Nano's 5V pull-up.
  pinMode(pin, OUTPUT);
}
void releasePin(uint8_t pin) {
  pinMode(pin, INPUT);
  digitalWrite(pin, LOW); // keep PORT latch / internal pull-up off
}

void setup() {
  for (uint8_t pin : Team6Pins::NanoXshut) holdLow(pin);
  releasePin(Team6Pins::NanoAck);
  releasePin(Team6Pins::NanoRequest);
  control.begin(millis(), digitalRead(Team6Pins::NanoRequest) == HIGH);
}

void loop() {
  control.tick(millis(), digitalRead(Team6Pins::NanoRequest) == HIGH);
  if (appliedGeneration != control.resetGeneration) {
    for (uint8_t pin : Team6Pins::NanoXshut) holdLow(pin);
    appliedCount = 0;
    appliedGeneration = control.resetGeneration;
  }
  while (appliedCount < control.enabledCount) {
    releasePin(Team6Pins::NanoXshut[appliedCount++]);
  }
  if (control.ackLow) holdLow(Team6Pins::NanoAck);
  else releasePin(Team6Pins::NanoAck);
}
