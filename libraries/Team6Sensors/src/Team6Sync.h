#pragma once
#include <stdint.h>

namespace Team6Sync {
constexpr uint32_t ResetPulseMs = 300, StepPulseMs = 20;
constexpr uint32_t ResetMinimumMs = 200, StepMinimumMs = 10, StepMaximumMs = 40;
constexpr uint32_t AckHoldMs = 50, ReplyTimeoutMs = 200, StableMs = 2;
constexpr uint32_t HeartbeatMs = 100, MaximumServiceGapMs = 25;
inline uint32_t age(uint32_t now, uint32_t then) { return now - then; }

class DebouncedInput {
 public:
  void begin(bool high, uint32_t now) { raw_ = stable_ = high; since_ = now; }
  bool update(bool high, uint32_t now) {
    if (raw_ != high) { raw_ = high; since_ = now; }
    if (stable_ != raw_ && age(now, since_) >= StableMs) stable_ = raw_;
    return stable_;
  }
 private:
  bool raw_ = true, stable_ = true;
  uint32_t since_ = 0;
};

// Hardware wrapper must apply enabledCount/resetGeneration BEFORE driving ACK low.
class Slave {
 public:
  void begin(uint32_t now, bool reqHigh) {
    input_.begin(reqHigh, now); previous_ = reqHigh; armed_ = false;
    synchronized = ackLow = false; enabledCount = 0; resetGeneration = 0;
    highSince_ = now; pulse_ = false;
  }
  void tick(uint32_t now, bool reqHigh) {
    const bool high = input_.update(reqHigh, now);
    if (ackLow) {
      if (age(now, ackSince_) >= AckHoldMs) {
        ackLow = false; armed_ = false; highSince_ = now;
      }
      previous_ = high;
      return;
    }
    if (!armed_) {
      if (!high) highSince_ = now;
      if (high && age(now, highSince_) >= StableMs) armed_ = true;
      previous_ = high;
      return;
    }
    if (previous_ && !high) { lowSince_ = now; pulse_ = true; }
    if (!previous_ && high && pulse_) {
      pulse_ = false;
      const uint32_t width = age(now, lowSince_);
      bool accepted = false;
      if (width >= ResetMinimumMs) {
        enabledCount = 0; ++resetGeneration; synchronized = true; accepted = true;
      } else if (synchronized && width >= StepMinimumMs && width <= StepMaximumMs) {
        if (enabledCount < 14) ++enabledCount;
        accepted = true;
      }
      if (accepted) { ackLow = true; ackSince_ = now; }
    }
    previous_ = high;
  }
  uint8_t enabledCount = 0;
  uint32_t resetGeneration = 0;
  bool synchronized = false, ackLow = false;
 private:
  DebouncedInput input_;
  bool previous_ = true, armed_ = false, pulse_ = false;
  uint32_t lowSince_ = 0, highSince_ = 0, ackSince_ = 0;
};

class Master {
 public:
  enum State { Idle, RequestLow, WaitLow, WaitHigh, Settle, Failed };
  void begin(uint32_t now, bool ackHigh) {
    input_.begin(ackHigh, now); state = Idle; reqLow = false; completed = false;
  }
  bool start(bool reset, uint32_t now, bool ackHigh) {
    if (state != Idle || !ackHigh) return false;
    completed = false; pulseMs_ = reset ? ResetPulseMs : StepPulseMs;
    since_ = now; state = RequestLow; reqLow = true; return true;
  }
  void tick(uint32_t now, bool ackHigh) {
    const bool high = input_.update(ackHigh, now);
    switch (state) {
      case Idle: if (!high) fail(); break; // unsolicited acknowledgement
      case RequestLow:
        if (!high) { fail(); break; }
        if (age(now, since_) >= pulseMs_) {
          reqLow = false; since_ = now; state = WaitLow;
        }
        break;
      case WaitLow:
        if (!high) state = WaitHigh;
        else if (age(now, since_) > ReplyTimeoutMs) fail();
        break;
      case WaitHigh:
        if (high) { state = Settle; settledAt_ = now; }
        else if (age(now, since_) > ReplyTimeoutMs) fail();
        break;
      case Settle:
        if (!high) fail();
        else if (age(now, settledAt_) >= StableMs) { state = Idle; completed = true; }
        break;
      case Failed: break;
    }
  }
  void fail() { state = Failed; reqLow = false; completed = false; }
  State state = Idle;
  bool reqLow = false, completed = false;
 private:
  DebouncedInput input_;
  uint32_t since_ = 0, settledAt_ = 0, pulseMs_ = 0;
};
}
