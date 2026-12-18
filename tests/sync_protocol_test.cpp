#include <cassert>
#include <cstdio>
#include <cstdint>
#include "../libraries/Team6Sensors/src/Team6Sync.h"

struct Simulation {
  Team6Sync::Master master;
  Team6Sync::Slave slave;
  uint32_t now;
  bool ackDisconnected = false, reqDisconnected = false;
  explicit Simulation(uint32_t start = 100) : now(start) {
    slave.begin(now, true); master.begin(now, true); advance(10);
  }
  void advance(unsigned ms) {
    for (unsigned i = 0; i < ms; ++i) {
      ++now;
      slave.tick(now, reqDisconnected || !master.reqLow);
      master.tick(now, ackDisconnected || !slave.ackLow);
    }
  }
  bool command(bool reset) {
    if (!master.start(reset, now, !slave.ackLow)) return false;
    for (unsigned i = 0; i < 1100; ++i) {
      advance(1);
      if (master.state == Team6Sync::Master::Failed) return false;
      if (master.completed) { advance(5); return true; }
    }
    return false;
  }
};

int main() {
  Simulation s;
  assert(!s.command(false)); // cannot enumerate or heartbeat before RESET
  s.master.begin(s.now, true);
  assert(s.command(true));
  for (unsigned i = 1; i <= 14; ++i) {
    assert(s.command(false)); assert(s.slave.enabledCount == i);
  }
  for (unsigned i = 0; i < 20; ++i) {
    assert(s.command(false)); assert(s.slave.enabledCount == 14);
  }
  s.slave.begin(s.now, true); // Nano restarts while ESP believes all are enabled
  s.advance(10);
  assert(!s.command(false));
  s.master.begin(s.now, true);
  assert(s.command(true)); assert(s.slave.enabledCount == 0);
  assert(s.command(false)); assert(s.slave.enabledCount == 1);
  assert(s.command(true)); assert(s.slave.enabledCount == 0);

  Simulation missingAck;
  missingAck.ackDisconnected = true;
  assert(!missingAck.command(true));
  assert(!missingAck.master.reqLow);
  Simulation missingReq;
  missingReq.reqDisconnected = true;
  assert(!missingReq.command(true));
  assert(!missingReq.slave.synchronized);

  Simulation stuck;
  stuck.master.tick(stuck.now, false);
  stuck.master.tick(stuck.now + 3, false);
  assert(stuck.master.state == Team6Sync::Master::Failed);

  // Boot during a LOW request must not treat the remainder as a valid command.
  Team6Sync::Slave boot;
  boot.begin(0, false);
  for (uint32_t t = 1; t < 400; ++t) boot.tick(t, t >= 350);
  assert(!boot.synchronized && !boot.ackLow);

  // Reject out-of-band pulses; never silently advance enumeration.
  Team6Sync::Slave pulse;
  pulse.begin(0, true);
  for (uint32_t t = 1; t < 500; ++t) pulse.tick(t, !(t >= 10 && t < 310));
  assert(pulse.synchronized && pulse.enabledCount == 0);
  for (uint32_t t = 500; t < 900; ++t) pulse.tick(t, !(t >= 510 && t < 560));
  assert(pulse.enabledCount == 0); // 50ms is neither STEP nor RESET
  for (uint32_t t = 900; t < 1000; ++t) pulse.tick(t, !(t >= 910 && t < 911));
  assert(pulse.enabledCount == 0); // noise shorter than debounce

  Simulation wrap(UINT32_MAX - 100);
  assert(wrap.command(true));
  for (unsigned i = 1; i <= 14; ++i) assert(wrap.command(false));
  assert(wrap.slave.enabledCount == 14);
  // Independent polling clocks, both within the documented 5ms service target.
  Simulation jitter;
  for (unsigned command = 0; command <= 15; ++command) {
    jitter.master.completed = false;
    assert(jitter.master.start(command == 0, jitter.now, !jitter.slave.ackLow));
    bool finished = false;
    for (unsigned elapsed = 0; elapsed < 1200; ++elapsed) {
      ++jitter.now;
      if (jitter.now % 3 == 0) jitter.slave.tick(jitter.now, !jitter.master.reqLow);
      if (jitter.now % 5 == 0) jitter.master.tick(jitter.now, !jitter.slave.ackLow);
      assert(jitter.master.state != Team6Sync::Master::Failed);
      if (jitter.master.completed) { finished = true; break; }
    }
    assert(finished);
    jitter.advance(10);
  }
  assert(jitter.slave.enabledCount == 14);
  std::puts("PASS: enumeration, heartbeat, reboot/resync, disconnected lines, stuck ACK, invalid pulses, millis rollover");
  std::puts("PASS: independent 3ms slave / 5ms master polling clocks");
}
