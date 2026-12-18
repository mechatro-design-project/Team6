#pragma once

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "logic.h"

inline void printIfWritable(const char* line) {
  const size_t length = strlen(line);
  if (Serial.availableForWrite() >= static_cast<int>(length)) {
    Serial.write(reinterpret_cast<const uint8_t*>(line), length);
  }
}

inline void printStatus(const char* stopReason) {
  char line[128];
  snprintf(line, sizeof(line), "%s safe=%d brake_ready=%d loop=%ums %s\n",
           modeName(robotMode), Team6::allEdgesSafe(), motors.isReady(),
           unsigned(loopPeriodMs), stopReason);
  printIfWritable(line);
}

inline void setThreshold(const char* command) {
  char* end;
  const long value = strtol(command + 1, &end, 10);
  const bool escape = command[0] == 'e';
  if (end == command + 1 || *end != '\0' ||
      value < (escape ? 100 : 200) || value > (escape ? 1900 : 2000)) {
    printIfWritable("e: 100-1900 mm / a: 200-2000 mm\n");
    return;
  }
  (escape ? escapeDistanceMm : approachDistanceMm) = static_cast<uint16_t>(value);
  printIfWritable("Threshold updated\n");
}

// Per-loop input budget keeps a busy serial port from delaying safety checks.
inline bool readSerialStop(const char* stopReason) {
  static char command[8];
  static size_t length = 0;

  for (uint8_t budget = 0; budget < 8 && Serial.available(); ++budget) {
    const char c = static_cast<char>(Serial.read());
    if (c == 'x') {
      length = 0;
      return true;
    }
    if (c == '\r' || c == '\n') {
      if (length > 0 && length < sizeof(command)) {
        command[length] = '\0';
        if (command[0] == 'e' || command[0] == 'a') setThreshold(command);
      }
      length = 0;
    } else if (length == 0 && c == 'p') {
      printStatus(stopReason);
    } else if (length == 0 && (c == 'h' || c == '?')) {
      printIfWritable("p status | e<mm>/a<mm> threshold | x stop; reset to restart\n");
    } else if (length < sizeof(command)) {
      command[length++] = c;
    }
  }
  return false;
}
