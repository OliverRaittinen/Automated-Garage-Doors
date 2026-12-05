//Variables for diagnostic reporter.
#ifndef DIAGNOSTIC_REPORTER_H
#define DIAGNOSTIC_REPORTER_H

#include <stddef.h>
#include <stdint.h>

struct AngleDiagnostic {
  uint16_t adc12;
  uint16_t raw10;
  uint16_t modularOffset;
  uint16_t tenthsDegrees;
  bool valid;
  uint8_t endpoint;
};

struct CurrentDiagnostic {
  uint16_t rightSense;
  uint16_t leftSense;
  uint16_t activeSense;
  uint16_t average;
  uint16_t sampleCount;
  uint32_t windowAgeMs;
  bool ready;
  uint16_t limit;
  bool tripped;
};

struct DistanceDiagnostic {
  uint16_t latestCm;
  bool sampleValid;
  uint32_t sampleAgeMs;
  uint16_t averageCm;
  uint8_t sampleCount;
  uint32_t windowAgeMs;
  bool ready;
  bool obstruction;
};

struct PasswordBleDiagnostic {
  bool rawConnected;
  bool appAuthenticated;
  uint8_t connectFlag;
  bool stopInput;
  bool closeInput;
  bool openInput;
  bool forceCloseInput;
  bool forceOpenInput;
  bool sessionActive;
  bool waitingForQuiet;
  bool authenticationRearmed;
  uint8_t forceTarget;
  uint32_t forceElapsedMs;
  uint32_t forceRemainingMs;
  uint32_t acceptedRemoteCommands;
  uint32_t rejectedRemoteCommands;
};

struct RfidTapDiagnostic {
  bool pending;
  uint32_t windowAgeMs;
  uint32_t remainingMs;
};

constexpr size_t kLastStopReasonSize = 96u;

struct DiagnosticSnapshot {
  uint32_t nowMs;
  bool sequenceActive;
  uint8_t source;
  uint8_t mode;
  uint8_t direction;
  uint8_t recovery;
  uint32_t sequenceElapsedMs;
  uint32_t sequenceRemainingMs;
  uint32_t staggerRemainingMs;
  uint32_t recoveryElapsedMs;
  uint32_t recoveryRemainingMs;
  uint32_t deadTimeRemainingMs;
  bool retryUsed;
  bool inhibitCommands;
  uint32_t droppedEvents;
  bool door1Requested;
  bool door2Requested;
  uint8_t door1State;
  uint8_t door2State;
  uint8_t aggregateState;
  AngleDiagnostic door1Angle;
  AngleDiagnostic door2Angle;
  CurrentDiagnostic door1Current;
  CurrentDiagnostic door2Current;
  DistanceDiagnostic distance;
  bool openRaw;
  bool openStable;
  bool closeRaw;
  bool closeStable;
  bool vm179Raw;
  bool vm179Stable;
  bool localRearm;
  bool bleAvailable;
  bool bleConnected;
  PasswordBleDiagnostic passwordBle;
  RfidTapDiagnostic rfidTap;
  uint32_t maxLoopIntervalUs;
  char lastStopReason[kLastStopReasonSize];
};

class DiagnosticReporter {
 public:
  bool queue(const DiagnosticSnapshot& snapshot);
  bool queueEvent(const char* format, ...);
  void update();
  bool busy() const;
  uint32_t droppedEventCount() const;

 private:
  bool append(const char* format, ...);
  bool enqueueEvent(const char* bytes, size_t length);

  static constexpr size_t kBufferSize = 4096u;
  static constexpr size_t kEventBufferSize = 2048u;
  static constexpr size_t kEventLineSize = 256u;
  char buffer_[kBufferSize] = {};
  size_t length_ = 0u;
  size_t offset_ = 0u;
  char eventBuffer_[kEventBufferSize] = {};
  size_t eventRead_ = 0u;
  size_t eventWrite_ = 0u;
  size_t eventCount_ = 0u;
  uint32_t droppedEvents_ = 0u;
};

#endif
