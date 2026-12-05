//serial prints for diagnosting system operation
#include "diagnostic_reporter.h"

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

namespace {

const char* sourceName(uint8_t value) {
  switch (value) {
    case 1u: return "LOCAL";
    case 2u: return "BLE";
    case 3u: return "RFID";
    default: return "NONE";
  }
}

const char* modeName(uint8_t value) {
  switch (value) {
    case 1u: return "DOOR1_ONLY";
    case 2u: return "FORCE_PAIRED";
    default: return "NORMAL_PAIRED";
  }
}

const char* directionName(uint8_t value) {
  return value == 0u ? "OPEN" : "CLOSE";
}

const char* recoveryName(uint8_t value) {
  switch (value) {
    case 1u: return "REVERSE_DEAD";
    case 2u: return "OPEN_D1";
    case 3u: return "RETRY_DEAD";
    case 4u: return "RETRY_CLOSE";
    case 5u: return "BLOCKED";
    default: return "NONE";
  }
}

const char* motorName(uint8_t value) {
  switch (value) {
    case 1u: return "OPENING";
    case 2u: return "CLOSING";
    default: return "STOPPED";
  }
}

const char* endpointName(uint8_t value) {
  switch (value) {
    case 1u: return "CLOSED";
    case 2u: return "OPEN";
    default: return "MID";
  }
}

const char* forceTargetName(uint8_t value) {
  switch (value) {
    case 1u: return "CLOSE";
    case 2u: return "OPEN";
    default: return "NONE";
  }
}

}  // namespace

bool DiagnosticReporter::append(const char* format, ...) {
  if (length_ >= kBufferSize - 1u) return false;
  const size_t remaining = kBufferSize - length_;
  va_list arguments;
  va_start(arguments, format);
  const int written = vsnprintf(buffer_ + length_, remaining, format,
                                arguments);
  va_end(arguments);
  if (written < 0 || static_cast<size_t>(written) >= remaining) return false;
  length_ += static_cast<size_t>(written);
  return true;
}

bool DiagnosticReporter::enqueueEvent(const char* bytes, size_t length) {
  if (length > kEventBufferSize - eventCount_) {
    ++droppedEvents_;
    return false;
  }
  const size_t toEnd = kEventBufferSize - eventWrite_;
  const size_t first = length < toEnd ? length : toEnd;
  memcpy(eventBuffer_ + eventWrite_, bytes, first);
  if (length > first) memcpy(eventBuffer_, bytes + first, length - first);
  eventWrite_ = (eventWrite_ + length) % kEventBufferSize;
  eventCount_ += length;
  return true;
}

bool DiagnosticReporter::queueEvent(const char* format, ...) {
  char line[kEventLineSize] = {};
  va_list arguments;
  va_start(arguments, format);
  const int written = vsnprintf(line, kEventLineSize - 2u, format, arguments);
  va_end(arguments);
  if (written < 0 || static_cast<size_t>(written) >= kEventLineSize - 2u) {
    ++droppedEvents_;
    return false;
  }
  size_t length = static_cast<size_t>(written);
  line[length++] = '\r';
  line[length++] = '\n';
  return enqueueEvent(line, length);
}

bool DiagnosticReporter::queue(const DiagnosticSnapshot& snapshot) {
  if (busy()) return false;
  length_ = 0u;
  offset_ = 0u;

  bool complete = append(
      "SYS t=%lu active=%u source=%s mode=%s direction=%s recovery=%s "
      "seq_elapsed_ms=%lu seq_remaining_ms=%lu stagger_remaining_ms=%lu "
      "recovery_elapsed_ms=%lu recovery_remaining_ms=%lu "
      "dead_remaining_ms=%lu retry=%u inhibit=%u request_d1=%u "
      "events_dropped=%lu request_d2=%u state_d1=%s state_d2=%s "
      "aggregate=%s loop_max_us=%lu last_stop_reason=%s\r\n",
      static_cast<unsigned long>(snapshot.nowMs),
      static_cast<unsigned>(snapshot.sequenceActive),
      sourceName(snapshot.source), modeName(snapshot.mode),
      directionName(snapshot.direction), recoveryName(snapshot.recovery),
      static_cast<unsigned long>(snapshot.sequenceElapsedMs),
      static_cast<unsigned long>(snapshot.sequenceRemainingMs),
      static_cast<unsigned long>(snapshot.staggerRemainingMs),
      static_cast<unsigned long>(snapshot.recoveryElapsedMs),
      static_cast<unsigned long>(snapshot.recoveryRemainingMs),
      static_cast<unsigned long>(snapshot.deadTimeRemainingMs),
      static_cast<unsigned>(snapshot.retryUsed),
      static_cast<unsigned>(snapshot.inhibitCommands),
      static_cast<unsigned>(snapshot.door1Requested),
      static_cast<unsigned long>(snapshot.droppedEvents),
      static_cast<unsigned>(snapshot.door2Requested),
      motorName(snapshot.door1State), motorName(snapshot.door2State),
      motorName(snapshot.aggregateState),
      static_cast<unsigned long>(snapshot.maxLoopIntervalUs),
      snapshot.lastStopReason);

  complete = append(
      "ANGLE1 adc12=%u raw10=%u offset=%u deg10=%u valid=%u endpoint=%s\r\n",
      static_cast<unsigned>(snapshot.door1Angle.adc12),
      static_cast<unsigned>(snapshot.door1Angle.raw10),
      static_cast<unsigned>(snapshot.door1Angle.modularOffset),
      static_cast<unsigned>(snapshot.door1Angle.tenthsDegrees),
      static_cast<unsigned>(snapshot.door1Angle.valid),
      endpointName(snapshot.door1Angle.endpoint)) && complete;
  complete = append(
      "ANGLE2 adc12=%u raw10=%u offset=%u deg10=%u valid=%u endpoint=%s\r\n",
      static_cast<unsigned>(snapshot.door2Angle.adc12),
      static_cast<unsigned>(snapshot.door2Angle.raw10),
      static_cast<unsigned>(snapshot.door2Angle.modularOffset),
      static_cast<unsigned>(snapshot.door2Angle.tenthsDegrees),
      static_cast<unsigned>(snapshot.door2Angle.valid),
      endpointName(snapshot.door2Angle.endpoint)) && complete;

  complete = append(
      "CURRENT1 R_IS=%u L_IS=%u active=%u avg=%u count=%u age_ms=%lu "
      "ready=%u limit=%u trip=%u\r\n",
      static_cast<unsigned>(snapshot.door1Current.rightSense),
      static_cast<unsigned>(snapshot.door1Current.leftSense),
      static_cast<unsigned>(snapshot.door1Current.activeSense),
      static_cast<unsigned>(snapshot.door1Current.average),
      static_cast<unsigned>(snapshot.door1Current.sampleCount),
      static_cast<unsigned long>(snapshot.door1Current.windowAgeMs),
      static_cast<unsigned>(snapshot.door1Current.ready),
      static_cast<unsigned>(snapshot.door1Current.limit),
      static_cast<unsigned>(snapshot.door1Current.tripped)) && complete;
  complete = append(
      "CURRENT2 R_IS=%u L_IS=%u active=%u avg=%u count=%u age_ms=%lu "
      "ready=%u limit=%u trip=%u\r\n",
      static_cast<unsigned>(snapshot.door2Current.rightSense),
      static_cast<unsigned>(snapshot.door2Current.leftSense),
      static_cast<unsigned>(snapshot.door2Current.activeSense),
      static_cast<unsigned>(snapshot.door2Current.average),
      static_cast<unsigned>(snapshot.door2Current.sampleCount),
      static_cast<unsigned long>(snapshot.door2Current.windowAgeMs),
      static_cast<unsigned>(snapshot.door2Current.ready),
      static_cast<unsigned>(snapshot.door2Current.limit),
      static_cast<unsigned>(snapshot.door2Current.tripped)) && complete;

  complete = append(
      "ULTRASONIC latest_cm=%u valid=%u sample_age_ms=%lu avg_cm=%u "
      "count=%u window_age_ms=%lu ready=%u obstruction=%u\r\n",
      static_cast<unsigned>(snapshot.distance.latestCm),
      static_cast<unsigned>(snapshot.distance.sampleValid),
      static_cast<unsigned long>(snapshot.distance.sampleAgeMs),
      static_cast<unsigned>(snapshot.distance.averageCm),
      static_cast<unsigned>(snapshot.distance.sampleCount),
      static_cast<unsigned long>(snapshot.distance.windowAgeMs),
      static_cast<unsigned>(snapshot.distance.ready),
      static_cast<unsigned>(snapshot.distance.obstruction)) && complete;

  complete = append(
      "INPUTS open_raw=%u open_stable=%u close_raw=%u close_stable=%u "
      "vm179_raw=%u vm179_stable=%u local_rearm=%u ble_available=%u "
      "ble_connected=%u\r\n",
      static_cast<unsigned>(snapshot.openRaw),
      static_cast<unsigned>(snapshot.openStable),
      static_cast<unsigned>(snapshot.closeRaw),
      static_cast<unsigned>(snapshot.closeStable),
      static_cast<unsigned>(snapshot.vm179Raw),
      static_cast<unsigned>(snapshot.vm179Stable),
      static_cast<unsigned>(snapshot.localRearm),
      static_cast<unsigned>(snapshot.bleAvailable),
      static_cast<unsigned>(snapshot.bleConnected)) && complete;

  complete = append(
      "PASSWORD_BLE raw=%u app=%u connect_flag=%u stop=%u close=%u "
      "open=%u force_close=%u force_open=%u session=%u quiet=%u "
      "auth_rearm=%u force_target=%s force_elapsed_ms=%lu "
      "force_remaining_ms=%lu accepted=%lu rejected=%lu\r\n",
      static_cast<unsigned>(snapshot.passwordBle.rawConnected),
      static_cast<unsigned>(snapshot.passwordBle.appAuthenticated),
      static_cast<unsigned>(snapshot.passwordBle.connectFlag),
      static_cast<unsigned>(snapshot.passwordBle.stopInput),
      static_cast<unsigned>(snapshot.passwordBle.closeInput),
      static_cast<unsigned>(snapshot.passwordBle.openInput),
      static_cast<unsigned>(snapshot.passwordBle.forceCloseInput),
      static_cast<unsigned>(snapshot.passwordBle.forceOpenInput),
      static_cast<unsigned>(snapshot.passwordBle.sessionActive),
      static_cast<unsigned>(snapshot.passwordBle.waitingForQuiet),
      static_cast<unsigned>(snapshot.passwordBle.authenticationRearmed),
      forceTargetName(snapshot.passwordBle.forceTarget),
      static_cast<unsigned long>(snapshot.passwordBle.forceElapsedMs),
      static_cast<unsigned long>(snapshot.passwordBle.forceRemainingMs),
      static_cast<unsigned long>(
          snapshot.passwordBle.acceptedRemoteCommands),
      static_cast<unsigned long>(
          snapshot.passwordBle.rejectedRemoteCommands)) && complete;

  complete = append(
      "RFID_TAP pending=%u window_age_ms=%lu remaining_ms=%lu\r\n",
      static_cast<unsigned>(snapshot.rfidTap.pending),
      static_cast<unsigned long>(snapshot.rfidTap.windowAgeMs),
      static_cast<unsigned long>(snapshot.rfidTap.remainingMs)) && complete;

  if (!complete) {
    length_ = 0u;
    offset_ = 0u;
  }
  return complete;
}

void DiagnosticReporter::update() {
  if (!busy()) return;
  //const int available = Serial.availableForWrite();
  //testi
  const int available = 1;
  if (available <= 0) return;

  // Finish a partially written record before beginning another one so event
  // lines can never split a periodic snapshot.
  if (offset_ > 0u) {
    const size_t remaining = length_ - offset_;
    const size_t chunk = remaining < static_cast<size_t>(available)
        ? remaining : static_cast<size_t>(available);
    offset_ += Serial.write(
        reinterpret_cast<const uint8_t*>(buffer_ + offset_), chunk);
    if (offset_ >= length_) {
      length_ = 0u;
      offset_ = 0u;
    }
    return;
  }

  if (eventCount_ > 0u) {
    const size_t contiguous = eventCount_ < kEventBufferSize - eventRead_
        ? eventCount_ : kEventBufferSize - eventRead_;
    const size_t chunk = contiguous < static_cast<size_t>(available)
        ? contiguous : static_cast<size_t>(available);
    const size_t sent = Serial.write(
        reinterpret_cast<const uint8_t*>(eventBuffer_ + eventRead_), chunk);
    eventRead_ = (eventRead_ + sent) % kEventBufferSize;
    eventCount_ -= sent;
    return;
  }

  if (length_ > 0u) {
    const size_t chunk = length_ < static_cast<size_t>(available)
        ? length_ : static_cast<size_t>(available);
    offset_ = Serial.write(reinterpret_cast<const uint8_t*>(buffer_), chunk);
    if (offset_ >= length_) {
      length_ = 0u;
      offset_ = 0u;
    }
  }
}

bool DiagnosticReporter::busy() const {
  return eventCount_ > 0u || offset_ < length_;
}

uint32_t DiagnosticReporter::droppedEventCount() const {
  return droppedEvents_;
}
