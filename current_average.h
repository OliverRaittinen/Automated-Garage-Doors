//measuring the current output of the motors to stop them when current limit is exceeded. Different current limits for opening and closing, also for different door closing sectors.
#ifndef CURRENT_AVERAGE_H
#define CURRENT_AVERAGE_H

#include <stdint.h>

#include "door_control_policy.h"
#include "door_position.h"

constexpr uint32_t kCurrentSampleIntervalMs = 10u;
constexpr uint16_t kCurrentSampleCount = 100u;
constexpr uint32_t kCurrentWindowMs = 1000u;
constexpr uint16_t kOpeningCurrentLimit = 2000u;
constexpr uint16_t kClosingCurrentLimit = 3300u;
constexpr uint16_t kHighAngleClosingCurrentLimit = 4000u;
constexpr uint16_t kHighAngleClosingMinTenthsDegrees = 600u;

class CurrentRollingAverage {
 public:
  constexpr void reset(uint32_t nowMs) {
    sum_ = 0u;
    startedAtMs_ = nowMs;
    lastSampleAtMs_ = nowMs;
    index_ = 0u;
    count_ = 0u;
    started_ = true;
  }

  constexpr void update(uint32_t nowMs, uint16_t sample) {
    if (!started_) {
      reset(nowMs);
      return;
    }
    if (!elapsedAtLeast(nowMs, lastSampleAtMs_, kCurrentSampleIntervalMs)) {
      return;
    }
    lastSampleAtMs_ = nowMs;
    if (count_ == kCurrentSampleCount) {
      sum_ -= samples_[index_];
    } else {
      ++count_;
    }
    samples_[index_] = sample;
    sum_ += sample;
    index_ = static_cast<uint16_t>((index_ + 1u) % kCurrentSampleCount);
  }

  constexpr bool ready(uint32_t nowMs) const {
    return started_ && count_ == kCurrentSampleCount &&
        elapsedAtLeast(nowMs, startedAtMs_, kCurrentWindowMs);
  }

  constexpr uint16_t average() const {
    return count_ == 0u ? 0u : static_cast<uint16_t>(sum_ / count_);
  }

  constexpr uint16_t sampleCount() const { return count_; }
  constexpr uint32_t sum() const { return sum_; }

  constexpr uint32_t windowAgeMs(uint32_t nowMs) const {
    return started_ ? static_cast<uint32_t>(nowMs - startedAtMs_) : 0u;
  }

 private:
  uint16_t samples_[kCurrentSampleCount] = {};
  uint32_t sum_ = 0u;
  uint32_t startedAtMs_ = 0u;
  uint32_t lastSampleAtMs_ = 0u;
  uint16_t index_ = 0u;
  uint16_t count_ = 0u;
  bool started_ = false;
};

constexpr uint16_t currentLimitForMotion(DoorDirection direction,
                                         const DoorPosition& position) {
  if (direction == DoorDirection::Opening) {
    return kOpeningCurrentLimit;
  }
  return position.valid &&
      position.tenthsDegrees > kHighAngleClosingMinTenthsDegrees
      ? kHighAngleClosingCurrentLimit : kClosingCurrentLimit;
}

constexpr bool currentAverageTrips(const CurrentRollingAverage& average,
                                   uint32_t nowMs,
                                   DoorDirection direction,
                                   bool protectionEnabled,
                                   const DoorPosition& position = {}) {
  return protectionEnabled && average.ready(nowMs) &&
      average.sum() > static_cast<uint32_t>(currentLimitForMotion(direction, position)) *
          average.sampleCount();
}

constexpr bool currentUsesRightSense(DoorDirection direction,
                                     bool swapDirections) {
  return (direction == DoorDirection::Opening) ^ swapDirections;
}

#endif
