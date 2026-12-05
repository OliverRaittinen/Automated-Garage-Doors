//ultrasonic safety sensor for obstruction detection. Stores its function and variables.
#ifndef HC_SR04_READER_H
#define HC_SR04_READER_H

#include <stdint.h>
#include "door_control_policy.h"

constexpr uint32_t kHcSr04TriggerLowUs = 2u;
constexpr uint32_t kHcSr04TriggerPulseUs = 10u;
// Bound the entire echo wait, including rise and fall, to 30 ms.
constexpr uint32_t kHcSr04EchoTimeoutUs = 30000u;
// Allow echoes to settle between measurements; invalidate after missed cycles.
constexpr uint32_t kHcSr04MeasurementIntervalUs = 60000u;
constexpr uint32_t kHcSr04StaleAfterMs = 250u;
constexpr uint32_t kHcSr04MicrosecondsPerCm = 58u;
constexpr uint16_t kHcSr04MinCm = 2u;
constexpr uint16_t kHcSr04MaxCm = 400u;

struct DistanceSample {
  bool valid;
  uint16_t centimeters;
  uint32_t measuredAtMs;
};

constexpr uint32_t kDistanceAverageWindowMs = 1000u;
constexpr uint16_t kDistanceAverageStopCm = 120u;
constexpr uint8_t kDistanceAverageCapacity = 20u;
constexpr uint8_t kDistanceAverageMinimumSamples = 10u;

constexpr bool hcSr04EchoTimedOut(uint32_t nowUs, uint32_t startedAtUs) {
  return elapsedAtLeast(nowUs, startedAtUs, kHcSr04EchoTimeoutUs);
}

constexpr DistanceSample freshDistanceSample(DistanceSample sample,
                                            uint32_t nowMs) {
  return {sample.valid && !elapsedAtLeast(nowMs, sample.measuredAtMs,
                                         kHcSr04StaleAfterMs),
          sample.centimeters, sample.measuredAtMs};
}

constexpr DistanceSample distanceSampleFromEcho(uint32_t pulseUs,
                                               uint32_t nowMs) {
  const uint32_t cm = pulseUs / kHcSr04MicrosecondsPerCm;
  const bool valid = cm >= kHcSr04MinCm && cm <= kHcSr04MaxCm;
  return {valid, valid ? static_cast<uint16_t>(cm) : uint16_t{0}, nowMs};
}

// Rolling window of unique, valid HC-SR04 measurements. At the reader's
// 60 ms measurement interval, a healthy one-second window contains 16-17
// samples; requiring ten prevents a sparse or repeated sample from stopping.
class DistanceRollingAverage {
 public:
  constexpr void reset() {
    sum_ = 0;
    windowStartedAtMs_ = 0;
    lastMeasuredAtMs_ = 0;
    head_ = 0;
    count_ = 0;
    windowStarted_ = false;
    haveLastMeasurement_ = false;
  }

  constexpr void update(DistanceSample sample, uint32_t nowMs) {
    expireOldSamples(nowMs);
    if (!sample.valid) return;
    if (haveLastMeasurement_ && sample.measuredAtMs == lastMeasuredAtMs_) return;
    haveLastMeasurement_ = true;
    lastMeasuredAtMs_ = sample.measuredAtMs;

    if (count_ == kDistanceAverageCapacity) removeOldest();
    if (!windowStarted_) {
      windowStarted_ = true;
      windowStartedAtMs_ = nowMs;
    }
    const uint8_t index = static_cast<uint8_t>(
        (head_ + count_) % kDistanceAverageCapacity);
    centimeters_[index] = sample.centimeters;
    measuredAtMs_[index] = sample.measuredAtMs;
    sum_ += sample.centimeters;
    ++count_;
  }

  constexpr bool ready(uint32_t nowMs) const {
    return windowStarted_ && count_ >= kDistanceAverageMinimumSamples &&
        elapsedAtLeast(nowMs, windowStartedAtMs_, kDistanceAverageWindowMs);
  }

  constexpr uint16_t averageCm() const {
    return count_ == 0 ? 0u : static_cast<uint16_t>(sum_ / count_);
  }

  constexpr uint8_t sampleCount() const { return count_; }

  constexpr bool windowStarted() const { return windowStarted_; }

  constexpr uint32_t windowAgeMs(uint32_t nowMs) const {
    return windowStarted_
        ? static_cast<uint32_t>(nowMs - windowStartedAtMs_) : 0u;
  }

  constexpr bool shouldStop(DoorDirection direction, uint32_t nowMs) const {
    return direction == DoorDirection::Closing && ready(nowMs) &&
        sum_ < static_cast<uint32_t>(kDistanceAverageStopCm) * count_;
  }

 private:
  constexpr void removeOldest() {
    if (count_ == 0) return;
    sum_ -= centimeters_[head_];
    head_ = static_cast<uint8_t>((head_ + 1u) % kDistanceAverageCapacity);
    --count_;
    if (count_ == 0) windowStarted_ = false;
  }

  constexpr void expireOldSamples(uint32_t nowMs) {
    while (count_ > 0 &&
           elapsedAtLeast(nowMs, measuredAtMs_[head_],
                          kDistanceAverageWindowMs)) {
      removeOldest();
    }
  }

  uint16_t centimeters_[kDistanceAverageCapacity] = {};
  uint32_t measuredAtMs_[kDistanceAverageCapacity] = {};
  uint32_t sum_ = 0;
  uint32_t windowStartedAtMs_ = 0;
  uint32_t lastMeasuredAtMs_ = 0;
  uint8_t head_ = 0;
  uint8_t count_ = 0;
  bool windowStarted_ = false;
  bool haveLastMeasurement_ = false;
};

struct HcSr04EchoPulse {
  bool ready;
  uint32_t widthUs;
  uint32_t fellAtUs;
  uint32_t measuredAtMs;
};

// Captured edge times remain usable when BLE delays the next loop pass.
class HcSr04Measurement {
 public:
  constexpr void begin(uint32_t nowUs) {
    triggeredAtUs_ = nowUs - kHcSr04MeasurementIntervalUs;
    waitingForEcho_ = false;
    sample_ = {false, 0, 0};
  }

  constexpr bool measurementDue(uint32_t nowUs) const {
    return !waitingForEcho_ && elapsedAtLeast(
        nowUs, triggeredAtUs_, kHcSr04MeasurementIntervalUs);
  }

  constexpr void triggered(uint32_t nowUs) {
    triggeredAtUs_ = nowUs;
    waitingForEcho_ = true;
  }

  constexpr void update(uint32_t nowUs, uint32_t nowMs,
                        HcSr04EchoPulse pulse) {
    if (!waitingForEcho_) return;
    if (pulse.ready) {
      const uint32_t elapsedUs = pulse.fellAtUs - triggeredAtUs_;
      sample_ = elapsedUs < kHcSr04EchoTimeoutUs && pulse.widthUs <= elapsedUs
          ? distanceSampleFromEcho(pulse.widthUs, pulse.measuredAtMs)
          : DistanceSample{false, 0, pulse.measuredAtMs};
      waitingForEcho_ = false;
    } else if (hcSr04EchoTimedOut(nowUs, triggeredAtUs_)) {
      sample_ = {false, 0, nowMs};
      waitingForEcho_ = false;
    }
  }

  constexpr bool echoTimedOut(uint32_t nowUs) const {
    return waitingForEcho_ && hcSr04EchoTimedOut(nowUs, triggeredAtUs_);
  }

  constexpr bool waitingForEcho() const { return waitingForEcho_; }

  constexpr DistanceSample latest(uint32_t nowMs) const {
    return freshDistanceSample(sample_, nowMs);
  }

 private:
  uint32_t triggeredAtUs_ = 0;
  bool waitingForEcho_ = false;
  DistanceSample sample_ = {false, 0, 0};
};

class HcSr04Reader {
 public:
  HcSr04Reader(uint8_t triggerPin, uint8_t echoPin);
  void begin();
  // Call from loop(). Only the short trigger pulse waits here. The interrupt
  // captures ECHO while BLE or other loop work runs.
  void update(uint32_t nowUs, uint32_t nowMs);
  DistanceSample latest(uint32_t nowMs) const;

 private:
  static void captureEcho(void* context);
  const uint8_t triggerPin_;
  const uint8_t echoPin_;
  HcSr04Measurement measurement_;
  volatile bool captureArmed_ = false;
  volatile bool sawRise_ = false;
  volatile bool echoReady_ = false;
  volatile uint32_t riseUs_ = 0;
  volatile uint32_t widthUs_ = 0;
  volatile uint32_t fellAtUs_ = 0;
  volatile uint32_t measuredAtMs_ = 0;
};

#endif
