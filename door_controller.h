//variables for controller
#ifndef DOOR_CONTROLLER_H
#define DOOR_CONTROLLER_H

#include <stdint.h>
#include "current_average.h"
#include "door_control_policy.h"

struct DoorPins {
  uint8_t rEn;
  uint8_t lEn;
  uint8_t rPwm;
  uint8_t lPwm;
  uint8_t rIs;
  uint8_t lIs;
  bool swapDirections;
};

enum class MotorState : uint8_t { STOPPED, OPENING, CLOSING };

class DoorController {
 public:
  explicit DoorController(DoorPins pins);
  void begin();
  void start(DoorDirection direction, uint32_t nowMs);
  void stop();
  // Protection is false in force mode. Trips latch until clearTrip(); the
  // coordinator consumes either trip and stops both motors together.
  void updateCurrent(uint32_t nowMs, bool protectionEnabled,
                     const DoorPosition& position);
  bool currentTripped() const;
  void clearTrip();
  MotorState state() const;
  uint16_t rightSense() const;
  uint16_t leftSense() const;
  uint16_t activeSense() const;
  uint16_t currentAverage() const;
  uint16_t currentSampleCount() const;
  uint32_t currentWindowAgeMs(uint32_t nowMs) const;
  bool currentAverageReady(uint32_t nowMs) const;
  uint16_t currentLimit(const DoorPosition& position) const;

 private:
  bool usesRightOutput() const;
  DoorDirection direction() const;

  const DoorPins pins_;
  MotorState state_ = MotorState::STOPPED;
  bool currentTripped_ = false;
  uint16_t rightSense_ = 0;
  uint16_t leftSense_ = 0;
  uint16_t activeSense_ = 0;
  CurrentRollingAverage currentAverage_;
};

#endif
