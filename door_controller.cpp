//controls the actuators
#include "door_controller.h"

#include <Arduino.h>

namespace {
constexpr uint8_t kMotorPwm = 255;
}

DoorController::DoorController(DoorPins pins) : pins_(pins) {}

void DoorController::begin() {
  pinMode(pins_.rEn, OUTPUT);
  pinMode(pins_.lEn, OUTPUT);
  pinMode(pins_.rPwm, OUTPUT);
  pinMode(pins_.lPwm, OUTPUT);
  pinMode(pins_.rIs, INPUT);
  pinMode(pins_.lIs, INPUT);
  stop();
  clearTrip();
}

bool DoorController::usesRightOutput() const {
  return (state_ == MotorState::OPENING) ^ pins_.swapDirections;
}

DoorDirection DoorController::direction() const {
  return state_ == MotorState::OPENING
      ? DoorDirection::Opening : DoorDirection::Closing;
}

void DoorController::start(DoorDirection direction, uint32_t nowMs) {
  const MotorState requested = direction == DoorDirection::Opening
      ? MotorState::OPENING : MotorState::CLOSING;
  // Repeated coordinator requests must not restart grace or averaging.
  if (state_ == requested) return;

  // Remove PWM from both directions before enabling or reversing the driver.
  analogWrite(pins_.rPwm, 0);
  analogWrite(pins_.lPwm, 0);
  state_ = requested;
  currentAverage_.reset(nowMs);
  activeSense_ = 0u;
  digitalWrite(pins_.rEn, HIGH);
  digitalWrite(pins_.lEn, HIGH);
  analogWrite(usesRightOutput() ? pins_.rPwm : pins_.lPwm, kMotorPwm);
}

void DoorController::stop() {
  analogWrite(pins_.rPwm, 0);
  analogWrite(pins_.lPwm, 0);
  digitalWrite(pins_.rEn, LOW);
  digitalWrite(pins_.lEn, LOW);
  state_ = MotorState::STOPPED;
  activeSense_ = 0u;
}

void DoorController::updateCurrent(uint32_t nowMs, bool protectionEnabled,
                                   const DoorPosition& position) {
  rightSense_ = analogRead(pins_.rIs);
  leftSense_ = analogRead(pins_.lIs);
  if (state_ == MotorState::STOPPED) {
    activeSense_ = 0u;
    return;
  }
  activeSense_ = currentUsesRightSense(direction(), pins_.swapDirections)
      ? rightSense_ : leftSense_;
  currentAverage_.update(nowMs, activeSense_);
  currentTripped_ = currentTripped_ || currentAverageTrips(
      currentAverage_, nowMs, direction(), protectionEnabled, position);
}

bool DoorController::currentTripped() const { return currentTripped_; }
void DoorController::clearTrip() { currentTripped_ = false; }
MotorState DoorController::state() const { return state_; }
uint16_t DoorController::rightSense() const { return rightSense_; }
uint16_t DoorController::leftSense() const { return leftSense_; }
uint16_t DoorController::activeSense() const { return activeSense_; }
uint16_t DoorController::currentAverage() const {
  return currentAverage_.average();
}
uint16_t DoorController::currentSampleCount() const {
  return currentAverage_.sampleCount();
}
uint32_t DoorController::currentWindowAgeMs(uint32_t nowMs) const {
  return currentAverage_.windowAgeMs(nowMs);
}
bool DoorController::currentAverageReady(uint32_t nowMs) const {
  return currentAverage_.ready(nowMs);
}
uint16_t DoorController::currentLimit(const DoorPosition& position) const {
  return state_ == MotorState::STOPPED
      ? 0u : currentLimitForMotion(direction(), position);
}
