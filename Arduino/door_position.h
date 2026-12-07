//Door position measuring with the AS5600 magnetic angle sensors. Contains its functions and variables
#ifndef DOOR_POSITION_H
#define DOOR_POSITION_H

#include <stdint.h>

enum class EndpointState : uint8_t { MID, CLOSED, OPEN };
enum class AngleDirection : uint8_t { INVALID, INCREASING, DECREASING };

struct AngleCalibration {
  uint16_t closedRaw10;
  uint16_t openRaw10;
  uint16_t fullTravelTenthsDegrees;
};

struct DoorPosition {
  uint16_t adc12;
  uint16_t raw10;
  uint16_t modularOffset;
  uint16_t tenthsDegrees;
  bool valid;
  EndpointState endpoint;
};
//1,810u,88u,980u
//2,853u,591u,930u
constexpr AngleCalibration kDoor1AngleCalibration{795u, 86u, 980u};
constexpr AngleCalibration kDoor2AngleCalibration{852u, 597u, 940u};
constexpr uint16_t kAngleAdcCounts = 1024u;
constexpr uint16_t kEndpointEnterTenthsDegrees = 70u;
constexpr uint16_t kEndpointExitTenthsDegrees = 70u;

constexpr uint16_t angleAdc12ToRaw10(uint16_t adc12) {
  return static_cast<uint16_t>((adc12 > 4095u ? 4095u : adc12) >> 2u);
}

constexpr uint16_t angleModularOffset(uint16_t raw10,
                                      uint16_t originRaw10) {
  return static_cast<uint16_t>(
      (static_cast<uint32_t>(raw10) + kAngleAdcCounts - originRaw10) %
      kAngleAdcCounts);
}

constexpr uint16_t angleCircularDistance(uint16_t first, uint16_t second) {
  const uint16_t direct = first > second ? first - second : second - first;
  const uint16_t wrapped = static_cast<uint16_t>(kAngleAdcCounts - direct);
  return direct < wrapped ? direct : wrapped;
}

constexpr AngleDirection angleOpeningDirection(AngleCalibration calibration) {
  if (calibration.closedRaw10 >= kAngleAdcCounts ||
      calibration.openRaw10 >= kAngleAdcCounts ||
      calibration.fullTravelTenthsDegrees == 0u) {
    return AngleDirection::INVALID;
  }

  const uint16_t increasingSpan = angleModularOffset(
      calibration.openRaw10, calibration.closedRaw10);
  if (increasingSpan == 0u || increasingSpan * 2u == kAngleAdcCounts) {
    return AngleDirection::INVALID;
  }
  return increasingSpan < kAngleAdcCounts / 2u
      ? AngleDirection::INCREASING
      : AngleDirection::DECREASING;
}

constexpr uint16_t angleOpeningSpan(AngleCalibration calibration) {
  const AngleDirection direction = angleOpeningDirection(calibration);
  if (direction == AngleDirection::INCREASING) {
    return angleModularOffset(calibration.openRaw10,
                              calibration.closedRaw10);
  }
  if (direction == AngleDirection::DECREASING) {
    return angleModularOffset(calibration.closedRaw10,
                              calibration.openRaw10);
  }
  return 0u;
}

constexpr uint16_t angleDirectedOffset(uint16_t raw10,
                                       AngleCalibration calibration) {
  const AngleDirection direction = angleOpeningDirection(calibration);
  if (direction == AngleDirection::INCREASING) {
    return angleModularOffset(raw10, calibration.closedRaw10);
  }
  if (direction == AngleDirection::DECREASING) {
    return angleModularOffset(calibration.closedRaw10, raw10);
  }
  return 0u;
}

constexpr bool angleWithinEndpointBand(
    uint16_t raw10, uint16_t endpointRaw10, AngleCalibration calibration,
    uint16_t thresholdTenthsDegrees) {
  const uint16_t openingSpan = angleOpeningSpan(calibration);
  if (openingSpan == 0u || raw10 >= kAngleAdcCounts ||
      endpointRaw10 >= kAngleAdcCounts) {
    return false;
  }
  return static_cast<uint32_t>(
             angleCircularDistance(raw10, endpointRaw10)) *
          calibration.fullTravelTenthsDegrees <=
      static_cast<uint32_t>(openingSpan) * thresholdTenthsDegrees;
}

constexpr DoorPosition interpretDoorPosition(
    uint16_t adc12, AngleCalibration calibration, EndpointState previous) {
  const uint16_t raw10 = angleAdc12ToRaw10(adc12);
  const uint16_t openingSpan = angleOpeningSpan(calibration);
  const uint16_t offset = angleDirectedOffset(raw10, calibration);
  if (openingSpan == 0u) {
    return {adc12, raw10, 0u, 0u, false, EndpointState::MID};
  }

  const bool onTravelArc = offset <= openingSpan;
  const bool nearClosedExit = angleWithinEndpointBand(
      raw10, calibration.closedRaw10, calibration,
      kEndpointExitTenthsDegrees);
  const bool nearOpenExit = angleWithinEndpointBand(
      raw10, calibration.openRaw10, calibration,
      kEndpointExitTenthsDegrees);
  const bool valid = onTravelArc || nearClosedExit || nearOpenExit;

  uint16_t tenthsDegrees = 0u;
  if (onTravelArc) {
    tenthsDegrees = static_cast<uint16_t>(
        static_cast<uint32_t>(offset) *
        calibration.fullTravelTenthsDegrees / openingSpan);
  } else if (angleCircularDistance(raw10, calibration.openRaw10) <
             angleCircularDistance(raw10, calibration.closedRaw10)) {
    tenthsDegrees = calibration.fullTravelTenthsDegrees;
  }

  if (!valid) {
    return {adc12, raw10, offset, tenthsDegrees, false,
            EndpointState::MID};
  }

  EndpointState endpoint = EndpointState::MID;
  if (previous == EndpointState::CLOSED && nearClosedExit) {
    endpoint = EndpointState::CLOSED;
  } else if (previous == EndpointState::OPEN && nearOpenExit) {
    endpoint = EndpointState::OPEN;
  } else if (angleWithinEndpointBand(
                 raw10, calibration.closedRaw10, calibration,
                 kEndpointEnterTenthsDegrees)) {
    endpoint = EndpointState::CLOSED;
  } else if (angleWithinEndpointBand(
                 raw10, calibration.openRaw10, calibration,
                 kEndpointEnterTenthsDegrees)) {
    endpoint = EndpointState::OPEN;
  }

  return {adc12, raw10, offset, tenthsDegrees, true, endpoint};
}

#endif
