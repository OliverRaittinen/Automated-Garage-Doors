//variables and function for door control
#ifndef DOOR_CONTROL_POLICY_H
#define DOOR_CONTROL_POLICY_H

#include <stdint.h>
#include "door_position.h"

enum class BleCommand : uint8_t {
  Stop,
  NormalPairedOpen,
  NormalPairedClose,
  Door1Open,
  Door1Close,
  ForcePairedOpen,
  ForcePairedClose,
  Unknown
};

enum class DoorMode : uint8_t {
  NormalPaired,
  Door1Only,
  ForcePaired
};

enum class DoorDirection : uint8_t {
  Opening,
  Closing
};

enum class CommandSource : uint8_t {
  None,
  Local,
  Ble,
  Rfid
};

struct MotorRequest {
  bool door1;
  bool door2;
  bool sequenceComplete;
};

enum class ClosingRecoveryPhase : uint8_t {
  NONE,
  REVERSE_DEAD_TIME,
  OPENING_DOOR1,
  RETRY_DEAD_TIME,
  RETRY_CLOSING,
  BLOCKED
};

struct RecoveryMotorRequest {
  MotorRequest motors;
  DoorDirection direction;
  ClosingRecoveryPhase phase;
};

constexpr uint32_t kDoorStaggerMs = 2500u;
constexpr uint32_t kPairedSequenceMs = 34500u;
constexpr uint32_t kDoor1OnlySequenceMs = 32000u;
constexpr uint32_t kDirectionDeadTimeMs = 300u;
constexpr uint32_t kRecoveryOpenDoor1Ms = 1000u;

constexpr BleCommand decodeBleCommand(uint8_t value) {
  switch (value) {
    case 0x00: return BleCommand::Stop;
    case 0x01: return BleCommand::NormalPairedOpen;
    case 0x02: return BleCommand::NormalPairedClose;
    case 0x03: return BleCommand::Door1Open;
    case 0x04: return BleCommand::Door1Close;
    case 0x05: return BleCommand::ForcePairedOpen;
    case 0x06: return BleCommand::ForcePairedClose;
    default: return BleCommand::Unknown;
  }
}

constexpr bool vm179ClosureEvent(bool wasStableClosed,
                                 bool isStableClosed) {
  return !wasStableClosed && isStableClosed;
}

constexpr bool shouldUseInitialStagger(DoorDirection direction,
                                       EndpointState door1,
                                       EndpointState door2) {
  const EndpointState departure = direction == DoorDirection::Opening
      ? EndpointState::CLOSED : EndpointState::OPEN;
  return door1 == departure && door2 == departure;
}

constexpr DoorMode rfidModeForPosition(EndpointState door1,
                                        EndpointState door2) {
  return door1 != EndpointState::CLOSED && door2 == EndpointState::CLOSED
      ? DoorMode::Door1Only : DoorMode::NormalPaired;
}

constexpr DoorDirection rfidDirectionForPosition(EndpointState door1,
                                                  EndpointState door2) {
  return rfidModeForPosition(door1, door2) == DoorMode::Door1Only ||
      (door1 == EndpointState::OPEN && door2 == EndpointState::OPEN)
      ? DoorDirection::Closing : DoorDirection::Opening;
}

constexpr MotorRequest requestedMotors(DoorMode mode, DoorDirection direction,
                                       uint32_t elapsedMs,
                                       bool useInitialStagger) {
  if (mode == DoorMode::Door1Only) {
    const bool complete = elapsedMs >= kDoor1OnlySequenceMs;
    return { !complete, false, complete };
  }

  const bool complete = mode == DoorMode::NormalPaired &&
      elapsedMs >= kPairedSequenceMs;
  if (complete) return { false, false, true };

  const bool stagger = mode == DoorMode::ForcePaired || useInitialStagger;
  const bool followerStarted = !stagger || elapsedMs >= kDoorStaggerMs;
  const bool door1Leads = direction == DoorDirection::Opening;
  return { door1Leads || followerStarted,
           !door1Leads || followerStarted,
           false };
}

constexpr ClosingRecoveryPhase recoveryPhaseForObstruction(bool retryUsed) {
  return retryUsed ? ClosingRecoveryPhase::BLOCKED
                   : ClosingRecoveryPhase::REVERSE_DEAD_TIME;
}

constexpr RecoveryMotorRequest requestedClosingRecovery(DoorMode originalMode,
                                                         ClosingRecoveryPhase phase,
                                                         uint32_t phaseElapsedMs) {
  if (originalMode == DoorMode::ForcePaired) {
    return {{false, false, false}, DoorDirection::Closing,
            ClosingRecoveryPhase::BLOCKED};
  }
  if (phase == ClosingRecoveryPhase::REVERSE_DEAD_TIME) {
    return phaseElapsedMs < kDirectionDeadTimeMs
        ? RecoveryMotorRequest{{false, false, false}, DoorDirection::Opening,
                               ClosingRecoveryPhase::REVERSE_DEAD_TIME}
        : RecoveryMotorRequest{{true, false, false}, DoorDirection::Opening,
                               ClosingRecoveryPhase::OPENING_DOOR1};
  }
  if (phase == ClosingRecoveryPhase::OPENING_DOOR1) {
    return phaseElapsedMs < kRecoveryOpenDoor1Ms
        ? RecoveryMotorRequest{{true, false, false}, DoorDirection::Opening,
                               ClosingRecoveryPhase::OPENING_DOOR1}
        : RecoveryMotorRequest{{false, false, false}, DoorDirection::Closing,
                               ClosingRecoveryPhase::RETRY_DEAD_TIME};
  }
  if (phase == ClosingRecoveryPhase::RETRY_DEAD_TIME) {
    return phaseElapsedMs < kDirectionDeadTimeMs
        ? RecoveryMotorRequest{{false, false, false}, DoorDirection::Closing,
                               ClosingRecoveryPhase::RETRY_DEAD_TIME}
        : RecoveryMotorRequest{
              {true, originalMode == DoorMode::NormalPaired, false},
              DoorDirection::Closing, ClosingRecoveryPhase::RETRY_CLOSING};
  }
  if (phase == ClosingRecoveryPhase::RETRY_CLOSING) {
    return {{true, originalMode == DoorMode::NormalPaired, false},
            DoorDirection::Closing, ClosingRecoveryPhase::RETRY_CLOSING};
  }
  return {{false, false, false}, DoorDirection::Closing,
          ClosingRecoveryPhase::BLOCKED};
}

constexpr bool distanceMayStop(DoorMode mode, DoorDirection actualDirection,
                               ClosingRecoveryPhase phase) {
  return mode != DoorMode::ForcePaired &&
      actualDirection == DoorDirection::Closing &&
      (phase == ClosingRecoveryPhase::NONE ||
       phase == ClosingRecoveryPhase::RETRY_CLOSING);
}

constexpr MotorRequest requestedMotors(DoorMode mode, DoorDirection direction,
                                       uint32_t elapsedMs,
                                       bool useInitialStagger,
                                       bool sequenceCancelled) {
  return sequenceCancelled
      ? MotorRequest{ false, false, true }
      : requestedMotors(mode, direction, elapsedMs, useInitialStagger);
}

constexpr bool shouldStopForCurrent(DoorMode mode, bool door1Trip,
                                    bool door2Trip) {
  return mode != DoorMode::ForcePaired && (door1Trip || door2Trip);
}

constexpr bool sequenceCancelledAfterCurrentTrip(DoorMode mode,
                                                 bool alreadyCancelled,
                                                 bool door1Trip,
                                                 bool door2Trip) {
  return alreadyCancelled ||
         shouldStopForCurrent(mode, door1Trip, door2Trip);
}

constexpr bool shouldStopForBleDisconnect(CommandSource source,
                                          bool bleConnected) {
  return source == CommandSource::Ble && !bleConnected;
}

constexpr bool canStartRemoteCommand(bool localButtonHeld,
                                     bool localRearmRequired,
                                     bool movementActive) {
  return !localButtonHeld && !localRearmRequired && !movementActive;
}

constexpr bool canStartLocalCommand(bool localRearmRequired,
                                    bool buttonRequestReady) {
  return !localRearmRequired && buttonRequestReady;
}

// Re-evaluate live state after an operation that can deliver BLE callbacks.
// Use the original request source: stopping clears the active command owner.
constexpr bool canCommitRemoteCommand(CommandSource requestSource,
                                     bool bleConnected, bool inhibited,
                                     bool localButtonHeld,
                                     bool localRearmRequired) {
  return (requestSource == CommandSource::Ble ||
          requestSource == CommandSource::Rfid) &&
      !shouldStopForBleDisconnect(requestSource, bleConnected) &&
      !inhibited && canStartRemoteCommand(localButtonHeld, localRearmRequired, false);
}

constexpr bool elapsedAtLeast(uint32_t now, uint32_t startedAt,
                              uint32_t duration) {
  return static_cast<uint32_t>(now - startedAt) >= duration;
}

constexpr uint32_t kLocalButtonChordWindowMs = 200u;

struct LocalButtonInputs {
  bool openRaw;
  bool closeRaw;
  bool openStable;
  bool closeStable;
  uint32_t openStateAgeMs;
  uint32_t closeStateAgeMs;
};

struct LocalButtonRequest {
  bool ready;
  DoorMode mode;
  DoorDirection direction;
};

constexpr LocalButtonRequest requestedLocalButtons(LocalButtonInputs inputs,
                                                    uint32_t debounceMs) {
  const bool openHeld = inputs.openRaw && inputs.openStable;
  const bool closeHeld = inputs.closeRaw && inputs.closeStable;
  if (openHeld && closeHeld) {
    return {true, DoorMode::Door1Only, DoorDirection::Opening};
  }
  // Wait for a possible second button, including its debounce period.
  if (openHeld && !inputs.closeRaw && !inputs.closeStable &&
      inputs.closeStateAgeMs >= debounceMs &&
      inputs.openStateAgeMs >= kLocalButtonChordWindowMs) {
    return {true, DoorMode::NormalPaired, DoorDirection::Opening};
  }
  if (closeHeld && !inputs.openRaw && !inputs.openStable &&
      inputs.openStateAgeMs >= debounceMs &&
      inputs.closeStateAgeMs >= kLocalButtonChordWindowMs) {
    return {true, DoorMode::NormalPaired, DoorDirection::Closing};
  }
  return {false, DoorMode::NormalPaired, DoorDirection::Opening};
}

constexpr bool localMotionButtonsHeld(DoorMode mode, DoorDirection direction,
                                      bool openRaw, bool closeRaw) {
  if (mode == DoorMode::Door1Only) return openRaw && closeRaw;
  return direction == DoorDirection::Opening ? openRaw : closeRaw;
}

#endif
