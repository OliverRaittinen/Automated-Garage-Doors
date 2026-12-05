// Uno R4 dual-door control with password-gated RemoteXY BLE commands.
//libraries
#include <Arduino.h>
#include <ArduinoBLE.h>
#include <string.h>
#include <RemoteXY.h>

//Headers
#include "diagnostic_reporter.h"
#include "door_control_policy.h"
#include "door_controller.h"
#include "door_position.h"
#include "hc_sr04_reader.h"
#include "password_remote_transport_boundary.h"
#include "password_remote_ui_policy.h"
#include "password_remotexy_arduino_ble_stream.h"
#include "rfid_tap_policy.h"

//RemoteXY
#define REMOTEXY_MAX_CLIENTS 1 

#if !__has_include("remotexy_secrets.h")
#error "Copy remotexy_secrets.example.h to remotexy_secrets.h and set a private 20-26 character password."
#endif
#include "remotexy_secrets.h"

#include "remotexy_ui.h"


constexpr bool SWAP_DOOR1_DIRECTIONS = false;
constexpr bool SWAP_DOOR2_DIRECTIONS = false;
constexpr DoorPins DOOR1_PINS{2, 3, 5, 6, A0, A1,
                              SWAP_DOOR1_DIRECTIONS};
constexpr DoorPins DOOR2_PINS{4, 7, 9, 10, A2, A3,
                              SWAP_DOOR2_DIRECTIONS};
constexpr uint8_t DOOR1_ANGLE_PIN = A4;
constexpr uint8_t DOOR2_ANGLE_PIN = A5;
constexpr uint32_t DEBOUNCE_MS = 35;
constexpr uint32_t DIRECTION_DEADTIME_MS = 300;
constexpr uint32_t STATUS_REPORT_MS = 250;
constexpr uint32_t USB_BAUD = 115200;

//BLE PASSWORD
constexpr size_t PASSWORD_LENGTH =
    sizeof(GARAGE_REMOTEXY_ACCESS_PASSWORD) - 1u;
static_assert(PASSWORD_LENGTH >= 20u,
              "RemoteXY password must contain at least 20 characters");
static_assert(PASSWORD_LENGTH <= 26u,
              "RemoteXY password must contain no more than 26 characters");

//
static_assert(DIRECTION_DEADTIME_MS == kDirectionDeadTimeMs,
              "coordinator and recovery dead time must match");

DoorController door1{DOOR1_PINS};
DoorController door2{DOOR2_PINS};
HcSr04Reader distanceReader{13, 12};
DistanceRollingAverage distanceAverage;
DiagnosticReporter diagnosticReporter;


//BLE
constexpr char BLE_DEVICE_NAME[] = "GarageDoor-RXY-PW";
PasswordRemoteXYArduinoBleStream* passwordStream = nullptr;
RemoteXYGui* passwordGui = nullptr;
bool bleAvailable = false;
bool bleConnectedNow = false;
bool passwordAuthenticatedNow = false;
bool observedPasswordRawConnected = false;
volatile bool passwordBleLinkBoundaryPending = false;
PasswordRemotePolicyState passwordRemotePolicyState =
    initialPasswordRemotePolicyState();
PasswordRemoteAction pendingPasswordRemoteAction = PasswordRemoteAction::None;

RfidTapPolicyState rfidTapPolicyState = initialRfidTapPolicyState();
bool rfidTapEdgeThisLoop = false;
bool passwordActionAttemptedThisLoop = false;
bool inhibitCommandsThisLoop = false;
uint32_t acceptedRemoteCommands = 0u;
uint32_t rejectedRemoteCommands = 0u;
uint32_t lastLoopEnteredUs = 0u;
uint32_t maxLoopIntervalUs = 0u;
bool loopTimingInitialized = false;
char lastStopReason[kLastStopReasonSize] = "boot";

struct DebouncedButton {
  uint8_t pin;
  bool rawPressed = false;
  bool stablePressed = false;
  uint32_t rawChangedAt = 0;

  void begin() {
    pinMode(pin, INPUT_PULLUP);
    rawPressed = stablePressed = digitalRead(pin) == LOW;
    rawChangedAt = millis();
  }

  void update(uint32_t now) {
    const bool pressed = digitalRead(pin) == LOW;
    if (pressed != rawPressed) {
      rawPressed = pressed;
      rawChangedAt = now;
    }
    if (elapsedAtLeast(now, rawChangedAt, DEBOUNCE_MS)) {
      stablePressed = rawPressed;
    }
  }
};

DebouncedButton openButton{8};
DebouncedButton closeButton{11};
DebouncedButton vm179Relay{1};

bool sequenceActive = false;
CommandSource commandSource = CommandSource::None;
DoorMode sequenceMode = DoorMode::NormalPaired;
DoorDirection sequenceDirection = DoorDirection::Opening;
uint32_t sequenceStartedAt = 0;
uint32_t lastStoppedAt = 0;
uint32_t lastStatusReportAt = 0;
bool sequenceUsesStagger = false;
bool obstructionRetryUsed = false;
ClosingRecoveryPhase recoveryPhase = ClosingRecoveryPhase::NONE;
uint32_t recoveryStartedAt = 0;
bool localRearmRequired = false;
MotorRequest activeMotorRequest{false, false, false};

DoorPosition door1Position{0u, 0u, 0u, 0u, false, EndpointState::MID};
DoorPosition door2Position{0u, 0u, 0u, 0u, false, EndpointState::MID};

//PHYSICAL BUTTONS
bool localButtonHeld() {
  return openButton.rawPressed || closeButton.rawPressed ||
      openButton.stablePressed || closeButton.stablePressed;
}
//Force Opening
bool forceOpeningActive() {
  return sequenceActive && sequenceMode == DoorMode::ForcePaired &&
      sequenceDirection == DoorDirection::Opening;
}
// Source of command
const char* sourceName(CommandSource source) {
  switch (source) {
    case CommandSource::Local: return "LOCAL";
    case CommandSource::Ble: return "BLE";
    case CommandSource::Rfid: return "RFID";
    default: return "NONE";
  }
}
//Door operation mode, is only one door being operated, force operation or normal operation
const char* modeName(DoorMode mode) {
  switch (mode) {
    case DoorMode::Door1Only: return "DOOR1 ONLY";
    case DoorMode::ForcePaired: return "FORCE PAIRED";
    default: return "NORMAL PAIRED";
  }
}
//Door direction
const char* directionName(DoorDirection direction) {
  return direction == DoorDirection::Opening ? "OPENING" : "CLOSING";
}
//Door direction AS5600 angle sensor
const char* angleDirectionName(AngleDirection direction) {
  switch (direction) {
    case AngleDirection::INCREASING: return "INCREASING";
    case AngleDirection::DECREASING: return "DECREASING";
    default: return "INVALID";
  }
}

const char* recoveryName(ClosingRecoveryPhase phase) {
  switch (phase) {
    case ClosingRecoveryPhase::REVERSE_DEAD_TIME: return "REVERSE_DEAD";
    case ClosingRecoveryPhase::OPENING_DOOR1: return "OPEN_D1";
    case ClosingRecoveryPhase::RETRY_DEAD_TIME: return "RETRY_DEAD";
    case ClosingRecoveryPhase::RETRY_CLOSING: return "RETRY_CLOSE";
    case ClosingRecoveryPhase::BLOCKED: return "BLOCKED";
    default: return "NONE";
  }
}

MotorState aggregateMotorState() {
  if (door1.state() == MotorState::OPENING ||
      door2.state() == MotorState::OPENING) {
    return MotorState::OPENING;
  }
  if (door1.state() == MotorState::CLOSING ||
      door2.state() == MotorState::CLOSING) {
    return MotorState::CLOSING;
  }
  return MotorState::STOPPED;
}

void publishMotorState() {
  const MotorState state = aggregateMotorState();
  diagnosticReporter.queueEvent(
      "MOTOR aggregate_state=%u", static_cast<unsigned>(state));
}

void sampleDoorPositions() {
  door1Position = interpretDoorPosition(
      analogRead(DOOR1_ANGLE_PIN), kDoor1AngleCalibration,
      door1Position.endpoint);
  door2Position = interpretDoorPosition(
      analogRead(DOOR2_ANGLE_PIN), kDoor2AngleCalibration,
      door2Position.endpoint);
}

void cancelPendingRfidTap(const char* reason) {
  if (rfidTapPolicyState.pending) {
    diagnosticReporter.queueEvent("RFID pending tap cancelled: %s", reason);
  }
  rfidTapPolicyState = cancelRfidTapPolicy(rfidTapPolicyState);
  rfidTapEdgeThisLoop = false;
}

void cancelPasswordGesture() {
  pendingPasswordRemoteAction = PasswordRemoteAction::None;
  if (passwordRemotePolicyState.forceTarget != PasswordForceTarget::None &&
      !passwordRemotePolicyState.forceConsumed) {
    diagnosticReporter.queueEvent("REMOTEXY FORCE HOLD CANCELLED");
  }
  cancelPasswordForceHold(passwordRemotePolicyState);
  if (passwordRemotePolicyState.sessionActive) {
    passwordRemotePolicyState.waitingForQuiet = true;
  }
}

void rememberStopReason(const char* reason) {
  strncpy(lastStopReason, reason, kLastStopReasonSize - 1u);
  lastStopReason[kLastStopReasonSize - 1u] = '\0';
}

void stopSequence(uint32_t now, const char* reason) {
  // Commit the safe hardware state before callbacks or diagnostic output.
  door1.stop();
  door2.stop();
  rememberStopReason(reason);
  const bool wasActive = sequenceActive;
  const bool wasForce = wasActive && sequenceMode == DoorMode::ForcePaired;
  sequenceActive = false;
  commandSource = CommandSource::None;
  cancelPasswordGesture();
  cancelPendingRfidTap(reason);
  activeMotorRequest = {false, false, false};
  sequenceUsesStagger = false;
  recoveryPhase = ClosingRecoveryPhase::NONE;
  recoveryStartedAt = 0u;
  obstructionRetryUsed = false;
  if (localButtonHeld()) localRearmRequired = true;
  if (wasActive) lastStoppedAt = now;
  publishMotorState();
  diagnosticReporter.queueEvent("STOP: %s", reason);
  if (wasForce) diagnosticReporter.queueEvent("FORCE MODE ENDED");
}

void checkLocalMotionStops(uint32_t now) {
  if (forceOpeningActive() && closeButton.rawPressed) {
    inhibitCommandsThisLoop = true;
    stopSequence(now, "physical CLOSE stopped force opening");
    localRearmRequired = true;
  }

  if (localButtonHeld() && sequenceActive &&
      commandSource != CommandSource::Local && !forceOpeningActive()) {
    stopSequence(now,
                 "local button cancelled remote motion; release and re-press");
    localRearmRequired = true;
    inhibitCommandsThisLoop = true;
  }
  const bool localDoor1Opening = sequenceActive &&
      commandSource == CommandSource::Local &&
      sequenceMode == DoorMode::Door1Only &&
      sequenceDirection == DoorDirection::Opening;
  if (openButton.rawPressed && closeButton.rawPressed && sequenceActive &&
      !localDoor1Opening) {
    if (!localRearmRequired) stopSequence(now, "both buttons pressed");
    localRearmRequired = true;
    inhibitCommandsThisLoop = true;
  }
  if (sequenceActive && commandSource == CommandSource::Local &&
      !localMotionButtonsHeld(sequenceMode, sequenceDirection,
          openButton.rawPressed, closeButton.rawPressed)) {
    inhibitCommandsThisLoop = true;
    stopSequence(now, "local button released");
  }
}

void applyMotorRequest(MotorRequest request, DoorDirection direction,
                       uint32_t now) {
  const MotorState expected = direction == DoorDirection::Opening
      ? MotorState::OPENING : MotorState::CLOSING;
  bool changed = false;
  bool door1Started = false;
  bool door1Stopped = false;
  bool door2Started = false;
  bool door2Stopped = false;

  if (request.door1 && door1.state() != expected) {
    door1.start(direction, now);
    door1Started = true;
    changed = true;
  } else if (!request.door1 && door1.state() != MotorState::STOPPED) {
    door1.stop();
    door1Stopped = true;
    changed = true;
  }

  if (request.door2 && door2.state() != expected) {
    door2.start(direction, now);
    door2Started = true;
    changed = true;
  } else if (!request.door2 && door2.state() != MotorState::STOPPED) {
    door2.stop();
    door2Stopped = true;
    changed = true;
  }

  activeMotorRequest = request;
  if (changed) publishMotorState();
  if (door1Started) {
    diagnosticReporter.queueEvent("START Door 1 %s", directionName(direction));
  }
  if (door1Stopped) {
    diagnosticReporter.queueEvent("STOP Door 1 for sequence phase");
  }
  if (door2Started) {
    diagnosticReporter.queueEvent("START Door 2 %s", directionName(direction));
  }
  if (door2Stopped) {
    diagnosticReporter.queueEvent("STOP Door 2 for sequence phase");
  }
}
//automatic reversal and retry when obstruction is spotted
void beginObstructionRecovery(uint32_t now, uint16_t averageCm) {
  const ClosingRecoveryPhase next =
      recoveryPhaseForObstruction(obstructionRetryUsed);
  inhibitCommandsThisLoop = true;
  if (next == ClosingRecoveryPhase::BLOCKED) {
    recoveryPhase = next;
    stopSequence(now, "second closing obstruction; waiting for command");
    diagnosticReporter.queueEvent("DISTANCE SECOND OBSTRUCTION cm=%u",
                                  static_cast<unsigned>(averageCm));
    return;
  }

  door1.stop();
  door2.stop();
  cancelPendingRfidTap("ultrasonic recovery");
  cancelPasswordGesture();
  activeMotorRequest = {false, false, false};
  obstructionRetryUsed = true;
  recoveryPhase = next;
  recoveryStartedAt = now;
  distanceAverage.reset();
  publishMotorState();
  diagnosticReporter.queueEvent(
      "DISTANCE OBSTRUCTION cm=%u; stop both, recover Door 1, retry once",
      static_cast<unsigned>(averageCm));
}

bool stopForClosingDistance(uint32_t now) {
  if (!sequenceActive) return false;

  DoorDirection actualDirection = DoorDirection::Closing;
  if (door1.state() == MotorState::OPENING ||
      door2.state() == MotorState::OPENING) {
    actualDirection = DoorDirection::Opening;
  }
  if (!distanceMayStop(sequenceMode, actualDirection, recoveryPhase) ||
      !distanceAverage.shouldStop(DoorDirection::Closing, now)) {
    return false;
  }

  const uint16_t averageCm = distanceAverage.averageCm();
  beginObstructionRecovery(now, averageCm);
  return true;
}

void advanceSequence(uint32_t now) {
  if (!sequenceActive) return;

  MotorRequest request{false, false, false};
  DoorDirection requestedDirection = sequenceDirection;
  bool recoveryPhaseChanged = false;
  bool retryClosingStarted = false;
  if (recoveryPhase == ClosingRecoveryPhase::REVERSE_DEAD_TIME ||
      recoveryPhase == ClosingRecoveryPhase::OPENING_DOOR1 ||
      recoveryPhase == ClosingRecoveryPhase::RETRY_DEAD_TIME) {
    const RecoveryMotorRequest recovery = requestedClosingRecovery(
        sequenceMode, recoveryPhase,
        static_cast<uint32_t>(now - recoveryStartedAt));
    const bool phaseChanged = recovery.phase != recoveryPhase;
    if (phaseChanged) {
      recoveryPhase = recovery.phase;
      recoveryStartedAt = now;
      recoveryPhaseChanged = true;
    }
    if (recovery.phase == ClosingRecoveryPhase::RETRY_CLOSING) {
      sequenceStartedAt = now;
      sequenceUsesStagger = false;
      distanceAverage.reset();
      request = recovery.motors;
      requestedDirection = DoorDirection::Closing;
      retryClosingStarted = true;
    } else {
      request = recovery.motors;
      requestedDirection = recovery.direction;
    }
  } else {
    request = requestedMotors(
        sequenceMode, sequenceDirection,
        static_cast<uint32_t>(now - sequenceStartedAt),
        sequenceUsesStagger);
  }

  if (request.sequenceComplete) {
    stopSequence(now, "normal sequence timeout complete");
    return;
  }
  applyMotorRequest(request, requestedDirection, now);
  if (retryClosingStarted) {
    diagnosticReporter.queueEvent(
        "DISTANCE RECOVERY complete; retry closing now");
  } else if (recoveryPhaseChanged) {
    diagnosticReporter.queueEvent("DISTANCE RECOVERY phase=%s",
                                  recoveryName(recoveryPhase));
  }
}

void startSequence(CommandSource source, DoorMode mode,
                   DoorDirection direction, uint32_t now) {
  cancelPendingRfidTap("movement started");
  cancelPasswordGesture();
  sequenceMode = mode;
  sequenceDirection = direction;
  commandSource = source;
  sequenceStartedAt = now;
  sequenceActive = true;
  sequenceUsesStagger = mode == DoorMode::ForcePaired ||
      (mode == DoorMode::NormalPaired &&
       shouldUseInitialStagger(direction, door1Position.endpoint,
                               door2Position.endpoint));
  obstructionRetryUsed = false;
  recoveryPhase = ClosingRecoveryPhase::NONE;
  recoveryStartedAt = 0u;
  door1.clearTrip();
  door2.clearTrip();

  // A ready obstacle reading belongs to this closing request, but distance is
  // never consulted for opening, recovery opening, or force motion.
  if (distanceMayStop(mode, direction, ClosingRecoveryPhase::NONE) &&
      distanceAverage.shouldStop(DoorDirection::Closing, now)) {
    beginObstructionRecovery(now, distanceAverage.averageCm());
  } else {
    advanceSequence(now);
  }
  publishMotorState();
  diagnosticReporter.queueEvent(
      "SEQUENCE source=%s mode=%s direction=%s initial_stagger=%u",
      sourceName(source), modeName(mode), directionName(direction),
      static_cast<unsigned>(sequenceUsesStagger));
  if (mode == DoorMode::ForcePaired) {
    diagnosticReporter.queueEvent(
        "WARNING: FORCE ACTIVE - automatic protections bypassed");
  }
}

bool passwordSessionAuthenticated() {
  if (!bleAvailable || passwordStream == nullptr || passwordGui == nullptr) {
    return false;
  }
  const bool rawConnected = BLE.connected();
  return rawConnected && RemoteXYEngine.appConnected() != 0u &&
      RemoteXY.connect_flag != 0u;
}

bool requestRemoteCommand(CommandSource source, DoorMode mode,
                          DoorDirection direction, uint32_t now) {
  cancelPendingRfidTap("competing movement command");
  if (forceOpeningActive()) {
    diagnosticReporter.queueEvent(
        "COMMAND IGNORED: force opening accepts only CLOSE/STOP/disconnect");
    return false;
  }
  if (inhibitCommandsThisLoop || !canStartRemoteCommand(
      localButtonHeld(), localRearmRequired, false)) {
    return false;
  }
  if (sequenceActive) {
    // RFID never interrupts another command, including repeated card events.
    if (source == CommandSource::Rfid) return false;
    const bool forceReplacesBle = mode == DoorMode::ForcePaired &&
        commandSource == CommandSource::Ble;
    stopSequence(now, "new movement command; old sequence cancelled");
    if (!forceReplacesBle) return false;
  }
  if (mode != DoorMode::ForcePaired &&
      !elapsedAtLeast(now, lastStoppedAt, DIRECTION_DEADTIME_MS)) {
    diagnosticReporter.queueEvent(
        "COMMAND IGNORED: normal direction dead time");
    return false;
  }

  // STOPPED publication may deliver STOP/disconnect callbacks. Re-read live
  // input and connection state before committing any restart.
  now = millis();
  openButton.update(now);
  closeButton.update(now);
  const bool sourceAvailable = source != CommandSource::Ble ||
      passwordSessionAuthenticated();
  if (!canCommitRemoteCommand(source, sourceAvailable,
      inhibitCommandsThisLoop, localButtonHeld(), localRearmRequired)) {
    return false;
  }
  startSequence(source, mode, direction, now);
  return true;
}

bool processBleMotion(BleCommand command, uint32_t now) {
  if (!passwordSessionAuthenticated()) return false;
  switch (command) {
    case BleCommand::NormalPairedOpen:
      return requestRemoteCommand(
          CommandSource::Ble, DoorMode::NormalPaired,
          DoorDirection::Opening, now);
    case BleCommand::NormalPairedClose:
      return requestRemoteCommand(
          CommandSource::Ble, DoorMode::NormalPaired,
          DoorDirection::Closing, now);
    case BleCommand::Door1Open:
      return requestRemoteCommand(
          CommandSource::Ble, DoorMode::Door1Only,
          DoorDirection::Opening, now);
    case BleCommand::Door1Close:
      return requestRemoteCommand(
          CommandSource::Ble, DoorMode::Door1Only,
          DoorDirection::Closing, now);
    case BleCommand::ForcePairedOpen:
      return requestRemoteCommand(
          CommandSource::Ble, DoorMode::ForcePaired,
          DoorDirection::Opening, now);
    case BleCommand::ForcePairedClose:
      return requestRemoteCommand(
          CommandSource::Ble, DoorMode::ForcePaired,
          DoorDirection::Closing, now);
    default:
      return false;
  }
}

PasswordRemoteInputs sampledPasswordRemoteInputs() {
  return {
    RemoteXY.btn_stop != 0u,
    RemoteXY.btn_close_both != 0u,
    RemoteXY.btn_open_both != 0u,
    RemoteXY.btn_force_close != 0u,
    RemoteXY.btn_force_open != 0u
  };
}

BleCommand toPasswordBleCommand(PasswordRemoteAction action) {
  switch (action) {
    case PasswordRemoteAction::NormalPairedClose:
      return BleCommand::NormalPairedClose;
    case PasswordRemoteAction::NormalPairedOpen:
      return BleCommand::NormalPairedOpen;
    case PasswordRemoteAction::ForcePairedClose:
      return BleCommand::ForcePairedClose;
    case PasswordRemoteAction::ForcePairedOpen:
      return BleCommand::ForcePairedOpen;
    default:
      return BleCommand::Unknown;
  }
}

void processPasswordRemoteAction(PasswordRemoteAction action, uint32_t now) {
  if (action == PasswordRemoteAction::None) return;
  passwordActionAttemptedThisLoop = true;

  if (action == PasswordRemoteAction::Stop) {
    ++acceptedRemoteCommands;
    inhibitCommandsThisLoop = true;
    stopSequence(now, "RemoteXY STOP");
    diagnosticReporter.queueEvent("REMOTEXY COMMAND ACCEPTED: STOP");
    return;
  }

  cancelPendingRfidTap("RemoteXY movement attempt");
  if (action == PasswordRemoteAction::Rejected) {
    ++rejectedRemoteCommands;
    diagnosticReporter.queueEvent(
        "REMOTEXY COMMAND REJECTED: simultaneous movement inputs");
    return;
  }

  const BleCommand command = toPasswordBleCommand(action);
  const bool committed = command != BleCommand::Unknown &&
      processBleMotion(command, now);
  if (committed) {
    ++acceptedRemoteCommands;
    diagnosticReporter.queueEvent(
        "REMOTEXY COMMAND ACCEPTED: action=%u",
        static_cast<unsigned>(action));
  } else {
    ++rejectedRemoteCommands;
    diagnosticReporter.queueEvent(
        "REMOTEXY COMMAND REJECTED: action=%u arbitration",
        static_cast<unsigned>(action));
  }
}

void onPasswordBleLinkBoundary(BLEDevice central) {
  (void)central;
  passwordBleLinkBoundaryPending = true;
}

bool consumePasswordBleLinkBoundary(bool rawConnected) {
  const bool callbackPending = passwordBleLinkBoundaryPending;
  passwordBleLinkBoundaryPending = false;
  const bool rawStateChanged =
      rawConnected != observedPasswordRawConnected;
  observedPasswordRawConnected = rawConnected;
  return callbackPending || rawStateChanged;
}

void invalidatePasswordRemoteAuthentication(bool rawConnected) {
  // Clear both receive layers before clearing the UI/policy state. RemoteXY
  // otherwise retains bytes in its BLE ring and CRemoteXYWire parser across a
  // fast disconnect/reconnect that occurs between engine handler calls.
  resetPasswordRemoteTransportBoundary(
      passwordStream, passwordGui, rawConnected);

  RemoteXY.connect_flag = 0u;
  clearPasswordRemoteInputs(RemoteXY);
  pendingPasswordRemoteAction = PasswordRemoteAction::None;
  passwordRemotePolicyState = resetPasswordRemotePolicyForLinkBoundary();
  passwordRemotePolicyState = advancePasswordRemotePolicy(
      passwordRemotePolicyState, millis(), false,
      emptyPasswordRemoteInputs()).state;
  passwordAuthenticatedNow = false;
  diagnosticReporter.queueEvent(
      "SECURITY BLE link boundary: RemoteXY authentication invalidated");
}

void commitPasswordBleLinkBoundary(bool rawConnected, uint32_t now) {
  if (sequenceActive && commandSource == CommandSource::Ble) {
    inhibitCommandsThisLoop = true;
    stopSequence(now, rawConnected
        ? "BLE peer boundary" : "BLE disconnect");
  }
  invalidatePasswordRemoteAuthentication(rawConnected);
  bleConnectedNow = rawConnected;
}

void beginPasswordRemoteXY() {
  passwordStream = new PasswordRemoteXYArduinoBleStream(BLE_DEVICE_NAME);
  passwordGui = RemoteXYEngine.addGui(
      RemoteXY_CONF_PROGMEM, &RemoteXY,
      GARAGE_REMOTEXY_ACCESS_PASSWORD);
  if (passwordStream == nullptr || passwordGui == nullptr) {
    diagnosticReporter.queueEvent(
        "REMOTEXY ERROR: local buttons RFID and protections remain active");
    return;
  }

  passwordGui->addConnection(passwordStream);
  BLE.setEventHandler(BLEConnected, onPasswordBleLinkBoundary);
  BLE.setEventHandler(BLEDisconnected, onPasswordBleLinkBoundary);
  bleAvailable = true;
  observedPasswordRawConnected = BLE.connected();
  bleConnectedNow = observedPasswordRawConnected;
  invalidatePasswordRemoteAuthentication(observedPasswordRawConnected);
  diagnosticReporter.queueEvent(
      "REMOTEXY READY device=%s security=application_password",
      BLE_DEVICE_NAME);
}

uint32_t remainingTime(uint32_t elapsed, uint32_t duration) {
  return elapsed < duration ? duration - elapsed : 0u;
}

void reportStatus(uint32_t now) {
  if (!elapsedAtLeast(now, lastStatusReportAt, STATUS_REPORT_MS)) return;
  const DistanceSample distance = distanceReader.latest(now);
  const uint32_t sequenceElapsed = sequenceActive
      ? static_cast<uint32_t>(now - sequenceStartedAt) : 0u;
  uint32_t sequenceRemaining = 0u;
  if (sequenceActive) {
    if (sequenceMode == DoorMode::ForcePaired) {
      sequenceRemaining = 0xffffffffu;
    } else {
      sequenceRemaining = remainingTime(
          sequenceElapsed, sequenceMode == DoorMode::Door1Only
              ? kDoor1OnlySequenceMs : kPairedSequenceMs);
    }
  }

  uint32_t staggerRemaining = 0u;
  if (sequenceActive && sequenceUsesStagger &&
      recoveryPhase == ClosingRecoveryPhase::NONE) {
    staggerRemaining = remainingTime(sequenceElapsed, kDoorStaggerMs);
  }

  const uint32_t recoveryElapsed = recoveryPhase == ClosingRecoveryPhase::NONE
      ? 0u : static_cast<uint32_t>(now - recoveryStartedAt);
  uint32_t recoveryRemaining = 0u;
  if (recoveryPhase == ClosingRecoveryPhase::REVERSE_DEAD_TIME) {
    recoveryRemaining = remainingTime(recoveryElapsed, kDirectionDeadTimeMs);
  } else if (recoveryPhase == ClosingRecoveryPhase::OPENING_DOOR1) {
    recoveryRemaining = remainingTime(recoveryElapsed, kRecoveryOpenDoor1Ms);
  } else if (recoveryPhase == ClosingRecoveryPhase::RETRY_DEAD_TIME) {
    recoveryRemaining = remainingTime(recoveryElapsed, kDirectionDeadTimeMs);
  }

  const uint32_t sinceStop = static_cast<uint32_t>(now - lastStoppedAt);
  const uint32_t deadTimeRemaining = !sequenceActive
      ? remainingTime(sinceStop, DIRECTION_DEADTIME_MS) : 0u;
  const MotorState aggregateState = aggregateMotorState();
  DoorDirection actualDirection = DoorDirection::Closing;
  if (aggregateState == MotorState::OPENING) {
    actualDirection = DoorDirection::Opening;
  }
  const bool obstruction = sequenceActive &&
      distanceMayStop(sequenceMode, actualDirection, recoveryPhase) &&
      distanceAverage.shouldStop(DoorDirection::Closing, now);

  const uint32_t forceElapsed =
      passwordRemotePolicyState.forceTarget == PasswordForceTarget::None
          ? 0u
          : static_cast<uint32_t>(
              now - passwordRemotePolicyState.forceStartedAt);
  const PasswordBleDiagnostic passwordBleDiagnostic{
      bleConnectedNow,
      passwordAuthenticatedNow,
      RemoteXY.connect_flag,
      RemoteXY.btn_stop != 0u,
      RemoteXY.btn_close_both != 0u,
      RemoteXY.btn_open_both != 0u,
      RemoteXY.btn_force_close != 0u,
      RemoteXY.btn_force_open != 0u,
      passwordRemotePolicyState.sessionActive,
      passwordRemotePolicyState.waitingForQuiet,
      passwordRemotePolicyState.authenticationRearmed,
      static_cast<uint8_t>(passwordRemotePolicyState.forceTarget),
      forceElapsed,
      passwordForceHoldRemainingMs(passwordRemotePolicyState, now),
      acceptedRemoteCommands,
      rejectedRemoteCommands};
  const RfidTapDiagnostic rfidTapDiagnostic{
      rfidTapPolicyState.pending,
      rfidTapPolicyState.pending
          ? static_cast<uint32_t>(now - rfidTapPolicyState.firstTapAt) : 0u,
      rfidTapRemainingMs(rfidTapPolicyState, now)};

  DiagnosticSnapshot snapshot{
      now,
      sequenceActive,
      static_cast<uint8_t>(commandSource),
      static_cast<uint8_t>(sequenceMode),
      static_cast<uint8_t>(sequenceDirection),
      static_cast<uint8_t>(recoveryPhase),
      sequenceElapsed,
      sequenceRemaining,
      staggerRemaining,
      recoveryElapsed,
      recoveryRemaining,
      deadTimeRemaining,
      obstructionRetryUsed,
      inhibitCommandsThisLoop,
      diagnosticReporter.droppedEventCount(),
      activeMotorRequest.door1,
      activeMotorRequest.door2,
      static_cast<uint8_t>(door1.state()),
      static_cast<uint8_t>(door2.state()),
      static_cast<uint8_t>(aggregateState),
      {door1Position.adc12, door1Position.raw10,
       door1Position.modularOffset, door1Position.tenthsDegrees,
       door1Position.valid, static_cast<uint8_t>(door1Position.endpoint)},
      {door2Position.adc12, door2Position.raw10,
       door2Position.modularOffset, door2Position.tenthsDegrees,
       door2Position.valid, static_cast<uint8_t>(door2Position.endpoint)},
      {door1.rightSense(), door1.leftSense(), door1.activeSense(),
       door1.currentAverage(), door1.currentSampleCount(),
       door1.currentWindowAgeMs(now), door1.currentAverageReady(now),
       door1.currentLimit(door1Position), door1.currentTripped()},
      {door2.rightSense(), door2.leftSense(), door2.activeSense(),
       door2.currentAverage(), door2.currentSampleCount(),
       door2.currentWindowAgeMs(now), door2.currentAverageReady(now),
       door2.currentLimit(door2Position), door2.currentTripped()},
      {distance.centimeters, distance.valid,
       static_cast<uint32_t>(now - distance.measuredAtMs),
       distanceAverage.averageCm(), distanceAverage.sampleCount(),
       distanceAverage.windowAgeMs(now), distanceAverage.ready(now),
       obstruction},
      openButton.rawPressed,
      openButton.stablePressed,
      closeButton.rawPressed,
      closeButton.stablePressed,
      vm179Relay.rawPressed,
      vm179Relay.stablePressed,
      localRearmRequired,
      bleAvailable,
      bleConnectedNow,
      passwordBleDiagnostic,
      rfidTapDiagnostic,
      maxLoopIntervalUs,
      {}};

  strncpy(snapshot.lastStopReason, lastStopReason,
          kLastStopReasonSize - 1u);
  snapshot.lastStopReason[kLastStopReasonSize - 1u] = '\0';

  if (diagnosticReporter.queue(snapshot)) {
    lastStatusReportAt = now;
    maxLoopIntervalUs = 0u;
  }
}

void setup() {
  analogReadResolution(12);
  door1.begin();
  door2.begin();
  openButton.begin();
  closeButton.begin();
  vm179Relay.begin();
  localRearmRequired = localButtonHeld();
  distanceReader.begin();
  Serial.begin(USB_BAUD);
  sampleDoorPositions();
  lastStoppedAt = millis();

  diagnosticReporter.queueEvent(
      "Garage door password-RemoteXY controller");
  diagnosticReporter.queueEvent(
      "Angles confirm position only; actuator limit switches stop travel");
  diagnosticReporter.queueEvent(
      "Current averages: OPEN >2500, CLOSE >3500 over full 1 s");
  diagnosticReporter.queueEvent(
      "Ultrasonic acts only on normal closing; one Door-1 retry");
  diagnosticReporter.queueEvent(
      "Endpoint start stagger=2500 ms; partial restart=immediate");
  diagnosticReporter.queueEvent(
      "ANGLE CAL D1 closed=%u open=%u direction=%s span=%u travel_deg10=%u",
      static_cast<unsigned>(kDoor1AngleCalibration.closedRaw10),
      static_cast<unsigned>(kDoor1AngleCalibration.openRaw10),
      angleDirectionName(angleOpeningDirection(kDoor1AngleCalibration)),
      static_cast<unsigned>(angleOpeningSpan(kDoor1AngleCalibration)),
      static_cast<unsigned>(
          kDoor1AngleCalibration.fullTravelTenthsDegrees));
  diagnosticReporter.queueEvent(
      "ANGLE CAL D2 closed=%u open=%u direction=%s span=%u travel_deg10=%u",
      static_cast<unsigned>(kDoor2AngleCalibration.closedRaw10),
      static_cast<unsigned>(kDoor2AngleCalibration.openRaw10),
      angleDirectionName(angleOpeningDirection(kDoor2AngleCalibration)),
      static_cast<unsigned>(angleOpeningSpan(kDoor2AngleCalibration)),
      static_cast<unsigned>(
          kDoor2AngleCalibration.fullTravelTenthsDegrees));
  diagnosticReporter.queueEvent(
      "SECURITY password-only app protocol is plaintext/sniffable/replayable; not BLE encryption");
  diagnosticReporter.queueEvent(
      "RFID single tap waits 2000 ms; double tap opens Door 1 only");
  diagnosticReporter.queueEvent(SWAP_DOOR1_DIRECTIONS
      ? "Door1 OPEN=LPWM CLOSE=RPWM" : "Door1 OPEN=RPWM CLOSE=LPWM");
  diagnosticReporter.queueEvent(SWAP_DOOR2_DIRECTIONS
      ? "Door2 OPEN=LPWM CLOSE=RPWM" : "Door2 OPEN=RPWM CLOSE=LPWM");
  beginPasswordRemoteXY();
  Serial.print("Setup finished. availableForWrite = ");
  Serial.println(Serial.availableForWrite());
  
}
//System loop
void loop() {
  const uint32_t loopEnteredUs = micros();
  if (loopTimingInitialized) {
    const uint32_t intervalUs =
        static_cast<uint32_t>(loopEnteredUs - lastLoopEnteredUs);
    if (intervalUs > maxLoopIntervalUs) maxLoopIntervalUs = intervalUs;
  } else {
    loopTimingInitialized = true;
  }
  lastLoopEnteredUs = loopEnteredUs;

  inhibitCommandsThisLoop = false;
  passwordActionAttemptedThisLoop = false;
  rfidTapEdgeThisLoop = false;

  distanceReader.update(micros(), millis());
  uint32_t now = millis();
  distanceAverage.update(distanceReader.latest(now), now);
  sampleDoorPositions();

  openButton.update(now);
  closeButton.update(now);
  const bool vm179WasClosed = vm179Relay.stablePressed;
  vm179Relay.update(now);
  if (vm179ClosureEvent(vm179WasClosed, vm179Relay.stablePressed)) {
    rfidTapEdgeThisLoop = true;
    diagnosticReporter.queueEvent("VM179 RFID RELAY CLOSED");
  }
  if (!localButtonHeld()) localRearmRequired = false;
  if (localButtonHeld()) {
    cancelPendingRfidTap("physical button interaction");
    cancelPasswordGesture();
  }

  now = millis();
  const bool currentProtectionEnabled = sequenceActive &&
      sequenceMode != DoorMode::ForcePaired;
  door1.updateCurrent(now, currentProtectionEnabled, door1Position);
  door2.updateCurrent(now, currentProtectionEnabled, door2Position);
  if (currentProtectionEnabled &&
      (door1.currentTripped() || door2.currentTripped())) {
    inhibitCommandsThisLoop = true;
    stopSequence(now, "one-second current average exceeded");
    diagnosticReporter.queueEvent(
        "CURRENT TRIP D1=%u avg=%u D2=%u avg=%u",
        static_cast<unsigned>(door1.currentTripped()),
        static_cast<unsigned>(door1.currentAverage()),
        static_cast<unsigned>(door2.currentTripped()),
        static_cast<unsigned>(door2.currentAverage()));
  }

  if (sequenceActive) stopForClosingDistance(now);
  checkLocalMotionStops(now);

  // Service the password transport only after immediate local/safety work.
  if (bleAvailable && passwordStream != nullptr && passwordGui != nullptr) {
    BLE.poll();
    bool rawConnected = BLE.connected();
    if (consumePasswordBleLinkBoundary(rawConnected)) {
      commitPasswordBleLinkBoundary(rawConnected, millis());
    }

    RemoteXYEngine.handler();

    rawConnected = BLE.connected();
    if (consumePasswordBleLinkBoundary(rawConnected)) {
      commitPasswordBleLinkBoundary(rawConnected, millis());
    }

    bleConnectedNow = rawConnected;
    const bool appAuthenticated =
        rawConnected && RemoteXYEngine.appConnected() != 0u &&
        RemoteXY.connect_flag != 0u;
    const bool appWasAuthenticated = passwordAuthenticatedNow;
    const bool sessionWasActive = passwordRemotePolicyState.sessionActive;
    if (sessionWasActive && !appAuthenticated &&
        sequenceActive && commandSource == CommandSource::Ble) {
      inhibitCommandsThisLoop = true;
      stopSequence(millis(), "RemoteXY authenticated session lost");
    }

    now = millis();
    const PasswordForceTarget forceTargetBefore =
        passwordRemotePolicyState.forceTarget;
    const PasswordRemoteInputs passwordInputs =
        sampledPasswordRemoteInputs();
    const PasswordRemoteDecision decision = advancePasswordRemotePolicy(
        passwordRemotePolicyState, now, appAuthenticated,
        passwordInputs);
    passwordRemotePolicyState = decision.state;
    pendingPasswordRemoteAction = decision.action;
    passwordAuthenticatedNow = appAuthenticated;
    if (decision.clearInputs) clearPasswordRemoteInputs(RemoteXY);

    if (appAuthenticated != appWasAuthenticated) {
      diagnosticReporter.queueEvent(
          appAuthenticated
              ? "REMOTEXY PASSWORD AUTHENTICATED"
              : "REMOTEXY PASSWORD SESSION LOST");
    }
    if (forceTargetBefore == PasswordForceTarget::None &&
        passwordRemotePolicyState.forceTarget != PasswordForceTarget::None) {
      diagnosticReporter.queueEvent(
          "REMOTEXY FORCE HOLD START target=%u",
          static_cast<unsigned>(passwordRemotePolicyState.forceTarget));
    } else if (forceTargetBefore != PasswordForceTarget::None &&
               passwordRemotePolicyState.forceTarget ==
                   PasswordForceTarget::None) {
      diagnosticReporter.queueEvent("REMOTEXY FORCE HOLD CANCELLED");
    }

    processPasswordRemoteAction(pendingPasswordRemoteAction, now);
    pendingPasswordRemoteAction = PasswordRemoteAction::None;

    // The policy emits STOP only on the press edge so counters and events stay
    // single-shot. The live level remains a hard interlock until the app sends
    // a real low sample, preventing local or RFID starts beneath a held STOP.
    if (passwordStopLevelActive(appAuthenticated, passwordInputs)) {
      inhibitCommandsThisLoop = true;
      cancelPendingRfidTap("authenticated RemoteXY STOP held");
      if (sequenceActive) {
        stopSequence(millis(), "authenticated RemoteXY STOP held");
      } else {
        cancelPasswordGesture();
      }
    }
  } else {
    bleConnectedNow = false;
    passwordAuthenticatedNow = false;
  }

  now = millis();
  const bool rfidCancelled =
      inhibitCommandsThisLoop || passwordActionAttemptedThisLoop ||
      passwordRemotePolicyState.forceTarget != PasswordForceTarget::None ||
      localButtonHeld() || localRearmRequired || sequenceActive ||
      recoveryPhase != ClosingRecoveryPhase::NONE;
  const bool rfidEligible = !rfidCancelled &&
      elapsedAtLeast(now, lastStoppedAt, DIRECTION_DEADTIME_MS);
  const bool rfidWasPending = rfidTapPolicyState.pending;
  const RfidTapDecision rfidDecision = advanceRfidTapPolicy(
      rfidTapPolicyState, now, rfidTapEdgeThisLoop,
      rfidEligible, rfidCancelled);
  rfidTapPolicyState = rfidDecision.state;
  if (!rfidWasPending && rfidTapPolicyState.pending) {
    diagnosticReporter.queueEvent(
        "RFID first tap: waiting 2000 ms for second tap");
  }
  rfidTapEdgeThisLoop = false;

  if (!inhibitCommandsThisLoop &&
      rfidDecision.action == RfidTapAction::Door1Open) {
    diagnosticReporter.queueEvent(
        "RFID double tap: normal Door 1 opening");
    requestRemoteCommand(CommandSource::Rfid, DoorMode::Door1Only,
                         DoorDirection::Opening, now);
  } else if (!inhibitCommandsThisLoop &&
             rfidDecision.action == RfidTapAction::PairedToggle) {
    const DoorMode rfidMode = rfidModeForPosition(
        door1Position.endpoint, door2Position.endpoint);
    const DoorDirection rfidDirection = rfidDirectionForPosition(
        door1Position.endpoint, door2Position.endpoint);
    diagnosticReporter.queueEvent(
        "RFID single tap: %s %s", modeName(rfidMode), directionName(rfidDirection));
    requestRemoteCommand(CommandSource::Rfid, rfidMode,
                         rfidDirection, now);
  }

  now = millis();
  // BLE callbacks can occupy the loop while a second button joins the press.
  // Refresh both pins before deciding which local command to start.
  openButton.update(now);
  closeButton.update(now);
  if (!localButtonHeld()) localRearmRequired = false;
  if (localButtonHeld()) {
    cancelPendingRfidTap("physical button interaction");
    cancelPasswordGesture();
  }
  checkLocalMotionStops(now);
  if (!inhibitCommandsThisLoop) {
    const LocalButtonRequest localRequest = requestedLocalButtons({
        openButton.rawPressed, closeButton.rawPressed,
        openButton.stablePressed, closeButton.stablePressed,
        static_cast<uint32_t>(now - openButton.rawChangedAt),
        static_cast<uint32_t>(now - closeButton.rawChangedAt)}, DEBOUNCE_MS);
    if (!sequenceActive && canStartLocalCommand(localRearmRequired,
        localRequest.ready) &&
        elapsedAtLeast(now, lastStoppedAt, DIRECTION_DEADTIME_MS)) {
      startSequence(CommandSource::Local, localRequest.mode,
          localRequest.direction, now);
    }
  }

  // A command can commit with a newer timestamp; never advance from stale now.
  now = millis();
  advanceSequence(now);
  reportStatus(now);
  diagnosticReporter.update();
}
