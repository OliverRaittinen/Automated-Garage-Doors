#ifndef GARAGE_DOOR_PASSWORD_REMOTE_UI_POLICY_H
#define GARAGE_DOOR_PASSWORD_REMOTE_UI_POLICY_H

#include <stdint.h>

enum class PasswordRemoteAction : uint8_t {
  None,
  Stop,
  NormalPairedClose,
  NormalPairedOpen,
  ForcePairedClose,
  ForcePairedOpen,
  Rejected
};

enum class PasswordForceTarget : uint8_t { None, Close, Open };

constexpr uint32_t kPasswordForceHoldMs = 2000u;

struct PasswordRemoteInputs {
  bool stop;
  bool closeBoth;
  bool openBoth;
  bool forceClose;
  bool forceOpen;
};

struct PasswordRemotePolicyState {
  bool sessionActive;
  bool authenticationRearmed;
  bool waitingForQuiet;
  PasswordRemoteInputs previousInputs;
  PasswordForceTarget forceTarget;
  uint32_t forceStartedAt;
  bool forceConsumed;
};

struct PasswordRemoteDecision {
  PasswordRemotePolicyState state;
  PasswordRemoteAction action;
  bool clearInputs;
};

constexpr PasswordRemoteInputs emptyPasswordRemoteInputs() {
  return {false, false, false, false, false};
}

constexpr bool anyPasswordRemoteInput(PasswordRemoteInputs inputs) {
  return inputs.stop || inputs.closeBoth || inputs.openBoth ||
      inputs.forceClose || inputs.forceOpen;
}

constexpr bool passwordStopLevelActive(
    bool authenticatedSessionActive, PasswordRemoteInputs inputs) {
  return authenticatedSessionActive && inputs.stop;
}

constexpr uint8_t passwordMotionInputCount(PasswordRemoteInputs inputs) {
  return static_cast<uint8_t>(inputs.closeBoth) +
      static_cast<uint8_t>(inputs.openBoth) +
      static_cast<uint8_t>(inputs.forceClose) +
      static_cast<uint8_t>(inputs.forceOpen);
}

constexpr PasswordRemotePolicyState initialPasswordRemotePolicyState() {
  return {
    false,
    false,
    true,
    emptyPasswordRemoteInputs(),
    PasswordForceTarget::None,
    0u,
    false
  };
}

constexpr PasswordRemotePolicyState
resetPasswordRemotePolicyForLinkBoundary() {
  return initialPasswordRemotePolicyState();
}

constexpr void cancelPasswordForceHold(PasswordRemotePolicyState& state) {
  state.forceTarget = PasswordForceTarget::None;
  state.forceStartedAt = 0u;
  state.forceConsumed = false;
}

constexpr PasswordRemoteDecision finishPasswordRemoteEvent(
    PasswordRemotePolicyState state, PasswordRemoteInputs inputs,
    PasswordRemoteAction action) {
  cancelPasswordForceHold(state);
  state.waitingForQuiet = true;
  state.previousInputs = inputs;
  return {state, action, false};
}

constexpr PasswordRemoteDecision finishPasswordForceHold(
    PasswordRemotePolicyState state, PasswordRemoteInputs inputs,
    PasswordRemoteAction action) {
  state.forceConsumed = true;
  state.waitingForQuiet = true;
  state.previousInputs = inputs;
  return {state, action, false};
}

constexpr PasswordRemoteDecision advancePasswordRemotePolicy(
    PasswordRemotePolicyState state, uint32_t now,
    bool authenticatedSessionActive, PasswordRemoteInputs inputs) {
  if (!authenticatedSessionActive) {
    state = initialPasswordRemotePolicyState();
    state.authenticationRearmed = true;
    return {state, PasswordRemoteAction::None, true};
  }

  // A raw BLE boundary explicitly disarms authentication. A real observed
  // unauthenticated sample must occur before a later true flag is trusted.
  if (!state.authenticationRearmed) {
    return {
      resetPasswordRemotePolicyForLinkBoundary(),
      PasswordRemoteAction::None,
      false
    };
  }

  bool enteredSession = false;
  if (!state.sessionActive) {
    state.sessionActive = true;
    state.waitingForQuiet = true;
    state.previousInputs = emptyPasswordRemoteInputs();
    cancelPasswordForceHold(state);
    enteredSession = true;
  }

  // STOP is the only action allowed to interrupt release/quiet lockout.
  const bool stopEdge = inputs.stop && !state.previousInputs.stop;
  if (stopEdge) {
    return finishPasswordRemoteEvent(
        state, inputs, PasswordRemoteAction::Stop);
  }

  if (enteredSession) {
    state.previousInputs = inputs;
    return {state, PasswordRemoteAction::None, false};
  }

  if (state.waitingForQuiet) {
    cancelPasswordForceHold(state);
    state.previousInputs = inputs;
    if (!anyPasswordRemoteInput(inputs)) state.waitingForQuiet = false;
    return {state, PasswordRemoteAction::None, false};
  }

  const uint8_t motionCount = passwordMotionInputCount(inputs);
  if (motionCount > 1u) {
    return finishPasswordRemoteEvent(
        state, inputs, PasswordRemoteAction::Rejected);
  }

  if (inputs.closeBoth || inputs.openBoth) {
    if (state.forceTarget != PasswordForceTarget::None) {
      return finishPasswordRemoteEvent(
          state, inputs, PasswordRemoteAction::Rejected);
    }

    const bool closeEdge =
        inputs.closeBoth && !state.previousInputs.closeBoth;
    const bool openEdge = inputs.openBoth && !state.previousInputs.openBoth;
    if (closeEdge) {
      return finishPasswordRemoteEvent(
          state, inputs, PasswordRemoteAction::NormalPairedClose);
    }
    if (openEdge) {
      return finishPasswordRemoteEvent(
          state, inputs, PasswordRemoteAction::NormalPairedOpen);
    }
  }

  PasswordForceTarget requestedForce = PasswordForceTarget::None;
  if (inputs.forceClose) requestedForce = PasswordForceTarget::Close;
  if (inputs.forceOpen) requestedForce = PasswordForceTarget::Open;

  if (requestedForce == PasswordForceTarget::None) {
    cancelPasswordForceHold(state);
    state.previousInputs = inputs;
    return {state, PasswordRemoteAction::None, false};
  }

  if (state.forceTarget != PasswordForceTarget::None &&
      state.forceTarget != requestedForce) {
    return finishPasswordRemoteEvent(
        state, inputs, PasswordRemoteAction::Rejected);
  }

  if (state.forceTarget == PasswordForceTarget::None) {
    state.forceTarget = requestedForce;
    state.forceStartedAt = now;
    state.forceConsumed = false;
  }

  if (!state.forceConsumed &&
      static_cast<uint32_t>(now - state.forceStartedAt) >=
          kPasswordForceHoldMs) {
    return finishPasswordForceHold(
        state, inputs,
        requestedForce == PasswordForceTarget::Close
            ? PasswordRemoteAction::ForcePairedClose
            : PasswordRemoteAction::ForcePairedOpen);
  }

  state.previousInputs = inputs;
  return {state, PasswordRemoteAction::None, false};
}

constexpr uint32_t passwordForceHoldRemainingMs(
    PasswordRemotePolicyState state, uint32_t now) {
  if (state.forceTarget == PasswordForceTarget::None ||
      state.forceConsumed) {
    return 0u;
  }

  const uint32_t elapsed =
      static_cast<uint32_t>(now - state.forceStartedAt);
  return elapsed >= kPasswordForceHoldMs
      ? 0u : kPasswordForceHoldMs - elapsed;
}

#endif
