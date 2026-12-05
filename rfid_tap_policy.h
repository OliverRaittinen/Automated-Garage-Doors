// defining what tapping the rfid reader with a keycard does: nothing, both doors or only door 1.
#ifndef GARAGE_DOOR_RFID_TAP_POLICY_H
#define GARAGE_DOOR_RFID_TAP_POLICY_H

#include <stdint.h>

enum class RfidTapAction : uint8_t { None, PairedToggle, Door1Open };

constexpr uint32_t kRfidDoubleTapWindowMs = 2500u;

struct RfidTapPolicyState {
  bool pending;
  uint32_t firstTapAt;
};

struct RfidTapDecision {
  RfidTapPolicyState state;
  RfidTapAction action;
};

constexpr RfidTapPolicyState initialRfidTapPolicyState() {
  return {false, 0u};
}

constexpr RfidTapPolicyState cancelRfidTapPolicy(
    RfidTapPolicyState) {
  return initialRfidTapPolicyState();
}

constexpr RfidTapDecision advanceRfidTapPolicy(
    RfidTapPolicyState state, uint32_t now, bool tapEdge,
    bool eligible, bool cancelPending) {
  if (cancelPending || !eligible) {
    return {initialRfidTapPolicyState(), RfidTapAction::None};
  }

  if (!state.pending) {
    if (tapEdge) {
      state.pending = true;
      state.firstTapAt = now;
    }
    return {state, RfidTapAction::None};
  }

  const uint32_t elapsed =
      static_cast<uint32_t>(now - state.firstTapAt);

  // The second edge owns the exact boundary. Test it before expiry.
  if (tapEdge && elapsed <= kRfidDoubleTapWindowMs) {
    return {initialRfidTapPolicyState(), RfidTapAction::Door1Open};
  }

  if (elapsed >= kRfidDoubleTapWindowMs) {
    // A late edge is consumed by this single-tap decision and is not reused.
    return {initialRfidTapPolicyState(), RfidTapAction::PairedToggle};
  }

  return {state, RfidTapAction::None};
}

constexpr uint32_t rfidTapRemainingMs(
    RfidTapPolicyState state, uint32_t now) {
  if (!state.pending) return 0u;

  const uint32_t elapsed =
      static_cast<uint32_t>(now - state.firstTapAt);
  return elapsed >= kRfidDoubleTapWindowMs
      ? 0u : kRfidDoubleTapWindowMs - elapsed;
}

#endif
