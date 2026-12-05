#ifndef GARAGE_DOOR_PASSWORD_REMOTEXY_UI_H
#define GARAGE_DOOR_PASSWORD_REMOTEXY_UI_H

#include <Arduino.h>
#include <stdint.h>

// Exact five-button V19 interface exported by the owner's RemoteXY project.
uint8_t const PROGMEM RemoteXY_CONF_PROGMEM[] = {
  255, 5, 0, 0, 0, 90, 0, 19, 0, 0, 0, 0, 31, 1, 106, 200, 1, 1, 5, 0,
  1, 32, 113, 44, 42, 3, 1, 31, 83, 84, 79, 80, 0, 1, 12, 35, 37, 37, 0, 1,
  31, 67, 108, 111, 115, 101, 0, 1, 59, 35, 37, 37, 0, 119, 31, 79, 112,
  101, 110, 0, 1, 50, 168, 24, 24, 0, 24, 31, 70, 111, 114, 99, 101, 67,
  108, 111, 115, 101, 0, 1, 76, 168, 24, 24, 0, 24, 31, 70, 111, 114, 99,
  101, 79, 112, 101, 110, 0
};

#pragma pack(push, 1)
struct RemoteXYPasswordVariables {
  uint8_t btn_stop;
  uint8_t btn_close_both;
  uint8_t btn_open_both;
  uint8_t btn_force_close;
  uint8_t btn_force_open;
  uint8_t connect_flag;
};
#pragma pack(pop)

RemoteXYPasswordVariables RemoteXY{};

constexpr void clearPasswordRemoteInputs(
    RemoteXYPasswordVariables& variables) {
  variables.btn_stop = 0u;
  variables.btn_close_both = 0u;
  variables.btn_open_both = 0u;
  variables.btn_force_close = 0u;
  variables.btn_force_open = 0u;
}

static_assert(sizeof(RemoteXY_CONF_PROGMEM) == 97u,
    "RemoteXY UI configuration must remain the exact 97-byte owner export");
static_assert(sizeof(RemoteXYPasswordVariables) == 6u,
    "RemoteXY password UI state must remain packed");

#endif
