#pragma once

// =============================================================================
//  drivers/espnow_link — ESP-NOW receive-only link from the 2nd board
//
//  The 2nd board (src/second_board, env:second-board) broadcasts thruster-kill state
//  and the THRUSTER-pack voltage; this board receives them (WiFi STA, no
//  association) and sends nothing back.
//
//  The wire format lives in shared/espnow_proto.h so both boards compile the SAME
//  definition — it used to be a hand-copied comment here, which is how two boards
//  end up disagreeing about a format with no version field.
// =============================================================================

#include <Arduino.h>
#include "espnow_proto.h"      // shared with src/second_board

namespace espnow_link {

using FromSecond = espnow_from_second_t;
constexpr uint8_t MAGIC = ESPNOW_MSG_MAGIC;

// Bring up WiFi STA + ESP-NOW on ESPNOW_CHANNEL and register the RX callback.
// Returns false if ESP-NOW init fails. No-op if ESPNOW_ENABLE is 0.
bool begin();

// Latest values. `kill`/`aux_v` reflect the most recent packet; `fresh` must be
// checked before treating a false kill value as CLEAR.
// encoder_fault is true only for the explicit value-2 fault reason. Unknown
// nonzero codes still assert kill. Both indicators are false on a stale link;
// callers must use fresh to distinguish absence from a reported clear state.
// `armed`: from then on only the power boards heard before count (power_senders.h).
void poll(bool& kill, float& aux_v, bool& fresh, bool& encoder_fault, bool armed = false);
// A second power board came on the air: who is there and what each says, once for each newcomer.
bool newcomer(char* text, size_t size);

// Optional absolute hull pressure in tenths of hPa. Zero means unavailable.
// Pressure frames have their own freshness and never refresh the power state.
uint16_t hullPressure();
// The same sensor's air temperature in 0.01 C, and whether it is fresh (the
// pressure frame's staleness). Its own frame: a power board that predates it
// leaves it absent, never 0.
bool hullTemperature(int16_t& temp_cdeg);
// Kill frames that arrived more than two send periods after the previous one, and the
// longest silence between two, since boot.
uint32_t gaps();
uint32_t gapMaxMs();

}  // namespace espnow_link
