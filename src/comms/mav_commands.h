#pragma once

// =============================================================================
//  comms/mav_commands — inbound MAVLink dispatch (params, commands, control in)
// =============================================================================

#include <Arduino.h>
#include "comms/mavlink_bridge.h"

namespace mav_commands {

// Dispatch one received message (params, commands, SET_MODE, MANUAL_CONTROL,
// GCS heartbeat tracking). Task_MAVLink is the sole runtime owner. received_ms
// is the receive time, never the later time at which a queued command is handled.
void handle(const mavlink_message_t& msg, uint32_t received_ms = millis());

// Nonblocking LoRa-task handoff. False means not accepted; no command ACK or
// parameter response has been sent. The producer must report/drop/retry, never
// call handle() as a fallback. No NVS operation runs on the producer task.
bool enqueueLoRa(const mavlink_message_t& msg, uint32_t received_ms);

// Live pilot gain (0.1..1.0), stepped by the JS_GAIN_* button functions. Runtime only —
// a write of JS_GAIN_DEFAULT sets it too, once disarmed. Reported to the GCS as NAMED_VALUE_FLOAT
// "GAIN" so a joystick UI can show what the buttons are doing.
float pilotGain();

// Periodic housekeeping: drains the PARAM_REQUEST_LIST stream and updates the
// GCS-link failsafe timer. Call from Task_MAVLink with millis().
void update(uint32_t now_ms);

// True while a GCS heartbeat has been seen within GCS_FAILSAFE_MS.
bool gcsLinkOk();

// The GCS-loss failsafe, scoped. `gcsLinkOk()` answers "is ANY control station alive"
// (Bondor over USB, the LoRa bridge). `companionLost()` answers the different and more
// specific question the companion team asked for: "was the Jetson here, and has it gone?"
// It is false when no companion is configured AND false when one is configured but has
// never been heard. Runtime recovery applies to companion-owned moves and pilot control.
bool companionLost();
bool companionLinkOk();
bool companionConfigured();
bool companionSource(uint8_t sysid, uint8_t compid);
bool companionSeen();

// True while a full parameter-list download is streaming (telemetry throttles
// itself so QGC's download completes quickly and its setup tabs latch).
bool paramDownloadActive();

// Param-download progress for the OLED: n = index sent, total = count (0/0 idle).
void paramDownloadProgress(uint16_t& n, uint16_t& total);

}  // namespace mav_commands
