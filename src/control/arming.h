#pragma once

// =============================================================================
//  control/arming — arm/disarm safety gating (ArduPilot-style)
//
//  Fresh thruster power-cut state always blocks arming. An unknown state also
//  blocks normal arming. ARMING_CHECK=0 is the bench override for unknown state.
//  Pico builds require a live telemetry path even under that override. Normal
//  bidirectional operation also requires the active frame's expected ESCs.
// =============================================================================

#include <Arduino.h>

namespace arming {

// True if arming is permitted. When `reason` is non-null and arming is refused,
// it is filled with a short human-readable pre-arm failure message (<= 41 chars, so
// "PreArm: " + reason fits STATUSTEXT's 50).
//
// Refuses (regardless of ARMING_CHECK) while the mode is STUNT, PATTERN, AUTOTUNE,
// MOTOR_TUNE or MOTOR_DETECT, or an ATUNE/USER_5 autotune is pending: arming there would
// itself start a scripted manoeuvre. Takes state mutexes independently.
bool canArm(const char** reason = nullptr);

}  // namespace arming
