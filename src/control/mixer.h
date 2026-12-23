#pragma once

// =============================================================================
//  control/mixer — active-frame thrust allocation
//
//  Maps the six body-axis demands (roll, pitch, yaw, throttle/heave, forward,
//  lateral), each in −1..1, onto the selected geometry's active outputs.
//  Class 0 uses the historical vectored-eight matrix. Class 4 is the owner's
//  seven-thruster Arati. See docs/THRUSTER_MAP.md.
// =============================================================================

#include <Arduino.h>
#include "config.h"

namespace mixer {

// Select the allocation for FRAME_CLASS and report what happened, once, at boot.
// Class 0 keeps the literal matrix below; any other class hands mix() to
// control/allocator, and a class whose geometry will not solve falls back to 0.
// FRAME_CLASS takes effect at reboot.
void selectFrame(int frame_class);

// Which allocation mix() is currently using: 0 = the legacy matrix here, else the
// frames::Class the allocator built. Read by the telemetry and by MOTOR_DETECT.
int activeFrameClass();
uint8_t activeOutputMask();

struct VerticalPreview {
    float first = 0.0f;      // First vertical channel's raw mixer output.
    float up_sum = 0.0f;     // Sum of vertical output projected onto vehicle-up.
    uint8_t count = 0;       // Thrusters with a vertical axis.
    uint8_t sign_agree = 0;  // Vertical thrusters commanded toward vehicle-up.
};
void previewVertical(const float out[NUM_THRUSTERS], VerticalPreview& result);

// Allocate demands → per-motor normalized outputs (−1..1). If any output
// exceeds ±1 the whole set is scaled down so the mix (relative authority) is
// preserved rather than clipped per-motor.
//
// `delivered`, when given, receives the fraction of each controlled axis that
// survived that scale-down (1 = all of it, 0 = unavailable or no effort delivered).
// The flight loop hands it back to the
// controllers so an integrator cannot wind against a cut it has no other way to
// see. It is an output argument, not state: the telemetry probe also calls mix()
// and must not be able to move what the controllers are told.
struct Authority {
    float roll = 1.0f, pitch = 1.0f, yaw = 1.0f, heave = 1.0f;
    float level = 1.0f;     // surge and sway, which are always cut together
};
void mix(float roll, float pitch, float yaw,
         float throttle, float forward, float lateral,
         float out[NUM_THRUSTERS], Authority* delivered = nullptr);

// The flight loop reports each tick's Authority here; the telemetry takes the
// worst since it last asked (a 1 Hz sample of a 500 Hz value would miss every
// short cut). `yaw` is the group yaw shares with surge and sway on the legacy
// matrix; `vertical` is the worst of roll, pitch and heave.
void noteFlightAuthority(const Authority& a);
void takeWorstAuthority(float& yaw, float& vertical);

// Convert normalized outputs (−1..1) → bidirectional DShot values, applying
// per-motor direction (`dir[i]` = +1/−1). When !armed all outputs are disarmed.
// 3D DShot mapping: 1049..2047 forward, 48..1047 reverse, ~1048 centre.
void toDshot(const float norm[NUM_THRUSTERS], const int8_t dir[NUM_THRUSTERS],
             bool armed, int16_t dshot[NUM_THRUSTERS]);

// Single-motor helper (motor test): normalized −1..1 → DShot value.
int16_t oneToDshot(float norm, int8_t dir);
// Signed ESC duty for motor characterization, with zero mapped to armed neutral.
int16_t dutyToDshot(float duty);

// Feed the THRUSTER-battery voltage (volts) for the open-loop thrust linearisation, with
// the seconds elapsed since the last call. Pass 0 volts when no fresh source exists — the
// compensation then does nothing, unless `hold` is set and a value was already held:
// then the last filtered value stands until a source returns (pass the armed state).
// Non-finite voltage follows the missing-source rule. Invalid voltage bounds disable it.
// Internally low-passed at ~0.5 Hz. Must be the thruster pack (2nd board / ESP-NOW),
// NOT the SBC battery on the local ADC.
void setBatteryVoltage(float volts, float dt_s, bool hold = false);

// Normalised filtered pack voltage (V/V_max), or 0 when compensation is unavailable.
float batteryScale();

// Expected roll/pitch/yaw response when motor m is driven positive (the mixing
// factors) — used by motor-detect to compare against the measured gyro.
void motorAngular(int m, float& roll, float& pitch, float& yaw);

}  // namespace mixer
