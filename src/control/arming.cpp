// =============================================================================
//  control/arming — implementation
// =============================================================================

#include "control/arming.h"
#include "state_types.h"
#include "comms/params.h"
#include "config.h"          // ESPNOW_STALE_MS — thruster-voltage freshness
#include "control/frames.h"
#include "control/mixer.h"

namespace arming {

// Modes (and the ATUNE latch) in which ARMING ITSELF would start a scripted, full-authority
// manoeuvre. USER_1..5 and the ATUNE param select these while disarmed, and their state
// machines are primed at mode entry — so a yaw spin queued on the bench fired at full rate
// the instant the vehicle armed, with no further command. Arm in a flight mode; select
// these once armed, where selecting them IS the deliberate act.
//
// MOTOR_TUNE and MOTOR_DETECT used to be "select, then arm to start". They now follow the
// same rule: arm (STABILIZE/MANUAL), then select the mode.
static const char* modeRefusal(FlightMode m, bool autotune_pending) {
    switch (m) {
        case FlightMode::STUNT:        return "STUNT queued - select a flight mode";
        case FlightMode::PATTERN:      return "PATTERN queued - select a flight mode";
        case FlightMode::AUTOTUNE:     return "AUTOTUNE mode - arm first, then select";
        case FlightMode::MOTOR_TUNE:   return "MOTOR_TUNE mode - arm first, then select";
        case FlightMode::MOTOR_DETECT: return "MOTOR_DETECT - arm first, then select";
        default: break;
    }
    if (autotune_pending) return "autotune pending - set ATUNE=0";
    return nullptr;
}

bool canArm(const char** reason) {
#if defined(SROT_ICM_OUTPUT_ISOLATED)
    if (reason) *reason = "ICM controller validation is disarmed only";
    return false;
#elif defined(SROT_ICM42605) && !defined(SROT_ICM_CONTROL)
    if (reason) *reason = "ICM logging profile is disarmed only";
    return false;
#endif
    // Mode check FIRST, and NOT bypassed by ARMING_CHECK=0: that switch exists to skip
    // sensor pre-arm checks on a bench, not to let arming launch a queued manoeuvre.
    {
        StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(5));
        if (!lk.ok()) { if (reason) *reason = "state busy"; return false; }
        if (g_state.control.failsafe_surface) {
            if (reason) *reason = "surface failsafe latched";
            return false;
        }
        const char* why = modeRefusal(g_state.control.mode, g_state.control.autotune_active);
        if (why) { if (reason) *reason = why; return false; }
    }

#ifdef SROT_ICM_TORPEDO7_MOUNT
    if (mixer::activeFrameClass() != frames::CLASS_TORPEDO7) {
        if (reason) *reason = "ICM Torpedo 7 profile requires active frame 4";
        return false;
    }
#endif

#if THRUSTER_BACKEND == THRUSTER_PICO
    uint8_t esc_present = 0, esc_fault = 0, esc_starting = 0;
    {
        StateLock lk(g_state.mtx_thrusters, pdMS_TO_TICKS(5));
        if (!lk.ok()) { if (reason) *reason = "thruster state busy"; return false; }
        const auto& thrusters = g_state.thrusters;
        if (!thrusters.link_ok || !thrusters.pico_tlm_stamp_ms ||
            millis() - thrusters.pico_tlm_stamp_ms >= PICO_LINK_TIMEOUT_MS) {
            if (reason) *reason = "thruster link down";
            return false;
        }
        if (!thrusters.pico_identity_stamp_ms ||
            millis() - thrusters.pico_identity_stamp_ms >= TL_ID_TIMEOUT_MS ||
            thrusters.pico_identity.schema != TL_ID_SCHEMA ||
            thrusters.pico_identity.protocol_rev != TL_PROTOCOL_REV) {
            if (reason) *reason = "Pico firmware update needed";
            return false;
        }
        esc_present = thrusters.esc_present;
        esc_fault = thrusters.esc_fault;
        for (int i = 0; i < NUM_THRUSTERS; ++i)
            if (thrusters.esc_status[i] & TL_ST_STARTING) esc_starting |= 1u << i;
    }
#endif

#if THRUSTER_BACKEND == THRUSTER_PICO
    const auto* frame = frames::get(mixer::activeFrameClass());
    const int count = frame ? frame->n : NUM_THRUSTERS;
    const uint8_t expected = (uint8_t)((1u << count) - 1u);
    if (esc_starting & expected) { if (reason) *reason = "ESC neutral startup"; return false; }
    if (esc_fault & expected) { if (reason) *reason = "thruster stall fault"; return false; }
#endif

    bool imu_ok = false, leak = false, aux_fresh = false, power_cut = false;
    float thr_v = 0.0f;
    {
        StateLock lk(g_state.mtx_sensors, pdMS_TO_TICKS(5));
        if (!lk.ok()) {
#ifndef SROT_ICM_CONTROL
            if (g_params.arming_check < 0.5f) return true;
#endif
            if (reason) *reason = "state busy";
            return false;
        }
        const SensorState& s = g_state.sensors;
        imu_ok = s.imuFresh(millis());
#ifdef SROT_ICM_CONTROL
        if (!imu_ok) { if (reason) *reason = "ICM attitude unavailable"; return false; }
        if (s.icm_holdover) { if (reason) *reason = "BNO tilt reference stale"; return false; }
#endif
        leak   = s.leak;
        // Same freshness triple the control loop uses — a held voltage must not be read as
        // a live one, here least of all.
        aux_fresh = s.aux_valid && (s.aux_stamp_ms != 0) &&
                    (millis() - s.aux_stamp_ms < ESPNOW_STALE_MS);
        thr_v = aux_fresh ? s.aux_voltage : 0.0f;
        power_cut = aux_fresh && s.kill_switch;
    }
    if (power_cut) { if (reason) *reason = "thruster power cut"; return false; }
    if (!aux_fresh && g_params.arming_check >= 0.5f) {
        if (reason) *reason = "thruster power state unknown";
        return false;
    }
    // The bench override permits unknown power and missing ESC presence.
    if (g_params.arming_check < 0.5f) return true;
#if THRUSTER_BACKEND == THRUSTER_PICO
    if (g_params.dshot_bidir >= 0.5f && (esc_present & expected) != expected) {
        if (reason) *reason = "expected ESC absent";
        return false;
    }
#endif
    if (!imu_ok) { if (reason) *reason = "IMU not healthy"; return false; }

    // Refuse to arm into an active leak. The leak failsafe would catch it a moment later and
    // surface the vehicle, so this is not new protection — but "arm refused: leak" is a
    // fact the operator can act on, where an unexplained surface right after arming is a
    // fault to diagnose. Gated on LEAK_EN like the failsafe, so an unwired sensor floating
    // active cannot block arming on a vehicle that never opted in.
    if (g_params.leak_en > 0.5f && leak) { if (reason) *reason = "leak detected"; return false; }

    // Refuse to arm on a thruster pack that is ALREADY below the failsafe threshold —
    // arming would spin up and immediately trip the battery failsafe into a SURFACE. Only
    // when a fresh ESP-NOW source exists: with no source thr_v is 0, and 0 means "no data",
    // never "flat" (the same convention the failsafe itself uses).
    //
    // Gated on FS_BAT_ENABLE exactly as the runtime failsafe is. Without that gate this
    // check would block arming for a threshold the pilot had explicitly switched off — a
    // pre-arm must never be stricter than the failsafe it is anticipating.
    if (g_params.fs_bat_enable > 0.5f && aux_fresh && thr_v > 1.0f &&
        g_params.fs_bat_voltage > 1.0f && thr_v < g_params.fs_bat_voltage) {
        if (reason) *reason = "thruster battery low";
        return false;
    }

    bool cal_active = false;
    {
        StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(5));
        if (!lk.ok()) { if (reason) *reason = "calibration state busy"; return false; }
        cal_active = (g_state.cal.routine != CalRoutine::NONE);
    }
    if (cal_active) { if (reason) *reason = "calibrating"; return false; }

    return true;
}

}  // namespace arming
