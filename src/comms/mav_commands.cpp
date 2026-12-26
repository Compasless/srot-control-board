// =============================================================================
//  comms/mav_commands — implementation
// =============================================================================

#include <atomic>
#include "comms/mav_commands.h"
#include "comms/manual_axes.h"
#include "tasks/tasks.h"
#include "comms/command_inbox.h"
#include "comms/mav_stream.h"
#include "comms/params.h"
#include "comms/mission.h"
#include "comms/flare_order.h"
#include "control/arming.h"
#include "control/calibration.h"
#include "control/movement.h"
#ifdef SROT_FUSED_DISTANCE
#include "control/target_leg.h"
#endif
#include "drivers/analog_mon.h"   // voltMultLooksStale() — PM1_VMULT advisory on set
#include "drivers/espnow_link.h"
#include "drivers/hull_pressure_gauge.h"
#include "drivers/bar30_bus.h"
#include "config.h"
#include "control/mixer.h"
#include "state_types.h"
#include "move_token.h"
#ifdef SROT_DISTANCE_CONTROL
#include <esp_timer.h>
#ifdef SROT_FUSED_DISTANCE
#include "control/frames.h"
#include "control/mixer.h"
#endif
#endif

// Custom high-level move command (COMMAND_LONG, no dialect regen). See COMPANION_COMMS.md.
#ifndef MAV_CMD_SROT_MOVE
#define MAV_CMD_SROT_MOVE 31000
#endif

// ArduPilot AP_JSButton function IDs (subset we act on). Verify against your
// QGC joystick-setup UI if a button does the wrong thing.
enum : int {
    JS_NONE = 0, JS_SHIFT = 1, JS_ARM_TOGGLE = 2, JS_ARM = 3, JS_DISARM = 4,
    JS_MODE_MANUAL = 5, JS_MODE_STABILIZE = 6, JS_MODE_DEPTH_HOLD = 7,
    JS_MODE_SURFACE = 9, JS_MODE_AUTO = 10,
    JS_MODE_ACRO = 12,
    JS_LIGHTS1_CYCLE = 31, JS_LIGHTS1_BRIGHTER = 32, JS_LIGHTS1_DIMMER = 33,
    JS_GAIN_TOGGLE = 41, JS_GAIN_INC = 42, JS_GAIN_DEC = 43,
    JS_RELAY1_ON = 51, JS_RELAY1_OFF = 52, JS_RELAY1_TOGGLE = 53,
    JS_RELAY2_ON = 54, JS_RELAY2_OFF = 55, JS_RELAY2_TOGGLE = 56,
};

// Live pilot gain, stepped by the gain buttons. RUNTIME ONLY — JS_GAIN_DEFAULT stays the
// power-on value and nothing is written to NVS, so the vehicle always boots at a known
// gain (same behaviour as ArduSub). 0 = "not initialised yet, adopt the param".
static float s_gain_live = 0.0f;
static const float GAIN_MIN = 0.10f, GAIN_MAX = 1.00f, GAIN_STEP = 0.10f;
static const float GAIN_LOW = 0.25f, GAIN_HIGH = 0.75f;   // JS_GAIN_TOGGLE endpoints

namespace mav_commands {

// --- PARAM_REQUEST_LIST streaming state --------------------------------------
static bool     s_param_streaming = false;
static uint16_t s_param_index = 0;
static uint32_t s_param_stream_start_ms = 0;
// Hard stop for a param download. The stream advances only on a successful queue, so a
// GCS that disconnects mid-list (or a persistently full TX) would leave the flag set
// forever — and that flag throttles telemetry. Full 191-param list takes ~10-15 s.
static const uint32_t PARAM_STREAM_MAX_MS = 30000;

// --- GCS link failsafe -------------------------------------------------------
//
// TWO independent liveness timers, deliberately not one.
//
//   s_gcs_*        — ANY non-self heartbeat. Unchanged behaviour, and it is what keeps the
//                    vehicle alive on the bench: Bondor is 255/190 over USB, and the LoRa
//                    ground station synthesises 255/190 too.
//   s_companion_*  — heartbeats matching FS_GCS_SYSID / FS_GCS_COMPID (the Jetson, 255/191).
//
// The failure this closes, raised by the companion team: a DEAD JETSON with Bondor still
// connected currently holds the GCS failsafe open, so the vehicle station-keeps at depth
// when it should surface. Tracking only "any heartbeat" cannot see that.
//
// But scoping the ONE timer to the companion would break every bench session that has no
// Jetson attached — Bondor alone would stop feeding the failsafe and the vehicle would
// surface on the bench. Hence the SEEN-THEN-LOST latch: the companion timer can only ever
// fail after the companion has been heard at least once. No Jetson on the bench => it was
// never seen => it cannot be "lost" => nothing changes. Jetson dies mid-mission => it WAS
// seen => the failsafe fires even though Bondor is still chattering. Both cases correct.
//
// Cross-core: the stamps are written on core 0 (MAVLink and the LoRa inbox drain) and read on
// core 1 by the failsafe, so they are atomics and each access is ordered on purpose. The
// writer stores the stamp before `seen`, so a reader never pairs seen=true with a stamp of 0.
// The reader loads the stamp before it reads the clock and takes a signed age: a stamp newer
// than its clock read is fresh, where `millis() - stamp` on unsigned operands would wrap to
// about 4.29e9 ms and latch a false "companion lost" SURFACE on a healthy link.
static std::atomic<uint32_t> s_gcs_last_ms{0};
static std::atomic<bool>     s_gcs_seen{false};
static std::atomic<uint32_t> s_companion_last_ms{0};
static std::atomic<bool>     s_companion_seen{false};

static void stampLink(std::atomic<uint32_t>& last_ms, std::atomic<bool>& seen,
                      uint32_t received_ms) {
    // Never move a stamp backwards: a LoRa packet drained from the inbox can carry an older
    // receive time than a USB heartbeat already recorded. Two core-0 tasks write, hence CAS.
    uint32_t cur = last_ms.load();
    while ((!seen.load() || (int32_t)(received_ms - cur) > 0) &&
           !last_ms.compare_exchange_weak(cur, received_ms)) {}
    seen.store(true);
}

static int32_t linkAgeMs(const std::atomic<uint32_t>& last_ms) {
    const uint32_t stamp = last_ms.load();
    return (int32_t)(millis() - stamp);
}

bool gcsLinkOk() {
    if (!s_gcs_seen.load()) return false;
    return linkAgeMs(s_gcs_last_ms) < (int32_t)GCS_FAILSAFE_MS;
}

// True when a NAMED companion has been seen and has now gone quiet. False both when no
// companion is configured and when one is configured but has never appeared.
bool companionLost() {
    if (!companionConfigured() || !s_companion_seen.load()) return false;
    return linkAgeMs(s_companion_last_ms) >= (int32_t)GCS_FAILSAFE_MS;
}

bool companionLinkOk() {
    return companionConfigured() && s_companion_seen.load() &&
           linkAgeMs(s_companion_last_ms) < (int32_t)GCS_FAILSAFE_MS;
}

bool companionConfigured() {
    return ((int)g_params.fs_gcs_sysid != 0) || ((int)g_params.fs_gcs_compid != 0);
}

bool companionSeen() { return s_companion_seen.load(); }

// Does this heartbeat come from the configured companion? A field set to 0 is a WILDCARD, so
// 0/0 restores the old "any non-self heartbeat" behaviour exactly — the escape hatch for an
// operator whose companion is still on the old 255/190.
bool companionSource(uint8_t sysid, uint8_t compid) {
    const int want_s = (int)g_params.fs_gcs_sysid, want_c = (int)g_params.fs_gcs_compid;
    return companionConfigured() && (want_s == 0 || sysid == want_s) &&
           (want_c == 0 || compid == want_c);
}

static uint32_t s_received_ms = 0;
static void feedGcsAt(uint32_t received_ms) {
    stampLink(s_gcs_last_ms, s_gcs_seen, received_ms);
}

bool paramDownloadActive() { return s_param_streaming; }

void paramDownloadProgress(uint16_t& n, uint16_t& total) {
    if (s_param_streaming) { n = s_param_index; total = params::count(); }
    else                   { n = 0; total = 0; }
}

// --- helpers -----------------------------------------------------------------
// Returns false if the message couldn't be queued (TX buffer full) — caller
// must not advance the stream index in that case.
// reliable=true: bounded-blocking send (for single PARAM_REQUEST_READ replies that
// must not drop). reliable=false: non-blocking (used by the bulk stream so a full TX
// buffer never stalls RX — the caller just retries the same index next cycle).
static bool sendParam(uint16_t index, bool reliable = true) {
    char name[17];
    float val;
    if (!params::getByIndex(index, name, val)) return true;   // OOR — treat as done
    mavlink_message_t m;
    // Advertise REAL32 for EVERY param, exactly like ArduPilot (GCS_Param.cpp):
    // the value is carried as a float and the GCS casts to the real type from its
    // own metadata. Sending true INT types here can break QGC/MP download-complete
    // tracking (→ Motor Test tab stays greyed), so we do NOT use params::paramType.
    mavlink_msg_param_value_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        name, val, MAV_PARAM_TYPE_REAL32, params::count(), index);
    return reliable ? mav::txReliable(m) : mav::tx(m);
}

static void sendParamByName(const char* name) {
    int idx = params::indexOf(name);
    if (idx >= 0) sendParam((uint16_t)idx);
}

// Send the QGC accel-cal orientation prompt for a position (1..6). The keywords
// (level/left/right/nose down/nose up/back) are what QGC parses to drive its UI.
static void sendAccelPrompt(int pos) {
    const char* t = nullptr;
    switch (pos) {
        case 1: t = "Place vehicle level and press any key."; break;
        case 2: t = "Place vehicle on its LEFT side and press any key."; break;
        case 3: t = "Place vehicle on its RIGHT side and press any key."; break;
        case 4: t = "Place vehicle nose DOWN and press any key."; break;
        case 5: t = "Place vehicle nose UP and press any key."; break;
        case 6: t = "Place vehicle on its BACK and press any key."; break;
        default: return;
    }
    mav_stream::sendStatusText(MAV_SEVERITY_INFO, t);
}

static void ackCommand(uint16_t command, uint8_t result, uint8_t system, uint8_t component) {
    mavlink_message_t m;
    mavlink_msg_command_ack_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        command, result, 0, 0, system, component);
    mav::txReliable(m);   // a dropped ACK makes QGC retry → looks like a hang
}

// The reply to a request names it. A SROT_MOVE that carried a token is answered
// to its sender with the token in result_param2, on every path that answers one
// outside the move tracker: the dispatch result, and a queued request cancelled
// or expired. Token-less replies also name their requester.
static void ackRequest(const mavlink_message_t& msg, uint8_t result) {
    uint16_t command = 0;
    float p6 = 0;
    if (msg.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
        mavlink_command_long_t c;
        mavlink_msg_command_long_decode(&msg, &c);
        if ((c.target_system != 0 && c.target_system != MAV_SYSTEM_ID) ||
            (c.target_component != 0 && c.target_component != MAV_COMPONENT_ID)) return;
        command = c.command;
        p6 = c.param6;
    } else if (msg.msgid == MAVLINK_MSG_ID_COMMAND_INT) {
        mavlink_command_int_t c;
        mavlink_msg_command_int_decode(&msg, &c);
        if ((c.target_system != 0 && c.target_system != MAV_SYSTEM_ID) ||
            (c.target_component != 0 && c.target_component != MAV_COMPONENT_ID)) return;
        command = c.command;
        p6 = (float)c.y;
    } else if (msg.msgid == MAVLINK_MSG_ID_SET_MODE) {
        mavlink_set_mode_t c;
        mavlink_msg_set_mode_decode(&msg, &c);
        if (c.target_system != 0 && c.target_system != MAV_SYSTEM_ID) return;
        command = MAV_CMD_DO_SET_MODE;
    } else {
        return;
    }
    const int32_t token = command == MAV_CMD_SROT_MOVE ? srotMoveToken(p6) : 0;
    if (token == 0) { ackCommand(command, result, msg.sysid, msg.compid); return; }
    if (mav_stream::repeatMoveAck(msg.sysid, msg.compid, token)) return;
    if (result == MAV_RESULT_CANCELLED || result == MAV_RESULT_TEMPORARILY_REJECTED) {
        StateLock lk(g_state.mtx_control, 0);
        const auto& control = g_state.control;
        if (lk.ok() && control.mv_token == token && control.mv_src_sys == msg.sysid &&
            control.mv_src_comp == msg.compid) result = MAV_RESULT_IN_PROGRESS;
    }
    mavlink_message_t m;
    mavlink_msg_command_ack_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        command, result, 0, srotMoveAckParam2(token, 0), msg.sysid, msg.compid);
    mav::txReliable(m);
}

static uint8_t dispatchArmingCommand(bool arm);

// Gate for commands that are only safe on a DISARMED vehicle. Returns MAV_RESULT_ACCEPTED
// ("go ahead") only when the vehicle is positively known to be disarmed; otherwise says why
// and returns TEMPORARILY_REJECTED — a terminal ACK, and the honest one: disarm and retry.
// A lock miss is "don't know", and "don't know" refuses. Core 0 only (sendStatusText).
static uint8_t disarmedGate(const char* what) {
    bool known = false, armed = false;
    {
        StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(5));
        if (lk.ok()) { known = true; armed = g_state.control.armed; }
    }
    if (known && !armed) return MAV_RESULT_ACCEPTED;
    char b[50];   // STATUSTEXT.text is char[50]
    snprintf(b, sizeof(b), known ? "%s refused: disarm first" : "%s refused: state busy", what);
    mav_stream::sendStatusText(MAV_SEVERITY_WARNING, b);
    return MAV_RESULT_TEMPORARILY_REJECTED;
}

static uint8_t startSensorCalibration(CalRoutine routine) {
    if (routine == CalRoutine::NONE) return MAV_RESULT_DENIED;
#if !BNO_USE_MAG
    if (routine == CalRoutine::MAG) return MAV_RESULT_UNSUPPORTED;
#endif
    const uint8_t gate = disarmedGate("Calibration");
    if (gate != MAV_RESULT_ACCEPTED) return gate;
    {
        StateLock lk(g_state.mtx_cal);
        if (!lk.ok() || g_state.cal.routine != CalRoutine::NONE ||
            g_state.cal.sensor_report.start_pending || g_state.cal.sensor_report.terminal_pending)
            return MAV_RESULT_TEMPORARILY_REJECTED;
        auto& cal = g_state.cal;
        cal.routine = routine;
        // Wait for the first ACCELCAL_VEHICLE_POS before capturing a face.
        cal.step = routine == CalRoutine::ACCEL_6PT ? 255 : 0;
        cal.progress = 0;
        cal.result = CalResult::NONE;
    }
    if (routine == CalRoutine::ACCEL_6PT) sendAccelPrompt(1);
    return MAV_RESULT_ACCEPTED;
}

static uint8_t manoeuvreDepthGate(float clearance) {
    if (!(isfinite(clearance) && clearance > 0.0f)) return MAV_RESULT_DENIED;
    bool fresh = false;
    {
        StateLock lk(g_state.mtx_sensors, pdMS_TO_TICKS(5));
        if (!lk.ok()) return MAV_RESULT_TEMPORARILY_REJECTED;
        const auto& sensors = g_state.sensors;
        fresh = sensors.baro_valid && sensors.baro_stamp_ms &&
            millis() - sensors.baro_stamp_ms < DEPTH_STALE_MS &&
            isfinite(sensors.depth_m) && sensors.depth_m >= clearance;
    }
    if (fresh) return MAV_RESULT_ACCEPTED;
    mav_stream::sendStatusText(MAV_SEVERITY_WARNING, "Manoeuvre needs fresh depth and surface clearance");
    return MAV_RESULT_DENIED;
}

// Modes the GCS dropdown may select. STUNT/PATTERN are command-only.
static bool isSupportedMode(uint8_t m) {
    switch (m) {
        case (uint8_t)FlightMode::STABILIZE:
        case (uint8_t)FlightMode::ACRO:
        case (uint8_t)FlightMode::DEPTH_HOLD:
        case (uint8_t)FlightMode::SURFACE:
        case (uint8_t)FlightMode::MANUAL:
        case (uint8_t)FlightMode::MOTOR_DETECT:
        case (uint8_t)FlightMode::AUTOTUNE:
        case (uint8_t)FlightMode::MOTOR_TUNE:
        case (uint8_t)FlightMode::AUTO:
            return true;
#ifdef SROT_FUSED_DISTANCE
        case (uint8_t)FlightMode::POS_HOLD:   // flow is checked at entry on the control core
            return true;
#endif
        default:
            return false;
    }
}

// Preserve the wire value until validation and distinguish busy from denied.
static uint8_t setMode(uint32_t mode) {
    if (mode > UINT8_MAX || !isSupportedMode((uint8_t)mode)) return MAV_RESULT_DENIED;
    if (mode == (uint8_t)FlightMode::MOTOR_DETECT) {
        StateLock lk(g_state.mtx_cal);
        if (!lk.ok() || g_state.cal.motor_detect.start_pending ||
            g_state.cal.motor_detect.terminal_pending) return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    StateLock lk(g_state.mtx_control);
    if (!lk.ok()) return MAV_RESULT_TEMPORARILY_REJECTED;
    auto& control = g_state.control;
    const auto requested = static_cast<FlightMode>(mode);
    if (control.failsafe_surface && requested != FlightMode::SURFACE) return MAV_RESULT_DENIED;
#ifdef SROT_FUSED_DISTANCE
    // ArduSub refuses POSHOLD without a position; this refuses it without flow,
    // here, so the sender hears DENIED at once. The control core checks again at
    // entry (pose and the leg's own admission) and falls to DEPTH_HOLD if it fails.
    if (requested == FlightMode::POS_HOLD && control.mode != FlightMode::POS_HOLD &&
        !control.companion_velocity.fresh(esp_timer_get_time())) {
        mav_stream::sendStatusText(MAV_SEVERITY_WARNING, "POS_HOLD refused: no fresh downward flow");
        return MAV_RESULT_DENIED;
    }
#endif
    if (requested != FlightMode::AUTOTUNE) control.autotune_active = false;
    if (control.mode != requested) control.mv_retired_seq = control.mv_seq;
    if (control.mode != requested)
        control.manoeuvre.finish(MoveOutcome::CANCELLED, ManoeuvreReason::MODE_CHANGE);
    control.mode = requested;
    return MAV_RESULT_ACCEPTED;
}

// Toggle/set a payload MOSFET/relay on a PCA switch channel.
static void setRelay(int relay_idx /*0-based*/, int action /*1=on 0=off -1=toggle*/) {
    int ch = PCA_RELAY_BASE_CH + relay_idx;
    if (ch < 0 || ch >= PCA9685_NUM_CH) return;
    StateLock lk(g_state.mtx_aux);
    if (!lk.ok()) return;
    bool cur = g_state.aux.switch_on[ch];
    g_state.aux.switch_on[ch] = (action < 0) ? !cur : (action > 0);
    g_state.aux.dirty = true;
}

// Adjust a lights (servo-role) channel brightness by a signed fraction step.
static void adjustLights(int ch, float dir) {
    if (ch < 0 || ch >= PCA9685_NUM_CH) return;
    StateLock lk(g_state.mtx_aux);
    if (!lk.ok()) return;
    int span = SERVO_MAX_US - SERVO_MIN_US;
    int step = (int)(g_params.lights_step * span);
    int cur = g_state.aux.servo_us[ch];
    if (cur == 0) cur = SERVO_MIN_US;
    cur = constrain(cur + (int)(dir * step), SERVO_MIN_US, SERVO_MAX_US);
    g_state.aux.servo_us[ch] = (uint16_t)cur;
    g_state.aux.dirty = true;
}

// --- pilot gain (runtime, stepped by the gain buttons) -----------------------
// Lazily adopts JS_GAIN_DEFAULT on first use so the param remains the power-on value.
static void setGain(float g);

float pilotGain() {
    if (s_gain_live <= 0.0f) {
        float d = g_params.js_gain_default;
        s_gain_live = (d > 0.0f) ? constrain(d, GAIN_MIN, GAIN_MAX) : 1.0f;
    }
    return s_gain_live;
}

static void setGain(float g) {
    s_gain_live = constrain(g, GAIN_MIN, GAIN_MAX);
    char b[32];
    snprintf(b, sizeof(b), "Gain %d%%", (int)(s_gain_live * 100.0f + 0.5f));
    mav_stream::sendStatusText(MAV_SEVERITY_INFO, b);   // so a button press is visible
}

static void adjustGain(float delta) { setGain(pilotGain() + delta); }

// Run one joystick button function (called on button press edge).
static void runButtonFunction(int func) {
    switch (func) {
        case JS_ARM:    dispatchArmingCommand(true); break;
        case JS_DISARM: dispatchArmingCommand(false); break;
        case JS_ARM_TOGGLE: {
            bool armed;
            {
                StateLock lk(g_state.mtx_control);
                if (!lk.ok()) break;
                armed = g_state.control.armed;
            }
            dispatchArmingCommand(!armed);
            break;
        }
        case JS_MODE_MANUAL:      setMode((uint8_t)FlightMode::MANUAL); mav_stream::sendHeartbeatNow(); break;
        case JS_MODE_STABILIZE:   setMode((uint8_t)FlightMode::STABILIZE); mav_stream::sendHeartbeatNow(); break;
        case JS_MODE_DEPTH_HOLD:  setMode((uint8_t)FlightMode::DEPTH_HOLD); mav_stream::sendHeartbeatNow(); break;
        case JS_MODE_ACRO:        setMode((uint8_t)FlightMode::ACRO); mav_stream::sendHeartbeatNow(); break;
        case JS_MODE_SURFACE:     setMode((uint8_t)FlightMode::SURFACE); mav_stream::sendHeartbeatNow(); break;
        case JS_MODE_AUTO:        setMode((uint8_t)FlightMode::AUTO); mav_stream::sendHeartbeatNow(); break;
        case JS_GAIN_INC:         adjustGain(+GAIN_STEP); break;
        case JS_GAIN_DEC:         adjustGain(-GAIN_STEP); break;
        case JS_GAIN_TOGGLE:      setGain(pilotGain() > (GAIN_LOW + GAIN_HIGH) * 0.5f
                                              ? GAIN_LOW : GAIN_HIGH); break;
        case JS_LIGHTS1_BRIGHTER: adjustLights(PCA_LIGHTS1_CH, +1.0f); break;
        case JS_LIGHTS1_DIMMER:   adjustLights(PCA_LIGHTS1_CH, -1.0f); break;
        case JS_RELAY1_ON:        setRelay(0, 1); break;
        case JS_RELAY1_OFF:       setRelay(0, 0); break;
        case JS_RELAY1_TOGGLE:    setRelay(0, -1); break;
        case JS_RELAY2_ON:        setRelay(1, 1); break;
        case JS_RELAY2_OFF:       setRelay(1, 0); break;
        case JS_RELAY2_TOGGLE:    setRelay(1, -1); break;
        default: break;   // unhandled / none
    }
}

static bool setArmed(bool armed) {
    StateLock lk(g_state.mtx_control);
    if (!lk.ok() || (armed && g_state.control.failsafe_surface)) return false;
    if (g_state.control.armed != armed) {
        g_state.control.pilot_source_valid = false;
        g_state.control.sp_stamp_ms = 0;
        g_state.control.sp_roll = g_state.control.sp_pitch = g_state.control.sp_yaw = 0;
        g_state.control.sp_throttle = g_state.control.sp_forward = g_state.control.sp_lateral = 0;
    }
    g_state.control.armed = armed;
    if (!armed) g_state.control.mv_retired_seq = g_state.control.mv_seq;
    if (!armed) g_state.control.manoeuvre.finish(MoveOutcome::CANCELLED, ManoeuvreReason::DISARM);
    return true;
}

static uint8_t dispatchArmingCommand(bool arm) {
    if (arm) {
        const char* reason = nullptr;
        if (!arming::canArm(&reason)) {
            char buf[50];
            snprintf(buf, sizeof(buf), "PreArm: %s", reason ? reason : "check failed");
            mav_stream::sendStatusText(MAV_SEVERITY_ERROR, buf);
            return MAV_RESULT_FAILED;
        }
    }
    if (!setArmed(arm)) {
        mav_stream::sendStatusText(MAV_SEVERITY_WARNING, "Arm/disarm state busy, retry");
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    mav_stream::sendStatusText(MAV_SEVERITY_INFO, arm ? "SROT: Armed" : "SROT: Disarmed");
    mav_stream::sendHeartbeatNow();
    return MAV_RESULT_ACCEPTED;
}

// Source of the in-flight COMMAND_LONG/INT (captured before dispatch) so a
// long-running command (SROT_MOVE) can address its progress ACKs back to the sender.
static uint8_t s_cmd_src_sys = 0, s_cmd_src_comp = 0;

// A single retained ticket prevents a later service command from losing its predecessor's ACK.
static uint8_t startManoeuvre(uint16_t command, float request_p1) {
    if (!isfinite(request_p1)) return MAV_RESULT_DENIED;
    const bool pattern = command == MAV_CMD_USER_4;
    const float primary = request_p1 > 0 ? request_p1
                        : pattern ? g_params.headroom_depth : g_params.stunt_spin_cnt;
    if (!isfinite(primary) || primary <= 0 || (!pattern && !isfinite(primary * 360)))
        return MAV_RESULT_DENIED;
    {
        StateLock lk(g_state.mtx_control);
        if (!lk.ok()) return MAV_RESULT_TEMPORARILY_REJECTED;
        const auto& ticket = g_state.control.manoeuvre;
        if (ticket.pending) {
            if (ticket.command == command && ticket.source_system == s_cmd_src_sys &&
                ticket.source_component == s_cmd_src_comp && ticket.request_p1 == request_p1)
                return MAV_RESULT_IN_PROGRESS;
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }
    }
    const uint8_t depth_gate = manoeuvreDepthGate(pattern ? primary : g_params.headroom_depth);
    if (depth_gate != MAV_RESULT_ACCEPTED) return depth_gate;
    StateLock lk(g_state.mtx_control);
    if (!lk.ok()) return MAV_RESULT_TEMPORARILY_REJECTED;
    auto& control = g_state.control;
    auto& ticket = control.manoeuvre;
    if (ticket.pending) return MAV_RESULT_TEMPORARILY_REJECTED;
    const bool flight_mode = control.mode == FlightMode::MANUAL || control.mode == FlightMode::ACRO ||
                             control.mode == FlightMode::STABILIZE || control.mode == FlightMode::DEPTH_HOLD;
    if (!control.armed || control.kill_inhibit || control.failsafe_surface ||
        control.autotune_active || !flight_mode) {
        mav_stream::queueStatusText(MAV_SEVERITY_WARNING,
            !control.armed ? "Manoeuvre refused: arm first"
            : control.kill_inhibit ? "Manoeuvre refused: thruster power inhibited"
            : control.failsafe_surface ? "Manoeuvre refused: failsafe surfacing"
            : "Manoeuvre refused: select a piloting mode");
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    uint32_t seq = ticket.seq + 1;
    if (!seq) ++seq;
    ticket = ManoeuvreCommand{};
    ticket.seq = seq;
    ticket.admitted_ms = millis();
    ticket.command = command;
    ticket.source_system = s_cmd_src_sys;
    ticket.source_component = s_cmd_src_comp;
    ticket.request_p1 = request_p1;
    ticket.mode = pattern ? FlightMode::PATTERN : FlightMode::STUNT;
    ticket.pending = true;
    control.mode = ticket.mode;
    if (pattern) {
        control.pattern_step = PatternStep::TURN_360;
        control.pattern_return_depth = primary;
    } else {
        control.stunt_axis = command == MAV_CMD_USER_1 ? StuntAxis::YAW
                           : command == MAV_CMD_USER_2 ? StuntAxis::PITCH : StuntAxis::ROLL;
        control.stunt_target_deg = primary * 360;
        control.stunt_done_deg = control.stunt_progress = 0;
    }
    return MAV_RESULT_IN_PROGRESS;
}

// The relay tune takes every axis. It starts from a mode a person is flying, never over a
// move, a pattern or a surfacing: whoever commanded those would only see them cancelled.
static bool relayTuneMayStart(const ControlState& control) {
    if (control.failsafe_surface || control.manoeuvre.pending) return false;
    switch (control.mode) {
        case FlightMode::AUTO:
        case FlightMode::PATTERN:
        case FlightMode::STUNT:
        case FlightMode::SURFACE: return false;
        default: return true;
    }
}

// --- command dispatch --------------------------------------------------------
// MAVLink transports selectors as floats. Validate the original value before
// narrowing: truncating 9.9 to channel 9 can actuate a different physical output,
// and converting a huge finite float to an integer is outside the cast's domain.
static bool integerInRange(float value, int first, int last) {
    return isfinite(value) && value >= (float)first && value <= (float)last &&
           floorf(value) == value;
}

// p[0..6] = param1..param7.
static uint8_t dispatchCommand(uint16_t command, const float p[7]) {
    // Reject non-finite parameters up front, for EVERY command. This is the single
    // choke point where GCS/companion floats enter the vehicle, and Arduino's
    // constrain() cannot stop a NaN: it is built from < and >, both of which are false
    // against NaN, so `constrain(NaN, -1, 1)` returns NaN unchanged. A NaN that reached
    // DO_MOTOR_TEST's throttle propagated all the way to `(int16_t)NaN` in
    // mixer::oneToDshot() — an undefined cast producing an arbitrary DShot value on an
    // armed thruster. Guarding here fixes the whole class rather than one command.
    //
    // Safe to apply blanket: no command this firmware implements uses NaN as a
    // meaningful "leave unchanged" sentinel (some ArduPilot NAV/REPOSITION commands do,
    // and none of those are implemented here). Revisit if one is ever added.
    for (int i = 0; i < 7; ++i) {
        if (!isfinite(p[i])) {
            mav_stream::sendStatusText(MAV_SEVERITY_WARNING, "Command rejected: non-finite param");
            return MAV_RESULT_DENIED;
        }
    }
    switch (command) {
        case MAV_CMD_COMPONENT_ARM_DISARM:
            return dispatchArmingCommand(p[0] > 0.5f);

        case MAV_CMD_DO_SET_MODE: {
            if (!integerInRange(p[1], 0, UINT8_MAX)) return MAV_RESULT_DENIED;
            const uint8_t result = setMode((uint32_t)p[1]);
            if (result == MAV_RESULT_ACCEPTED) mav_stream::sendHeartbeatNow();
            return result;
        }

        case MAV_CMD_SROT_MOVE: {
            // High-level Jetson move. p1=type(0..9) p2=primary p3=speed|yawrate
            //   p4=turn submode | arc yawrate  p5=timeout_s  p6=request token (0 = none).
            //   p7=DIST on surge: degrees the leg turns through (0 = straight).
            //   Auto-enters AUTO; preempts.
            //   Braking is on-board. See COMPANION_COMMS.md.  (wire type + 1 = movement::Type)
            constexpr int last_wire_type =
#ifdef SROT_DISTANCE_CONTROL
#ifdef SROT_FUSED_DISTANCE
                SROT_MOVE_PATH_WIRE;
#else
                SROT_MOVE_DIST_WIRE;
#endif
#else
                SROT_MOVE_MAX_STANDARD_WIRE;
#endif
            if (!integerInRange(p[0], 0, last_wire_type)) return MAV_RESULT_DENIED;
            const int wire = (int)p[0];
            if (wire == 4 && p[3] != 0.0f && p[3] != 1.0f) return MAV_RESULT_DENIED;
            // A param6 that is neither 0 nor a token would be answered without one.
            const int32_t token = srotMoveToken(p[5]);
            if (p[5] != 0.0f && token == 0) return MAV_RESULT_DENIED;
            // Validate before publishing a request or converting seconds/counts.
            if (p[4] < 0.0f || p[4] > SROT_MOVE_MAX_DURATION_S) return MAV_RESULT_DENIED;
            switch (wire) {
                case 0: case 1: case 2: case 3: case 9:
                    if (p[1] < 0.0f || p[1] > SROT_MOVE_MAX_DURATION_S ||
                        p[2] < 0.0f || p[2] > 1.0f ||
                        (wire == 9 && fabsf(p[3]) > SROT_MOVE_MAX_YAW_RATE_DPS))
                        return MAV_RESULT_DENIED;
                    break;
                case 4:
                    if (fabsf(p[1]) > SROT_MOVE_MAX_TURN_DEG || p[2] < 0.0f ||
                        p[2] > SROT_MOVE_MAX_YAW_RATE_DPS || (p[2] > 0.0f && p[2] <= 1.0f))
                        return MAV_RESULT_DENIED;
                    break;
                case 5:
                    if (p[1] < 0.0f || p[1] > SROT_MOVE_MAX_DEPTH_M) return MAV_RESULT_DENIED;
                    break;
                case 7:
                    if (p[1] < 0.0f || p[1] > SROT_MOVE_MAX_DURATION_S) return MAV_RESULT_DENIED;
                    break;
                case 8:
                    if (!integerInRange(p[1], 1, SROT_MOVE_MAX_STYLE_COUNT)) return MAV_RESULT_DENIED;
                    break;
                default:
                    break;
            }
            bool admitted = false;
            bool tracking_busy = false;
            bool kill_inhibited = false;
            bool companion_heartbeat_missing = false;
#ifdef SROT_DISTANCE_CONTROL
            const bool measured = wire == SROT_MOVE_DIST_WIRE;
#ifdef SROT_FUSED_DISTANCE
            if (measured && mixer::activeFrameClass() != frames::CLASS_ARATI7 &&
                mixer::activeFrameClass() != frames::CLASS_ARATI) {
                mav_stream::sendStatusText(MAV_SEVERITY_WARNING, "DIST needs seven-thruster frame 3 or 4");
                return MAV_RESULT_DENIED;
            }
#endif
            if (measured && (p[1] == 0 || fabsf(p[1]) > SROT_DIST_MAX_M ||
                             p[2] <= 0 || p[2] > SROT_DIST_MAX_SPEED_MPS ||
                             !integerInRange(p[3], 0, 1) ||
                             p[4] <= 0 || p[4] > SROT_DIST_MAX_TIMEOUT_S)) {
                return MAV_RESULT_DENIED;
            }
#ifdef SROT_FUSED_DISTANCE
            // p7: the turn over a surge leg, degrees. No tighter than a hull can follow.
            if (measured && p[6] != 0 &&
                (p[3] != 0 || fabsf(p[6]) > SROT_MOVE_MAX_TURN_DEG ||
                 fabsf(p[6]) * p[2] > SROT_DIST_MAX_CURVE_DPS * fabsf(p[1]))) {
                return MAV_RESULT_DENIED;
            }
#else
            if (measured && p[6] != 0) return MAV_RESULT_DENIED;
#endif
#ifdef SROT_FUSED_DISTANCE
            // Fly to a seen thing. Only moving over the floor needs its speed and the frame it is learnt on.
            const bool target = wire == SROT_MOVE_TARGET_WIRE;
            if (target && (!integerInRange(p[3], 1, 6) || !target_leg::allowed(int(p[3]), p[1]) ||
                           p[1] > SROT_DIST_MAX_M || p[2] <= 0 || p[2] > SROT_DIST_MAX_SPEED_MPS ||
                           p[4] <= 0 || p[4] > SROT_DIST_MAX_TIMEOUT_S || !integerInRange(p[6], 0, 255)))
                return MAV_RESULT_DENIED;
            const bool target_flies = target && int(p[3]) != target_leg::TURN;
            if (target_flies && mixer::activeFrameClass() != frames::CLASS_ARATI7 &&
                mixer::activeFrameClass() != frames::CLASS_ARATI) {
                mav_stream::sendStatusText(MAV_SEVERITY_WARNING, "TARGET needs seven-thruster frame 3 or 4");
                return MAV_RESULT_DENIED;
            }
            // Swim the line that was uploaded, and no other.
            const bool path = wire == SROT_MOVE_PATH_WIRE;
            if (path) {
                static path_leg::Points line;            // this task's alone
                if (!integerInRange(p[1], 1, path_leg::MOST) || !integerInRange(p[3], 0, 6) || (int(p[3]) & 3) == 3 || p[2] <= 0 || p[2] > SROT_DIST_MAX_SPEED_MPS ||
                    p[4] <= 0 || p[4] > SROT_MOVE_MAX_DURATION_S || !integerInRange(p[6], 0, 65520)) return MAV_RESULT_DENIED;
                if (mixer::activeFrameClass() != frames::CLASS_ARATI7 && mixer::activeFrameClass() != frames::CLASS_ARATI) {
                    mav_stream::sendStatusText(MAV_SEVERITY_WARNING, "PATH needs seven-thruster frame 3 or 4");
                    return MAV_RESULT_DENIED;
                }
                if (!mission::path(unsigned(p[1]), uint32_t(p[6]), line)) {
                    mav_stream::sendStatusText(MAV_SEVERITY_WARNING, "PATH: the line on board is not the one asked for");
                    return MAV_RESULT_DENIED;
                }
                movement::offerPath(line);
            }
#else
            const bool target = false, target_flies = false, path = false;
#endif
            bool waiting_for_distance = false;
            const uint64_t now_us = esp_timer_get_time();
#endif
            {
                StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(5));
                if (lk.ok() && token && token == g_state.control.mv_token &&
                    s_cmd_src_sys == g_state.control.mv_src_sys &&
                    s_cmd_src_comp == g_state.control.mv_src_comp) {
                    // A transport retry is the same request. Keep the original deadline
                    // and progress. The reply path replays a retained terminal result.
                    return MAV_RESULT_IN_PROGRESS;
                }
                if (lk.ok() && g_state.control.kill_inhibit) kill_inhibited = true;
                if (lk.ok() && !kill_inhibited && g_state.control.armed && !g_state.control.failsafe_surface &&
                    g_state.control.mode != FlightMode::SURFACE) {
                    auto& c = g_state.control;
                    if (g_params.fs_gcs_enable > 0 && companionSource(s_cmd_src_sys, s_cmd_src_comp) &&
                        !companionLinkOk()) {
                        companion_heartbeat_missing = true;
                    } else if (c.mv_seq != c.mv_tracked_seq) {
                        tracking_busy = true;
                    } else
#ifdef SROT_DISTANCE_CONTROL
                    if ((measured || target_flies || path) && ((c.mode != FlightMode::DEPTH_HOLD &&
                                      c.mode != FlightMode::POS_HOLD) ||
                                     !c.companion_velocity.fresh(now_us))) {
                        waiting_for_distance = true;
                    } else
#endif
                    {
                        // Freeze this result at admission. The new move may finish
                        // before the comms tracker can send the predecessor's reply.
                        c.mv_displaced_seq = c.mv_seq;
                        c.mv_displaced_outcome = c.mv_done_seq == c.mv_seq
                            ? c.mv_done_outcome : MoveOutcome::CANCELLED;
                        c.manoeuvre.finish(MoveOutcome::CANCELLED, ManoeuvreReason::MODE_CHANGE);
                        if (c.mode != FlightMode::AUTO) c.mv_return_pos_hold = c.mode == FlightMode::POS_HOLD;
                        c.mode        = FlightMode::AUTO;
                        c.mv_type     = (uint8_t)(wire + 1);
                        c.mv_primary  = p[1];
                        c.mv_speed    = p[2];
#ifdef SROT_DISTANCE_CONTROL
                        c.mv_submode  = target || path ? uint8_t(p[3]) : ((wire == 4 || measured) && p[3] == 1.0f) ? 1u : 0u;
#else
                        c.mv_submode  = (wire == 4 && p[3] == 1.0f) ? 1u : 0u;
#endif
#ifdef SROT_DISTANCE_CONTROL
                        c.mv_aux      = measured || target ? p[6] : p[3];
#else
                        c.mv_aux      = p[3];
#endif
                        c.mv_timeout  = p[4];
                        c.mv_src_sys  = s_cmd_src_sys;
                        c.mv_src_comp = s_cmd_src_comp;
                        c.mv_token    = token;
                        if (++c.mv_seq == 0) ++c.mv_seq;
                        admitted = true;
                    }
                }
            } // release before snapshot()/UART; neither may run under mtx_control
#ifdef SROT_DISTANCE_CONTROL
            if (waiting_for_distance) {
                mav_stream::sendStatusText(MAV_SEVERITY_WARNING,
                                           path ? "PATH needs DEPTH_HOLD and fresh velocity"
                                           : target_flies ? "TARGET needs DEPTH_HOLD and fresh velocity"
                                                        : "DIST needs DEPTH_HOLD and fresh velocity");
                return MAV_RESULT_DENIED;
            }
#endif
            if (!admitted) {
                mav_stream::sendStatusText(MAV_SEVERITY_WARNING,
                    kill_inhibited ? "SROT_MOVE refused: thruster power inhibited"
                    : companion_heartbeat_missing ? "SROT_MOVE needs a fresh companion heartbeat"
                    : tracking_busy ? "SROT_MOVE refused: previous request pending"
                                    : "SROT_MOVE refused: arm first / state busy");
                return MAV_RESULT_TEMPORARILY_REJECTED;
            }
            mav_stream::sendHeartbeatNow();             // reflect AUTO immediately
            return MAV_RESULT_IN_PROGRESS;              // progress ACKs stream until done
        }

        case MAV_CMD_DO_MOTOR_TEST: {
            // Standard MAV_CMD_DO_MOTOR_TEST: p1=motor (1-based), p2=throttle type
            //   (0=percent 0..100, 1=raw PWM µs, 2=pilot→reject), p3=throttle.
            //   p4/p5 ignored; timeout is a ≥2 Hz keep-alive (auto-disarm on gap).
            //   Motors must be ARMED.
            if (!integerInRange(p[0], 1, NUM_THRUSTERS)) return MAV_RESULT_DENIED;
            int8_t motor = (int8_t)((int)p[0] - 1);
            int    ttype = (int)p[1];
            if (motor < 0 || motor >= NUM_THRUSTERS) return MAV_RESULT_DENIED;
            if (!(mixer::activeOutputMask() & (1u << motor))) return MAV_RESULT_DENIED;
            if (ttype == 2) {   // MOTOR_TEST_THROTTLE_PILOT — not supported
                mav_stream::sendStatusText(MAV_SEVERITY_WARNING, "bad throttle type");
                return MAV_RESULT_DENIED;
            }
            bool armed;
            {
                StateLock lk(g_state.mtx_control);
                if (!lk.ok()) return MAV_RESULT_TEMPORARILY_REJECTED;
                if (g_state.control.failsafe_surface ||
                    g_state.control.kill_inhibit ||
                    (g_state.control.mode != FlightMode::MANUAL &&
                     g_state.control.mode != FlightMode::STABILIZE))
                    return g_state.control.kill_inhibit ? MAV_RESULT_TEMPORARILY_REJECTED
                                                        : MAV_RESULT_DENIED;
                armed = g_state.control.armed;
            }
            if (!armed) {
                mav_stream::sendStatusText(MAV_SEVERITY_WARNING, "Arm motors before testing motors.");
                return MAV_RESULT_FAILED;
            }
            // Normalize to −1..1 for the mixer/DShot mapping.
            float thr;
            if (ttype == 1) thr = ((float)p[2] - 1500.0f) / 400.0f;  // PWM µs (1100..1900) → −1..1
            else            thr = p[2] / 100.0f;                     // percent 0..100 → 0..1
            StateLock lk(g_state.mtx_thrusters);
            if (!lk.ok()) return MAV_RESULT_TEMPORARILY_REJECTED;
            {
                g_state.thrusters.test_override = true;
                g_state.thrusters.test_motor = motor;
                g_state.thrusters.test_throttle = constrain(thr, -1.0f, 1.0f);
                // Keep-alive window: the GCS resends at >=2 Hz; expire (and auto-disarm)
                // once it stops. Honour param4 (timeout seconds) instead of a flat 600 ms —
                // Bondor asks for 1 s while refreshing every 300 ms, so only ~2 refreshes
                // fit in a 600 ms window and ONE late/dropped packet chopped the test
                // mid-press (the Pico then forces DShot 0, which reads as a wobble).
                // Floor keeps a 0/absent param safe; ceiling stops a stale test holding
                // the vehicle armed indefinitely.
                uint32_t win = (p[3] > 0.0f) ? (uint32_t)(p[3] * 1000.0f) : 600u;
                if (win < 600u)  win = 600u;
                if (win > 3000u) win = 3000u;
                g_state.thrusters.test_expire_ms = millis() + win;
            }
            return MAV_RESULT_ACCEPTED;
        }

        case MAV_CMD_PREFLIGHT_CALIBRATION: {
            // ArduPilot param semantics:
            //   p1=1 gyro, p2=1 mag, p3=1 baro, p4=1 radio(ignored),
            //   p5=1 full accel (6-point), p5=2/4 quick LEVEL (AHRS trim).
            //
            // DISARMED ONLY. Every one of these assumes a vehicle at rest, and on an armed
            // one they write a wrong reference into live control: BARO_ZERO at depth makes
            // that depth "0 m", so the failsafe's surface-then-disarm logic disarms AT DEPTH;
            // a gyro or level cal averages the vehicle's own motion into the offsets.
            CalRoutine r = CalRoutine::NONE;
            if (p[0] == 1) r = CalRoutine::GYRO;
            else if (p[1] == 1) r = CalRoutine::MAG;
            else if (p[2] == 1) r = CalRoutine::BARO_ZERO;
            else if (p[4] == 1) r = CalRoutine::ACCEL_6PT;
            else if (p[4] == 2 || p[4] == 4) r = CalRoutine::LEVEL;
            return startSensorCalibration(r);
        }

        case MAV_CMD_ACCELCAL_VEHICLE_POS: {
            int pos = (int)p[0];                 // 1..6 (LEVEL..BACK)
            if (pos < 1 || pos > 6) return MAV_RESULT_DENIED;
            bool applied = false;
            { StateLock lk(g_state.mtx_cal);
              if (lk.ok()) { g_state.cal.step = (uint8_t)(pos - 1); applied = true; } }
            // Do NOT ACK success when nothing changed. This used to always return ACCEPTED,
            // including on an out-of-range position or a missed lock — so the GCS's accel-cal
            // wizard advanced its step while the vehicle stayed on the previous face, and the
            // two silently desynced for the rest of the calibration.
            if (!applied) return MAV_RESULT_TEMPORARILY_REJECTED;
            if (pos < 6) sendAccelPrompt(pos + 1);   // prompt next face
            return MAV_RESULT_ACCEPTED;
        }

        case MAV_CMD_DO_START_MAG_CAL:
            return startSensorCalibration(CalRoutine::MAG);

        case MAV_CMD_PREFLIGHT_STORAGE:
            // ArduPilot convention: param1 1 = write, 2 = reset all params to defaults.
            if (p[0] == 2) {
                // Recovery path when a stored value is wrong and you don't want to
                // reflash (e.g. a stale RPM_LOOP=0 frozen in by a MOTOR_TUNE saveAll).
                //
                // DISARMED ONLY. The reset is LIVE: every gain, FRAME_REVERSE and each
                // MOT_n_DIR (plus the learned motor directions below) change under a running
                // controller — on this hull FRAME_REVERSE=1, so a reset mid-dive inverts every
                // axis in one step. A save (p1=1) stays allowed: it changes nothing live.
                { const uint8_t g = disarmedGate("Param reset");
                  if (g != MAV_RESULT_ACCEPTED) return g; }
                params::resetAllToDefaults();
                // Also clear the SEPARATE per-motor direction learned by MOTOR_DETECT.
                // It multiplies with MOT_n_DIRECTION, so a bad bench detect (gyro reads
                // noise out of water) silently cancels the operator's parameter change and
                // looks like "the direction parameter does nothing". Reset both together.
                { StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(5));
                  if (lk.ok()) {
                      for (int i = 0; i < NUM_THRUSTERS; ++i) g_state.cal.motor_dir[i] = 1;
                      g_state.cal.persist_pending = true;
                  } }
                mav_stream::sendStatusText(MAV_SEVERITY_WARNING,
                                           "Params + motor directions reset to defaults");
                return MAV_RESULT_ACCEPTED;
            }
            // Defer both flash writes to update() (serviced this same Core-0 task).
            // Only on an actual WRITE request (param1 == 1). This used to also fire the
            // calibration flash write for param1 == 0 ("read"), i.e. burning an NVS write
            // cycle on a command that asked for nothing — pointless wear on a namespace the
            // code elsewhere notes is already tight.
            if (p[0] == 1) {
                {
                    StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(5));
                    if (!lk.ok()) return MAV_RESULT_TEMPORARILY_REJECTED;
                    g_state.cal.persist_pending = true;
                }
                params::requestSaveAll();
                if (!params::persistenceAllowed())
                    mav_stream::sendStatusText(MAV_SEVERITY_INFO,
                                               "Params save queued until disarmed");
            }
            return MAV_RESULT_ACCEPTED;

        case MAV_CMD_DO_SET_SERVO: {
            if (!integerInRange(p[0], 1, PCA9685_NUM_CH)) return MAV_RESULT_DENIED;
            int ch = (int)p[0] - 1;            // channel (1-based in MAVLink)
            if (ch < 0 || ch >= PCA9685_NUM_CH) return MAV_RESULT_DENIED;
            // Checked before the cast: 70000 became 4464 us, and a negative or NaN width
            // is undefined. 0 hands a servo back to its trim. A switch reads it as a level.
            const bool is_switch = (int)g_params.servo_role[ch] == 2;
            if (!isfinite(p[1]) || (!is_switch && p[1] != 0.0f &&
                                    (p[1] < SERVO_US_MIN || p[1] > SERVO_US_MAX)))
                return MAV_RESULT_DENIED;
            StateLock lk(g_state.mtx_aux);
            if (!lk.ok()) return MAV_RESULT_TEMPORARILY_REJECTED;
            // A role-2 (MOSFET/switch) channel has no pulse width — Task_UI_Status forces
            // servo_us to 0 for it and drives it from switch_on. So writing servo_us here
            // did nothing, and DO_SET_RELAY could not reach it either: relay INSTANCE n maps
            // to the fixed channel PCA_RELAY_BASE_CH + n, i.e. only channels 9-16. A channel
            // in the 1-8 range set to on/off was therefore addressable by NEITHER command.
            //
            // Treat the pulse width as a level for those channels: >= 1500 us = ON. That
            // makes every channel reachable by its own channel number whatever its role,
            // which is the intuitive thing, and leaves DO_SET_RELAY (and the joystick relay
            // buttons that share its mapping) working exactly as before.
            if (is_switch) {
                g_state.aux.switch_on[ch] = (p[1] >= 1500.0f);
            } else {
                g_state.aux.servo_us[ch] = (uint16_t)p[1];
            }
            g_state.aux.dirty = true;
            return MAV_RESULT_ACCEPTED;
        }

        case MAV_CMD_DO_SET_RELAY: {
            // param1 = relay INSTANCE (0-based) → PCA switch channel, matching the
            // joystick relay-button mapping (setRelay uses PCA_RELAY_BASE_CH + idx).
            if (!integerInRange(p[0], 0, PCA9685_NUM_CH-PCA_RELAY_BASE_CH-1))
                return MAV_RESULT_DENIED;
            int ch = PCA_RELAY_BASE_CH + (int)p[0];
            if (ch < 0 || ch >= PCA9685_NUM_CH) return MAV_RESULT_DENIED;
            StateLock lk(g_state.mtx_aux);
            if (lk.ok()) { g_state.aux.switch_on[ch] = (p[1] > 0.5f); g_state.aux.dirty = true; }
            return MAV_RESULT_ACCEPTED;
        }

        case MAV_CMD_USER_1:
        case MAV_CMD_USER_2:
        case MAV_CMD_USER_3:
        case MAV_CMD_USER_4:
            return startManoeuvre(command, p[0]);

        case MAV_CMD_USER_5: {  // start relay auto-tune
            StateLock lk(g_state.mtx_control);
            if (!lk.ok()) return MAV_RESULT_TEMPORARILY_REJECTED;
            if (!g_state.control.armed || !relayTuneMayStart(g_state.control))
                return MAV_RESULT_DENIED;
            g_state.control.autotune_active = true;
            return MAV_RESULT_ACCEPTED;
        }

        case MAV_CMD_SET_MESSAGE_INTERVAL:
            // p1 = msgid, p2 = interval µs (>0 set, 0 default, <0 disable). The companion's
            // whole loop rate ceiling was this command's absence.
            return mav_stream::setMessageInterval((uint32_t)p[0], (int32_t)p[1])
                   ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED;

        case MAV_CMD_GET_MESSAGE_INTERVAL: {
            // Reply in the ACK's param field is not a thing, so answer the way ArduPilot
            // does: emit the current value as a MESSAGE_INTERVAL message.
            uint32_t id = (uint32_t)p[0];
            mavlink_message_t m;
            mavlink_msg_message_interval_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
                                              (uint16_t)id, mav_stream::getMessageInterval(id));
            mav::tx(m);
            return MAV_RESULT_ACCEPTED;
        }

        case MAV_CMD_REQUEST_MESSAGE:
            if (!integerInRange(p[0], 0, 16777215)) return MAV_RESULT_DENIED;
            if (p[0] == (float)MAVLINK_MSG_ID_STATUSTEXT) {
                announceBoot();   // retain the existing explicit boot-banner request
                return MAV_RESULT_ACCEPTED;
            }
            return mav_stream::requestMessage((uint32_t)p[0]);

        case MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES:
            mav_stream::sendAutopilotVersion();
            return MAV_RESULT_ACCEPTED;

        case MAV_CMD_SROT_FLARE_ORDER: {
            // Accepted armed or disarmed: it stores a sequence and actuates nothing. Arrives
            // over LoRa from the ground station during a run; see comms/flare_order.h.
            const uint32_t digits = flare_order::pack(p);
            if (!digits) {
                mav_stream::sendStatusText(MAV_SEVERITY_WARNING, "FLARE ORDER rejected: bad params");
                return MAV_RESULT_DENIED;
            }
            const uint16_t nonce = (uint16_t)p[6];
            flare_order::latch(digits, nonce, s_received_ms);
            char buf[50];
            snprintf(buf, sizeof(buf), "FLARE ORDER %lu nonce %u", (unsigned long)digits, nonce);
            mav_stream::sendStatusText(MAV_SEVERITY_NOTICE, buf);
            return MAV_RESULT_ACCEPTED;
        }

        case MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN:
            // param1: 1 = reboot autopilot, 3 = reboot to bootloader.
            if ((int)p[0] == 1 || (int)p[0] == 3) {
                // DISARMED ONLY. A restart drops every thruster mid-water and comes back
                // disarmed in MANUAL at an unknown depth; the operator disarms first.
                { const uint8_t g = disarmedGate("Reboot");
                  if (g != MAV_RESULT_ACCEPTED) return g; }
                ackCommand(command, MAV_RESULT_ACCEPTED, s_cmd_src_sys, s_cmd_src_comp);      // ack now — restart never returns
                mav_stream::sendStatusText(MAV_SEVERITY_INFO, "SROT: rebooting");
                MAVLINK_SERIAL.flush();
                vTaskDelay(pdMS_TO_TICKS(200));
                ESP.restart();
            }
            return MAV_RESULT_DENIED;

        case 31021: { // SROT Bar30 service check. No calibration or NVS write.
            if (p[0] != 30) return MAV_RESULT_DENIED;
            for (int i = 1; i < 7; ++i) if (p[i] != 0) return MAV_RESULT_DENIED;
            const uint8_t gate = disarmedGate("Bar30 check");
            if (gate != MAV_RESULT_ACCEPTED) return gate;
            return bar30::queueCheck(millis()) ? MAV_RESULT_ACCEPTED : MAV_RESULT_TEMPORARILY_REJECTED;
        }

        default:
            return MAV_RESULT_UNSUPPORTED;
    }
}

// --- message handlers --------------------------------------------------------
static void onCommandLong(const mavlink_message_t& msg) {
    mavlink_command_long_t c;
    mavlink_msg_command_long_decode(&msg, &c);
    if ((c.target_system != 0 && c.target_system != MAV_SYSTEM_ID) ||
        (c.target_component != 0 && c.target_component != MAV_COMPONENT_ID)) return;
    if (c.command == MAV_CMD_SROT_MOVE &&
        mav_stream::repeatMoveAck(msg.sysid, msg.compid, srotMoveToken(c.param6))) return;
    if (c.confirmation && mav_stream::repeatManoeuvreAck(msg.sysid, msg.compid, c.command, c.param1)) return;
    s_cmd_src_sys = msg.sysid; s_cmd_src_comp = msg.compid;
    float p[7] = { c.param1, c.param2, c.param3, c.param4, c.param5, c.param6, c.param7 };
    uint8_t res = dispatchCommand(c.command, p);
    ackRequest(msg, res);
}

static void onCommandInt(const mavlink_message_t& msg) {
    mavlink_command_int_t c;
    mavlink_msg_command_int_decode(&msg, &c);
    if ((c.target_system != 0 && c.target_system != MAV_SYSTEM_ID) ||
        (c.target_component != 0 && c.target_component != MAV_COMPONENT_ID)) return;
    if (c.command == MAV_CMD_SROT_MOVE &&
        mav_stream::repeatMoveAck(msg.sysid, msg.compid, srotMoveToken((float)c.y))) return;
    s_cmd_src_sys = msg.sysid; s_cmd_src_comp = msg.compid;
    float p[7] = { c.param1, c.param2, c.param3, c.param4,
                   (float)c.x, (float)c.y, c.z };
    uint8_t res = dispatchCommand(c.command, p);
    ackRequest(msg, res);
}

static void onParamSet(const mavlink_message_t& msg) {
    mavlink_param_set_t ps;
    mavlink_msg_param_set_decode(&msg, &ps);
    if ((ps.target_system != 0 && ps.target_system != MAV_SYSTEM_ID) ||
        (ps.target_component != 0 && ps.target_component != MAV_COMPONENT_ID)) return;
    char name[17];
    strncpy(name, ps.param_id, 16);
    name[16] = '\0';
    // Reject non-finite values here too. dispatchCommand() guards COMMAND_LONG/INT, but
    // PARAM_SET is a separate entry point with its own path into params::set() — and a NaN
    // reaching it is not harmless: the skip-if-already-stored compare in set() reads an
    // ABSENT key back as the NAN sentinel, so a NaN write would match, take the skip branch,
    // and report persisted=true for a key that was never written at all. It would then
    // silently revert to its compiled default on the next boot.
    if (!isfinite(ps.param_value)) {
        mav_stream::sendStatusText(MAV_SEVERITY_WARNING, "PARAM_SET rejected: non-finite value");
        return;
    }
    if (strcmp(name, hull_pressure_gauge::PARAM_NAME) == 0) {
        if (disarmedGate("Hull gauge zero") != MAV_RESULT_ACCEPTED) {
            sendParamByName(name);
            return;
        }
        if (ps.param_value == hull_pressure_gauge::CAPTURE_AMBIENT) {
            const uint16_t pressure = params::espnowWanted() ? espnow_link::hullPressure() : 0;
            if (!pressure) {
                mav_stream::sendStatusText(MAV_SEVERITY_WARNING, "Hull zero refused: pressure unavailable");
                sendParamByName(name);
                return;
            }
            ps.param_value = hull_pressure_gauge::absoluteKpa(pressure);
        }
        if (ps.param_value != 0.0f && !hull_pressure_gauge::validReference(ps.param_value)) {
            mav_stream::sendStatusText(MAV_SEVERITY_WARNING, "Hull ref: use -1, 0 or 30-110 kPa");
            sendParamByName(name);
            return;
        }
    }
    bool persisted = false, deferred = false;
    if (params::set(name, ps.param_value, &persisted, &deferred)) {
        if (deferred) {
            char queued[64];
            snprintf(queued, sizeof(queued), "%s live, flash save queued", name);
            mav_stream::sendStatusText(MAV_SEVERITY_INFO, queued);
        } else if (!persisted) {
            // Applied and live, but it will NOT survive a reboot. Silence here meant the
            // operator tuned in the pool, power-cycled, and lost it with no clue why.
            // ERROR, not WARNING. A companion has no other way to observe a failed write —
            // PARAM_VALUE still echoes the accepted value, so from its side the set looks
            // fine and then silently reverts at the next boot. They lost a whole pool
            // session to exactly this: a JS_GAIN_DEFAULT = 1.0 write that never persisted,
            // leaving MANUAL_CONTROL at half authority with nothing to indicate it.
            char wb[64];
            snprintf(wb, sizeof(wb), "%s set but NOT saved (NVS full?)", name);
            mav_stream::sendStatusText(MAV_SEVERITY_ERROR, wb);
        }
        // ATUNE is a momentary trigger: setting it ≥1 starts the relay auto-tune.
        // ATUNE=0 withdraws a trigger that has not started yet. Without this, a trigger set
        // while disarmed could only be cleared by arming — which starts the tune — and
        // canArm() now refuses to arm with one pending, so it would be a dead end.
        if (strncmp(name, "ATUNE", 16) == 0) {
            StateLock lk(g_state.mtx_control);
            if (lk.ok()) {
                if (ps.param_value >= 1.0f && g_state.control.armed &&
                    !relayTuneMayStart(g_state.control))
                    mav_stream::queueStatusText(MAV_SEVERITY_WARNING,
                                                "Auto-tune refused: a move is running");
                else if (ps.param_value >= 1.0f)   g_state.control.autotune_active = true;
                else if (!g_state.control.armed)   g_state.control.autotune_active = false;
            }
        }
        // Pin assignments only take effect after a reboot (ArduPilot-style).
        if (strncmp(name, "PIN_", 4) == 0) {
            mav_stream::sendStatusText(MAV_SEVERITY_WARNING, "Pin changed - reboot required");
        }
        // PM1_VMULT is a divider RATIO (~11), not the old volts-per-count (~0.009). The value
        // is applied as typed — this only says it looks like the old units. Warning HERE and
        // not just at boot is the point: calibration is an interactive loop (type a value,
        // watch the voltage), so advice that only appears at startup arrives too late to use.
        if (strncmp(name, "PM1_VMULT", 16) == 0 && analog_mon::voltMultLooksStale(ps.param_value)) {
            char wb[72];
            snprintf(wb, sizeof(wb), "PM1_VMULT=%.4f applied, but a divider ratio is ~11",
                     (double)ps.param_value);
            mav_stream::sendStatusText(MAV_SEVERITY_WARNING, wb);
        }
        // Same courtesy for PM2_VMULT, whose units also changed. Applied and KEPT — the
        // boot-time migration is one-shot and has already run, so a small value set now is
        // deliberate and survives the next power cycle.
        if (strncmp(name, "PM2_VMULT", 16) == 0 && ps.param_value < PM2_VMULT_LEGACY_MAX) {
            char wb[72];
            snprintf(wb, sizeof(wb), "PM2_VMULT=%.4f applied, but a trim is ~1.0",
                     (double)ps.param_value);
            mav_stream::sendStatusText(MAV_SEVERITY_WARNING, wb);
        }
        sendParamByName(name);   // echo the accepted value
    }
}

static void onParamRequestRead(const mavlink_message_t& msg) {
    mavlink_param_request_read_t pr;
    mavlink_msg_param_request_read_decode(&msg, &pr);
    if (pr.param_index >= 0) {
        sendParam((uint16_t)pr.param_index);
    } else {
        char name[17];
        strncpy(name, pr.param_id, 16);
        name[16] = '\0';
        sendParamByName(name);
    }
}

static uint16_t s_prev_buttons = 0;
static bool s_manual_reject_seen = false;
static uint32_t s_manual_reject_ms = 0;

static void onManualControl(const mavlink_message_t& msg) {
    mavlink_manual_control_t mc;
    mavlink_msg_manual_control_decode(&msg, &mc);
    if (mc.target != 0 && mc.target != MAV_SYSTEM_ID) return;
    const uint32_t now = millis();
    if (now - s_received_ms >= MANUAL_FRESH_MS) return;
    uint16_t pressed = 0;
    // x=forward, y=lateral, z=throttle/heave (500 neutral), r=yaw.
    //
    // CLAMP FIRST. These are raw int16_t on the wire and MAVLink does not enforce the
    // recommended ranges, so a glitching joystick bridge or a companion bug can legally
    // send x = 32767. That became sp_forward = 32.7, and PILOT_EXPO cubes it
    // (32.7^3 ~ 35000) before the mixer's uniform scale-down — turning what should be a
    // small stick nudge into an instant full-authority burst in whichever direction the
    // mix resolves. The per-motor clamp downstream bounds the OUTPUT but not the
    // behaviour. ControlState documents these setpoints as -1..1; enforce it here, at the
    // one place they enter the vehicle.
    // A human pilot's stick is scaled by the LIVE gain, which the gain buttons step at
    // runtime (JS_GAIN_DEFAULT is only the power-on value). The companion's is not.
    // The mapping itself, including the pitch and roll extension axes, is manual_axes.h.
    {
        StateLock lk(g_state.mtx_control);
        if (!lk.ok()) return;
        auto& control = g_state.control;
        if (control.pilot_resume_pending &&
            static_cast<int32_t>(s_received_ms - control.pilot_resume_after_ms) <= 0) return;
        const bool same_source = control.pilot_source_valid &&
                                 control.pilot_src_sys == msg.sysid &&
                                 control.pilot_src_comp == msg.compid;
        const bool fresh_owner = control.pilot_source_valid &&
                                 now - control.sp_stamp_ms < MANUAL_FRESH_MS;
        if (fresh_owner && !same_source) {
            if (!s_manual_reject_seen || now - s_manual_reject_ms >= 1000) {
                char text[50];
                snprintf(text, sizeof(text), "Pilot %u/%u ignored, owner %u/%u", msg.sysid, msg.compid,
                         control.pilot_src_sys, control.pilot_src_comp);
                mav_stream::queueStatusText(MAV_SEVERITY_WARNING, text);
                s_manual_reject_seen = true;
                s_manual_reject_ms = now;
            }
            return;
        }
        if (fresh_owner && same_source &&
            static_cast<int32_t>(s_received_ms - control.sp_stamp_ms) < 0) return;
        // A new or returning sender must release held buttons before creating edges.
        if (fresh_owner) pressed = mc.buttons & ~s_prev_buttons;
        else {
            char text[50];
            snprintf(text, sizeof(text), "Pilot owner %u/%u", msg.sysid, msg.compid);
            mav_stream::queueStatusText(MAV_SEVERITY_INFO, text);
        }
        const manual_axes::Setpoints sp = manual_axes::fromManualControl(
            mc.x, mc.y, mc.z, mc.r, mc.enabled_extensions, mc.s, mc.t,
            manual_axes::gainFor(msg.sysid, msg.compid, pilotGain()));
        control.sp_forward  = sp.forward;
        control.sp_lateral  = sp.lateral;
        control.sp_throttle = sp.throttle;
        control.sp_yaw      = sp.yaw;
        control.sp_pitch    = sp.pitch;
        control.sp_roll     = sp.roll;
        control.sp_stamp_ms = s_received_ms;
        control.pilot_src_sys = msg.sysid;
        control.pilot_src_comp = msg.compid;
        control.pilot_source_valid = true;
        control.pilot_resume_pending = false;
        s_prev_buttons = mc.buttons;
    }

    // Joystick buttons → ArduSub button functions, on the press edge.
    for (int i = 0; i < 16; ++i) {
        if (pressed & (1 << i)) {
            int func = (int)g_params.btn_func[i];
            if (func != JS_NONE) runButtonFunction(func);
        }
    }
}

static void onSetMode(const mavlink_message_t& msg) {
    mavlink_set_mode_t sm;
    mavlink_msg_set_mode_decode(&msg, &sm);
    if (sm.target_system != 0 && sm.target_system != MAV_SYSTEM_ID) return;
    const uint8_t result = setMode(sm.custom_mode);
    ackRequest(msg, result);
    if (result == MAV_RESULT_ACCEPTED) {
        mav_stream::sendHeartbeatNow();
    } else {
        char text[50];
        snprintf(text, sizeof(text), "Mode %lu refused (%u)", (unsigned long)sm.custom_mode, result);
        mav_stream::sendStatusText(MAV_SEVERITY_WARNING, text);
    }
}

static void onTimesync(const mavlink_message_t& msg) {
    mavlink_timesync_t request;
    mavlink_msg_timesync_decode(&msg, &request);
    if (request.tc1 != 0 ||
        (request.target_system != 0 && request.target_system != MAV_SYSTEM_ID) ||
        (request.target_component != 0 && request.target_component != MAV_COMPONENT_ID)) return;
    mavlink_message_t response;
    const int64_t now_ns = esp_timer_get_time() * 1000LL;
    mavlink_msg_timesync_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &response,
                             now_ns > 0 ? now_ns : 1, request.ts1, msg.sysid, msg.compid);
    mav::tx(response);
}

void handle(const mavlink_message_t& msg, uint32_t received_ms) {
    s_received_ms = received_ms;
    // MAVLink mission upload/download (ArduSub-style) is handled first.
    if (mission::handle(msg)) return;

    switch (msg.msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT:
            // Any heartbeat that isn't ours counts as a live GCS/companion link.
            if (msg.compid != MAV_COMPONENT_ID || msg.sysid != MAV_SYSTEM_ID) {
                stampLink(s_gcs_last_ms, s_gcs_seen, received_ms);
                // ...and separately, is this the companion the failsafe is scoped to?
                if (companionSource(msg.sysid, msg.compid))
                    stampLink(s_companion_last_ms, s_companion_seen, received_ms);
            }
            break;
        case MAVLINK_MSG_ID_PARAM_REQUEST_LIST:
            // Start from 0 only if not already mid-stream — a duplicate request
            // while streaming must NOT restart (that can loop and never finish).
            if (!s_param_streaming) {
                s_param_streaming = true; s_param_index = 0;
                s_param_stream_start_ms = millis();
            }
            break;
        case MAVLINK_MSG_ID_PARAM_REQUEST_READ:
            onParamRequestRead(msg);
            break;
        case MAVLINK_MSG_ID_PARAM_SET:
            onParamSet(msg);
            break;
        case MAVLINK_MSG_ID_TIMESYNC:
            onTimesync(msg);
            break;
        case MAVLINK_MSG_ID_COMMAND_LONG:
            onCommandLong(msg);
            break;
        case MAVLINK_MSG_ID_COMMAND_INT:
            onCommandInt(msg);
            break;
        case MAVLINK_MSG_ID_SET_MODE:
            onSetMode(msg);
            break;
        case MAVLINK_MSG_ID_MANUAL_CONTROL:
            onManualControl(msg);
            break;
        default:
            break;
    }
}

bool enqueueLoRa(const mavlink_message_t& msg, uint32_t received_ms) {
    return command_inbox::push(msg, received_ms, command_inbox::Origin::LORA);
}

static void serviceInbox() {
    command_inbox::Entry entry;
    bool expired = false;
    // Bound work per pass. A stalled comms task must not execute old ARM/button/
    // manual intent or turn an old heartbeat into fresh link evidence. Reuse the
    // existing full-authority pilot freshness budget; add no physical timeout.
    for (uint8_t n=0; n<command_inbox::CAPACITY && command_inbox::pop(entry); ++n) {
        const bool stale = millis() - entry.received_ms >= MANUAL_FRESH_MS;
        if (stale || entry.cancelled) {
            const auto& msg = entry.message;
            const uint8_t result = entry.cancelled ? MAV_RESULT_CANCELLED : MAV_RESULT_TEMPORARILY_REJECTED;
            ackRequest(msg, result);
            expired |= stale;
            continue;
        }
        if (entry.origin == command_inbox::Origin::LORA) feedGcsAt(entry.received_ms);
        handle(entry.message, entry.received_ms);
    }
    if (expired) mav_stream::sendStatusText(MAV_SEVERITY_WARNING,
        "LoRa queued request expired - retry");
}

static void servicePersistence() {
    if (!params::persistenceAllowed()) return;
    // The comms owner cannot dispatch a new arm while it services flash.
    {
        bool cal_pending = false;
        {   // scope the lock so it releases BEFORE the flash write
            StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(5));
            if (!lk.ok()) return;
            cal_pending = g_state.cal.persist_pending;
        }
        if (cal_pending) {
            if (!calibration::saveToNVS()) return;
            // A save that silently did nothing is the failure mode this vehicle already
            // lived through once (R14). Say so, loudly, naming the key that failed.
            if (calibration::nvsFailCount() != 0) {
                char b[64];
                snprintf(b, sizeof(b), "CAL SAVE FAILED (%u keys, first '%s') - NVS full?",
                         (unsigned)calibration::nvsFailCount(),
                         calibration::nvsFailKey() ? calibration::nvsFailKey() : "?");
                mav_stream::sendStatusText(MAV_SEVERITY_ERROR, b);
            } else {
                mav_stream::sendStatusText(MAV_SEVERITY_INFO,
                                           "Calibration saved + verified on flash");
            }
        }
    }
    if (params::writesPending()) {
        const bool saved = params::servicePendingWrites();
        if (params::writesPending()) return;
        mav_stream::sendStatusText(saved ? MAV_SEVERITY_INFO : MAV_SEVERITY_ERROR,
            saved ? "Queued parameter writes saved"
                  : "PARAM SAVE FAILED - queued changes lost");
    }
    // A bulk save that failed must not pass in silence. PREFLIGHT_STORAGE already ACKed
    // ACCEPTED (the request WAS accepted; the write is deferred to here), so this message
    // is the only signal that the tune did not persist — it is what the GCS Save button,
    // autotune and motor_tune all rely on.
    // Report BOTH outcomes, not just the failure. Silence-means-success is unusable as an
    // acknowledgement: the GCS cannot tell "written" from "the request never arrived" or
    // "the board is wedged", so its Save button could only ever claim success on a guess.
    // Emitting a positive line makes the write observable, which is what the params tab
    // acknowledges on.
    if (params::saveAllPending()) {
        if (params::serviceSaveAll()) {
            mav_stream::sendStatusText(MAV_SEVERITY_INFO, "Params saved to flash");
        } else if (!params::saveAllPending()) {
            mav_stream::sendStatusText(MAV_SEVERITY_CRITICAL,
                                       "SAVE FAILED - params NOT written (NVS full?)");
        }
    }
}

void update(uint32_t now) {
    (void)now;
    serviceInbox();
    servicePersistence();

    // Stream the parameter list with NON-BLOCKING tx so a full TX buffer never
    // stalls RX draining (a blocking send here can drop inbound QGC commands).
    // Advance the index only on a successful queue.
    if (s_param_streaming) {
        for (int i = 0; i < 5 && s_param_streaming; ++i) {
            if (!sendParam(s_param_index, false)) break;   // TX full — resume next cycle
            if (++s_param_index >= params::count()) s_param_streaming = false;
        }
        // Give up if the list never completes, so a stalled download can't throttle
        // telemetry indefinitely (the GCS can always re-request).
        if (s_param_streaming && millis() - s_param_stream_start_ms > PARAM_STREAM_MAX_MS) {
            s_param_streaming = false;
        }
    }
}

}  // namespace mav_commands
