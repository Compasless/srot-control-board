// =============================================================================
//  comms/mav_stream — implementation
// =============================================================================

#ifdef SROT_FUSED_DISTANCE
#include "control/dead_reckoning.h"
#include "control/movement.h"
#endif
#include "comms/mav_stream.h"
#include "comms/packed_names.h"
#include "control/body_frame.h"
#include "comms/manual_axes.h"
#include "tasks/tasks.h"
#include "comms/mavlink_bridge.h"
#include "comms/mav_commands.h"
#include "comms/params.h"            // g_params.leak_en — the LEAK health bit's "enabled" state
#include "comms/flare_order.h"       // FLARE_* — the latched run order, absent until one arrives
#include "control/attitude_control.h"
#include "control/depth_control.h"   // preview()/lastError() — depth-loop observability
#include "control/allocator.h"
#include "control/mixer.h"           // mix() is pure — preview the depth chain disarmed
#include "control/frames.h"
#include "control/yaw_ref.h"         // state() — is the heading absolute or boot-relative?
#include "control/autotune.h"        // live limit-cycle measurement (AT_*)
#include "drivers/bno085.h"
#include "drivers/bar30.h"           // jitterP2P() — why depth withdrew
#include "comms/ui_log.h"
#include "config.h"
#ifdef SROT_ICM_CONTROL
#include "control_trace.h"
#endif
#include "move_token.h"
#include "state_types.h"
#include <esp_ota_ops.h>
#include <esp_timer.h>
#ifdef SROT_ICM42605
#include "drivers/nav_timing.h"
#include "comms/named_batch.h"
#endif
#include "drivers/espnow_link.h"     // hullPressure() -- HULL_KPA
#include "drivers/hull_pressure_gauge.h"

// Diagnostics globals (defined in main.cpp).
extern volatile uint32_t g_stack_hw[6];

#ifndef MAV_CMD_SROT_MOVE
#define MAV_CMD_SROT_MOVE 31000   // custom high-level move (see COMPANION_COMMS.md)
#endif

#ifdef SROT_ICM_CONTROL
control_trace::Slot control_trace::slot;
#endif

namespace mav_stream {

// --- state snapshot (taken under mutexes, then used lock-free) ---------------
struct Snap {
    bool    control_valid = false;
    bool    sensors_valid = false;
    bool    armed = false;
    uint8_t mode = 0;
    float   roll = 0, pitch = 0, yaw = 0, gx = 0, gy = 0, gz = 0;
    float   lx = 0, ly = 0, lz = 0, grx = 0, gry = 0, grz = 0, mx = 0, my = 0, mz = 0;
    float   depth = 0, pressure = 0, wtemp = 0, throttle_pct = 0;
    float   pm1 = 0, pm2 = 0, curr = 0;
    bool    pm1_present = false, pm2_present = false;
    bool    leak = false, kill = false, kill_inhibit = false;
    int8_t  kill_state = -1;
    float   kill_fault = NAN;  // 1 explicit encoder fault, 0 absent, NaN link unknown
    uint8_t mag_acc = 0;        // BNO085 magnetic accuracy 0..3 (published as MAGACC)
    bool    imu_ok = false, depth_ok = false;   // real sensor health for SYS_STATUS
    bool    acceleration_ok = false;
#ifdef SROT_ICM_CONTROL
    Vec3f bno_gyro;
    bool  bno_imu_ok = false;
    bool  icm_reference_ok = false;
    rotation::Vector rate_feedback_scale{NAN,NAN,NAN};
    uint32_t icm_control_losses = 0, icm_arm_lock_misses = 0, icm_attitude_losses = 0;
    float icm_bias_change = 0;
#endif
#ifdef SROT_ICM42605
    Vec3f icm_gyro, icm_accel;
    Vec3f icm_vibe{NAN, NAN, NAN};
    uint32_t icm_clip[3] = {};
    uint32_t icm_missed = 0, icm_received = 0;
    uint32_t icm_io_errors = 0, icm_max_age_us = 0;
    uint32_t icm_gpio_edges = 0, icm_restarts = 0;
    uint32_t icm_late_starts = 0, icm_admission_deferrals = 0, icm_superseded_reads = 0;
    uint32_t icm_stalled_ready = 0, icm_stalled_idle = 0, icm_stalled_io = 0;
    uint32_t icm_max_gap_us = 0, icm_late_gaps = 0;
    uint32_t icm_bno_max_us = 0, icm_baro_max_us = 0, icm_task_max_us = 0;
    bool icm_fresh = false;
#endif
    float   stunt_prog = 0;
    bool    atune = false;
    uint8_t pilot_src_sys = 0, pilot_src_comp = 0;
    uint32_t pilot_stamp_ms = 0;
    bool pilot_source_valid = false;

    int16_t rpm[NUM_THRUSTERS] = {0};   // per-thruster RPM (Pico backend; 0 otherwise)
    float   demand[NUM_THRUSTERS] = {0}; // normalized output requested at the final gate
    uint32_t demand_stamp_ms = 0;
    bool    demand_valid = false;
    uint8_t esc_fault = 0;              // bit i = thruster i faulted
    uint8_t esc_starting = 0;
    float   esc_warning = NAN;         // fresh TL_ST_WARNING mask, NaN when unknown
    uint16_t rpm_magnitude[NUM_THRUSTERS] = {};
    uint8_t rpm_valid = 0;
    float   rpm_direction = NAN, rpm_reversing = NAN;
    uint8_t esc_present = 0;            // bit i = thruster i sending telemetry (connected)
    tl_esc_stats_t esc_stats{};
    tl_edt_t edt{};
    uint32_t esc_stats_stamp_ms = 0;
    bool    thr_link_ok = false;        // Pico link alive
    // AUTO movement (SROT_MOVE progress/telemetry)
    bool     mv_active = false;
    uint8_t  mv_type = 0, mv_state = 0, mv_src_sys = 0, mv_src_comp = 0;
    float    mv_progress = 0;
    uint32_t mv_seq = 0, mv_done_seq = 0;
    uint32_t mv_running_seq = 0, mv_displaced_seq = 0, mv_retired_seq = 0;
    int32_t  mv_token = 0;
    MoveOutcome mv_done_outcome = MoveOutcome::NONE;
    MoveOutcome mv_displaced_outcome = MoveOutcome::NONE;
};

static void snapshot(Snap& s) {
    {
        StateLock lk(g_state.mtx_sensors, pdMS_TO_TICKS(5));
        if (lk.ok()) {
            s.sensors_valid = true;
            const SensorState& x = g_state.sensors;
            s.roll = x.roll; s.pitch = x.pitch; s.yaw = x.yaw;
            s.gx = x.gyro.x; s.gy = x.gyro.y; s.gz = x.gyro.z;
            s.lx = x.lin_accel.x; s.ly = x.lin_accel.y; s.lz = x.lin_accel.z;
            s.grx = x.gravity.x; s.gry = x.gravity.y; s.grz = x.gravity.z;
            s.mx = x.mag.x; s.my = x.mag.y; s.mz = x.mag.z;
            s.depth = x.depth_m; s.pressure = x.pressure_mbar; s.wtemp = x.water_temp_c;
            s.pm1 = x.pm1_voltage; s.pm2 = x.pm2_voltage; s.curr = x.curr_a;
            s.pm1_present = x.pm1_present;
            s.pm2_present = x.pm2_present && x.aux_valid && x.aux_stamp_ms &&
                            millis() - x.aux_stamp_ms < ESPNOW_STALE_MS;
            s.leak = x.leak; s.kill = x.kill_switch;
            s.kill_fault = x.aux_valid ? (x.kill_encoder_fault ? 1.0f : 0.0f) : NAN;
            s.mag_acc = x.cal_mag;
            s.imu_ok = x.imuFresh(millis());
#ifdef SROT_ICM42605
            s.icm_fresh = x.icm_stamp_us && micros()-x.icm_stamp_us < ICM_GYRO_FRESHNESS_US;
            s.icm_gyro = x.icm_gyro;
            s.icm_accel = x.icm_accel;
            s.icm_vibe = x.icm_vibe;
            for (int i = 0; i < 3; ++i) s.icm_clip[i] = x.icm_clip[i];
            s.icm_missed = x.icm_missed;
            s.icm_received = x.icm_received;
            s.icm_io_errors = x.icm_io_errors;
            s.icm_gpio_edges = x.icm_gpio_edges;
            s.icm_restarts = x.icm_restarts;
            s.icm_late_starts = x.icm_late_starts;
            s.icm_admission_deferrals = x.icm_admission_deferrals;
            s.icm_superseded_reads = x.icm_superseded_reads;
            s.icm_stalled_ready = x.icm_stalled_ready;
            s.icm_stalled_idle = x.icm_stalled_idle;
            s.icm_stalled_io = x.icm_stalled_io;
            s.icm_max_age_us = x.icm_max_age_us;
            s.icm_max_gap_us = x.icm_max_gap_us;
            s.icm_late_gaps = x.icm_late_gaps;
            s.icm_bno_max_us = x.icm_bno_max_us;
            s.icm_baro_max_us = x.icm_baro_max_us;
            s.icm_task_max_us = x.icm_task_max_us;
#endif
            s.acceleration_ok = x.imu_gravity_stamp_ms &&
                                millis() - x.imu_gravity_stamp_ms < IMU_STALE_MS;
#ifdef SROT_FUSED_DISTANCE
#ifdef SROT_ICM_CONTROL
            s.lx = x.bno_linear.x; s.ly = x.bno_linear.y; s.lz = x.bno_linear.z;
            s.acceleration_ok = s.acceleration_ok && x.bno_linear_stamp_ms &&
                                millis()-x.bno_linear_stamp_ms < IMU_STALE_MS;
#else
            s.acceleration_ok = s.acceleration_ok && x.imu_linear_stamp_ms &&
                                millis() - x.imu_linear_stamp_ms < IMU_STALE_MS;
#endif
#endif
#ifdef SROT_ICM_CONTROL
            const uint32_t now = millis();
            s.bno_gyro = x.bno_gyro;
            s.icm_reference_ok = s.imu_ok && !x.icm_holdover;
            s.icm_control_losses = x.icm_control_losses;
            s.icm_arm_lock_misses = x.icm_arm_lock_misses;
            s.icm_attitude_losses = x.icm_attitude_losses;
            s.icm_bias_change = x.icm_bias_change;
            s.bno_imu_ok = x.bno_valid && x.bno_gyro_stamp_ms && x.bno_attitude_stamp_ms &&
                now-x.bno_gyro_stamp_ms < IMU_STALE_MS && now-x.bno_attitude_stamp_ms < IMU_STALE_MS;
#endif
            s.depth_ok = x.baro_valid && (x.baro_stamp_ms != 0) &&
                         (millis() - x.baro_stamp_ms < DEPTH_STALE_MS);
        }
    }
    {
        StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(5));
        if (lk.ok()) {
            s.control_valid = true;
            const ControlState& c = g_state.control;
            s.armed = c.armed;
            s.mode = (uint8_t)c.mode;
            s.kill_state = c.kill_state;
            s.kill_inhibit = c.kill_inhibit;
            s.throttle_pct = fabsf(c.out_throttle) * 100.0f;
            s.stunt_prog = c.stunt_progress;
            s.atune = c.autotune_active;
#ifdef SROT_ICM_CONTROL
            if (c.armed && c.loop_stamp_ms && millis()-c.loop_stamp_ms < CTRL_OUTPUT_MAX_AGE_MS)
                s.rate_feedback_scale = c.rate_feedback_scale;
#endif
            s.pilot_src_sys = c.pilot_src_sys;
            s.pilot_src_comp = c.pilot_src_comp;
            s.pilot_stamp_ms = c.sp_stamp_ms;
            s.pilot_source_valid = c.pilot_source_valid;

            s.mv_active = c.mv_active; s.mv_type = c.mv_type; s.mv_state = c.mv_state;
            s.mv_progress = c.mv_progress;
            s.mv_seq = c.mv_seq; s.mv_done_seq = c.mv_done_seq;
            s.mv_done_outcome = c.mv_done_outcome;
            s.mv_running_seq = c.mv_running_seq;
            s.mv_displaced_seq = c.mv_displaced_seq;
            s.mv_displaced_outcome = c.mv_displaced_outcome;
            s.mv_retired_seq = c.mv_retired_seq;
            s.mv_src_sys = c.mv_src_sys; s.mv_src_comp = c.mv_src_comp;
            s.mv_token = c.mv_token;
        }
    }
    {
        // mtx_thrusters is contended by two 500 Hz tasks, so a 3 ms miss is not rare.
        // Keep the LAST good values on a miss — the previous behaviour left the
        // default-constructed Snap in place and transmitted all-zero RPM, which made a
        // perfectly healthy thruster read 0 in the GCS at random.
        static int16_t  s_rpm_last[NUM_THRUSTERS] = {0};
        static uint8_t  s_fault_last = 0, s_present_last = 0;
        static uint8_t  s_starting_last = 0;
        static bool     s_link_last = false;
        static uint32_t s_link_stamp_last = 0;
        static float    s_demand_last[NUM_THRUSTERS] = {0};
        static uint32_t s_demand_stamp_last = 0;
        static bool     s_demand_valid_last = false;
        StateLock lk(g_state.mtx_thrusters, pdMS_TO_TICKS(3));
        if (lk.ok()) {
            const auto& thr = g_state.thrusters;
            s_starting_last = 0;
            for (int i = 0; i < NUM_THRUSTERS; ++i)
                if (thr.esc_status[i] & TL_ST_STARTING) s_starting_last |= 1u << i;
            if (thr.link_ok && thr.pico_tlm_stamp_ms &&
                millis() - thr.pico_tlm_stamp_ms < PICO_LINK_TIMEOUT_MS) {
                uint8_t warnings = 0;
                uint8_t tracked = 0, known = 0, reversing = 0;
                const uint32_t receipt_now = millis();
                for (int i = 0; i < NUM_THRUSTERS; ++i)
                {
                    if ((thr.esc_present & (1u << i)) && thr.rpm_magnitude_ms[i] &&
                        receipt_now - thr.rpm_magnitude_ms[i] < 50) {
                        s.rpm_magnitude[i] = thr.rpm_magnitude[i];
                        s.rpm_valid |= 1u << i;
                    }
                    if (thr.esc_status[i] & TL_ST_WARNING) warnings |= 1u << i;
                    if (thr.esc_status[i] & TL_ST_DIR_TRACKED) tracked |= 1u << i;
                    if ((thr.esc_status[i] & TL_ST_DIR_KNOWN) && thr.rpm_stamp_ms[i] &&
                        millis() - thr.rpm_stamp_ms[i] < 50) known |= 1u << i;
                    if (thr.esc_status[i] & TL_ST_REVERSING) reversing |= 1u << i;
                }
                s.esc_warning = warnings;
                if (thr.esc_stats_stamp_ms) {
                    s.esc_stats = thr.esc_stats;
                    s.edt = thr.edt;
                    s.esc_stats_stamp_ms = thr.esc_stats_stamp_ms;
                }
                const uint8_t active = mixer::activeOutputMask();
                if ((tracked & active) == active) {
                    s.rpm_direction = known & active;
                    s.rpm_reversing = reversing & active;
                }
            }
            for (int i = 0; i < NUM_THRUSTERS; ++i) {
                s_rpm_last[i] = g_state.thrusters.rpm[i];
                s_demand_last[i] = g_state.thrusters.norm[i];
            }
            s_demand_stamp_last = g_state.thrusters.output_stamp_ms;
            s_demand_valid_last = g_state.thrusters.output_valid;
            s_fault_last   = g_state.thrusters.esc_fault;
            s_present_last = g_state.thrusters.esc_present;
            s_link_last = thr.link_ok && thr.pico_identity_stamp_ms &&
                millis() - thr.pico_identity_stamp_ms < TL_ID_TIMEOUT_MS &&
                thr.pico_identity.schema == TL_ID_SCHEMA &&
                thr.pico_identity.protocol_rev == TL_PROTOCOL_REV && !thr.pico_recovery_pending;
            s_link_stamp_last = g_state.thrusters.pico_tlm_stamp_ms;
        }
        for (int i = 0; i < NUM_THRUSTERS; ++i) s.rpm[i] = s_rpm_last[i];
        for (int i = 0; i < NUM_THRUSTERS; ++i) s.demand[i] = s_demand_last[i];
        s.demand_stamp_ms = s_demand_stamp_last;
        s.demand_valid = s_demand_valid_last;
        s.esc_fault   = s_fault_last;
        s.esc_starting = s_starting_last;
        s.esc_present = s_present_last;
        s.thr_link_ok = s_link_last && s_link_stamp_last &&
                        millis() - s_link_stamp_last < PICO_LINK_TIMEOUT_MS;
    }
}

// (Thruster stalls are announced by Task_DShot_RMT, which is the only place the
//  commanded value and the measured rpm are in scope together — see the
//  "Thruster N STALLED: ..." message there. Nothing to do here.)

static uint8_t s_esc_ever_seen = 0;

// Report a missing ESC response only after that output has carried a real command
// continuously for 500 ms. Bidirectional DShot may be silent while a motor is idle.
static void reportEscNotDetected(const Snap& s, uint32_t now) {
    static uint8_t previous_warning = 0;
    if (isfinite(s.esc_warning)) {
        const uint8_t warnings = (uint8_t)s.esc_warning;
        if (warnings & ~previous_warning) {
            char message[50];
            snprintf(message, sizeof(message), "RPM feedback invalid mask=%02X feedforward", warnings);
            queueStatusText(MAV_SEVERITY_WARNING, message);
        }
        previous_warning = warnings;
    }
    static uint32_t s_command_since[NUM_THRUSTERS] = {};
    static uint8_t s_command_timed = 0;
    static uint8_t s_warned = 0;

    s_esc_ever_seen |= s.esc_present;
    if (!(s.armed && s.thr_link_ok && s.demand_valid) ||
        now - s.demand_stamp_ms > CTRL_OUTPUT_MAX_AGE_MS) {
        s_command_timed = 0;
        return;
    }

    for (int i = 0; i < NUM_THRUSTERS; ++i) {
        const uint8_t bit = (uint8_t)(1u << i);
        if (fabsf(s.demand[i]) < 0.1f) {
            s_command_timed &= (uint8_t)~bit;
            continue;
        }
        if (!(s_command_timed & bit)) {
            s_command_since[i] = now;
            s_command_timed |= bit;
            continue;
        }
        if (now - s_command_since[i] < 500) continue;
        if (s.esc_present & bit) {
            s_warned &= (uint8_t)~bit;
            continue;
        }
        if (s_warned & bit) continue;

        s_warned |= bit;
        char buf[48];
        snprintf(buf, sizeof(buf), s_esc_ever_seen & bit
                 ? "Thruster %d LOST telemetry under demand"
                 : "Thruster %d no telemetry under demand", i + 1);
        sendStatusText(s_esc_ever_seen & bit ? MAV_SEVERITY_ERROR : MAV_SEVERITY_WARNING, buf);
    }
}

// Per-thruster RPM. Sent as BOTH ESC_STATUS and ESC_TELEMETRY_*, for a specific reason.
//
// ESC_STATUS (291) is a WIP message that upstream MAVLink REMOVED from `common`. pymavlink
// silently discards any message whose id is missing from its CRC-extra table — no error, no
// callback — so a standard companion cannot decode it in any dialect, and the board reporting
// RPM perfectly looks exactly like an ESC or Bluejay fault. The companion verified this on
// pymavlink 2.4.49 against common/ardupilotmega/all/development (COMPANION_FEEDBACK.md §8).
//
// ESC_TELEMETRY_1_TO_4 (11030) / _5_TO_8 (11031) are in the ardupilotmega dialect we already
// vendor and include, carry exactly 4 ESCs each — an exact fit for 8 thrusters — and decode
// everywhere. ESC_STATUS is kept alongside because QGC/BlueOS render it and Bondor already
// consumes it; the pair costs ~140 B at 5 Hz, which is under 6 % of the link.
//
// Voltage/current/temperature are 0: the Pico link does not report them yet. They are real
// fields in ESC_TELEMETRY (unlike ESC_STATUS, where we were sending float zeros), so a
// consumer should treat 0 as "not instrumented", not "measured zero".
static void sendEscStatus(const Snap& s, uint32_t t) {
    const uint8_t active = mixer::activeOutputMask();
    for (int base = 0; base < NUM_THRUSTERS; base += 4) {
        const uint8_t bank = active & (uint8_t)(0x0Fu << base);
        if (!bank) continue;
        if (!isfinite(s.rpm_direction) || ((uint8_t)s.rpm_direction & bank) != bank) continue;
        int32_t rpm[4]; float volt[4] = {0}, curr[4] = {0};
        for (int i = 0; i < 4; ++i) rpm[i] = (active & (1u << (base + i))) ? s.rpm[base + i] : 0;
        mavlink_message_t m;
        mavlink_msg_esc_status_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
            (uint8_t)base, (uint64_t)t * 1000ULL, rpm, volt, curr);
        mav::tx(m);
    }

    // The decodable pair. Fields are per-ESC arrays of 4: temperature (degC), voltage (cV),
    // current (cA), totalcurrent (mAh), rpm, count. RPM is uint16 on this message, so a
    // reversing thruster reports magnitude — the sign lives in the commanded direction, which
    // the companion already knows.
    //
    // `count` carries PRESENCE (1 = this ESC is sending telemetry, 0 = it is not). Without it
    // nothing on the wire separates eight healthy thrusters from none: we fill all eight slots
    // whether or not an ESC is attached, so a companion sees frames arriving, a full array of
    // 8, and all-zero RPM — which is also what a still, healthy, armed hull looks like.
    // duburi_ws measured 958 CRC-valid ESC_STATUS frames with NO ESCs attached, every rpm
    // exactly 0. s.esc_present was already here; it was simply never packed.
    uint8_t  temp[4] = {0};
    uint16_t volt_cv[4] = {0}, curr_ca[4] = {0}, totc[4] = {0}, erpm[4] = {0}, cnt[4] = {0};
    for (int i = 0; i < 4; ++i) {
        erpm[i] = s.rpm_magnitude[i];
        cnt[i]  = (uint16_t)((s.esc_present >> i) & 1);
    }
    mavlink_message_t e1;
    mavlink_msg_esc_telemetry_1_to_4_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &e1,
        temp, volt_cv, curr_ca, totc, erpm, cnt);
    mav::tx(e1);

    for (int i = 0; i < 4; ++i) {
        erpm[i] = (4 + i < NUM_THRUSTERS) ? s.rpm_magnitude[4 + i] : 0;
        cnt[i]  = (4 + i < NUM_THRUSTERS)
                  ? (uint16_t)((s.esc_present >> (4 + i)) & 1) : 0;
    }
    mavlink_message_t e2;
    mavlink_msg_esc_telemetry_5_to_8_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &e2,
        temp, volt_cv, curr_ca, totc, erpm, cnt);
    mav::tx(e2);
    // Same burst, after both unsigned banks. count[] retains presence semantics.
    mavlink_message_t valid;
    mavlink_msg_named_value_float_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &valid, t,
        "RPM_VALID", (float)(s.rpm_valid & active & s.esc_present));
    mav::tx(valid);
}

// --- individual senders ------------------------------------------------------
static bool sendRpmEvidence() {
    tl_rpm_evidence_t frame{};
    uint64_t receipt_us = 0;
    uint16_t epoch = 0;
    {
        StateLock lk(g_state.mtx_thrusters, pdMS_TO_TICKS(2));
        if (!lk.ok()) return false;
        const auto& thr = g_state.thrusters;
        receipt_us = thr.rpm_evidence_stamp_us;
        if (!thr.link_ok || !thr.pico_tlm_stamp_ms ||
            millis() - thr.pico_tlm_stamp_ms >= PICO_LINK_TIMEOUT_MS || !receipt_us ||
            (uint64_t)esp_timer_get_time() - receipt_us >= (uint64_t)PICO_LINK_TIMEOUT_MS * 1000)
            return false;
        frame = thr.rpm_evidence;
        epoch = thr.rpm_evidence_epoch;
    }
    float data[58]{};
    data[0] = frame.schema;
    data[1] = epoch;
    for (unsigned i = 0; i < 4; ++i) data[2+i] = (uint16_t)(frame.boot_us >> (16*i));
    for (unsigned i = 0; i < TL_NUM_THRUSTERS; ++i) {
        const auto& sample = frame.sample[i];
        const unsigned base = 6 + 6*i;
        data[base] = sample.magnitude;
        data[base+1] = sample.sequence;
        data[base+2] = (uint16_t)sample.age_us;
        data[base+3] = (uint16_t)(sample.age_us >> 16);
        data[base+4] = sample.direction;
        data[base+5] = sample.flags;
    }
    static constexpr char name[10] = "RPM_EVID";
    mavlink_message_t message;
    mavlink_msg_debug_float_array_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &message,
        receipt_us, name, SROT_RPM_EVIDENCE_ARRAY_ID, data);
    return mav::tx(message);
}

static bool sendHeartbeat(const Snap& s) {
    if (!s.control_valid) return false; // a missed snapshot cannot report DISARMED
    mavlink_message_t m;
    // base_mode advertises: we use a custom mode enum, we stabilize, and we accept
    // manual input. SAFETY_ARMED reflects the real arm state.
    uint8_t base = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED |
                   MAV_MODE_FLAG_STABILIZE_ENABLED |
                   MAV_MODE_FLAG_MANUAL_INPUT_ENABLED;
    if (s.armed) base |= MAV_MODE_FLAG_SAFETY_ARMED;
    uint8_t st = s.leak ? MAV_STATE_CRITICAL
               : (s.armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY);
    // Honest identity: a GENERIC autopilot on a submarine frame. Hengla is not
    // ArduPilot and does not claim to be, which is why a GCS's ArduPilot-gated setup
    // pages stay empty (see docs/BLUEOS.md). custom_mode carries our own FlightMode.
    mavlink_msg_heartbeat_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        MAV_TYPE_SUBMARINE, MAV_AUTOPILOT_GENERIC, base, (uint32_t)s.mode, st);
    return mav::tx(m);
}

static bool sendAttitude(const Snap& s, uint32_t t) {
    if (!s.sensors_valid || !s.imu_ok) return false;
    for (float value : {s.roll, s.pitch, s.yaw, s.gx, s.gy, s.gz})
        if (!isfinite(value)) return false;
    mavlink_message_t m;
    mavlink_msg_attitude_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        t, s.roll, s.pitch, s.yaw, s.gx, s.gy, s.gz);
    return mav::tx(m);
}

static bool sendScaledImu(const Snap& s, uint32_t t) {
#ifdef SROT_ICM_CONTROL
    if (!s.sensors_valid || !s.bno_imu_ok || !s.acceleration_ok) return false;
    const Vec3f gyro = s.bno_gyro;
#else
    if (!s.sensors_valid || !s.imu_ok || !s.acceleration_ok) return false;
    const Vec3f gyro{s.gx,s.gy,s.gz};
#endif
    // All three vectors go out in the body frame. The state keeps gravity and the field in
    // the chip's axes, because their stored calibrations are; the linear acceleration and
    // the gyro are already turned. Adding gravity and motion unturned put a dive's
    // acceleration on the wire upside down and a surge on the sway axis (rev 25).
    const auto gravity = body_frame::fromBno(s.grx, s.gry, s.grz);
    const auto field = body_frame::fromBno(s.mx, s.my, s.mz);
    // Validate before float-to-integer conversion, including overflow of finite inputs.
    const float scaled[] = {
        (s.lx + gravity.x) / 9.80665f * 1000.0f,
        (s.ly + gravity.y) / 9.80665f * 1000.0f,
        (s.lz + gravity.z) / 9.80665f * 1000.0f,
        gyro.x * 1000.0f, gyro.y * 1000.0f, gyro.z * 1000.0f,
        field.x * 10.0f, field.y * 10.0f, field.z * 10.0f
    };
    int16_t axes[9];
    for (unsigned i = 0; i < 9; ++i) {
        if (!isfinite(scaled[i]) || scaled[i] < INT16_MIN || scaled[i] > INT16_MAX) return false;
        axes[i] = (int16_t)scaled[i];
    }
    // Temperature is optional, with MAVLink zero meaning unavailable.
    const float temp = s.wtemp * 100.0f;
    const int16_t temperature = s.depth_ok && isfinite(temp) && temp >= INT16_MIN && temp <= INT16_MAX
        ? (int16_t)temp : 0;
    mavlink_message_t m;
    mavlink_msg_scaled_imu2_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m, t,
        axes[0], axes[1], axes[2], axes[3], axes[4], axes[5], axes[6], axes[7], axes[8], temperature);
    return mav::tx(m);
}

#ifdef SROT_ICM42605
// VIBRATION (241), as ArduPilot sends it: what the thrusters do to the IMU, and whether
// the accelerometer clipped. With no SD card on the vehicle this is the only record.
static bool sendVibration(const Snap& s, uint32_t t) {
    if (!s.icm_fresh || !isfinite(s.icm_vibe.x) || !isfinite(s.icm_vibe.y) ||
        !isfinite(s.icm_vibe.z)) return false;
    mavlink_message_t m;
    mavlink_msg_vibration_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m, uint64_t(t) * 1000u,
        s.icm_vibe.x, s.icm_vibe.y, s.icm_vibe.z, s.icm_clip[0], s.icm_clip[1], s.icm_clip[2]);
    return mav::tx(m);
}
#endif

static bool sendScaledPressure(const Snap& s, uint32_t t) {
    if (!s.sensors_valid || !s.depth_ok || !isfinite(s.pressure) ||
        !isfinite(s.wtemp) || s.wtemp * 100.0f < INT16_MIN || s.wtemp * 100.0f > INT16_MAX) return false;
    mavlink_message_t m;
    mavlink_msg_scaled_pressure2_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m, t,
        s.pressure, 0.0f, (int16_t)(s.wtemp * 100.0f), 0);
    return mav::tx(m);
}

// A full UART or a missed sensor snapshot is not a transmitted sample.
// Retry from the next live snapshot. Preserve phase across small slips,
// but never repay a long blackout with a burst of old depth data.
static void servicePressure(const Snap& s, uint32_t now, uint16_t interval, uint32_t& last) {
    const uint32_t elapsed = now - last;
    if (!interval || elapsed < interval || !sendScaledPressure(s, now)) return;
    last = elapsed - interval < interval / 2u ? last + interval : now;
}

static bool sendVfrHud(const Snap& s) {
    if (!s.sensors_valid || !s.depth_ok || !isfinite(s.depth) || !isfinite(s.yaw)) return false;
    mavlink_message_t m;
    float hdg = fmodf(s.yaw, 6.28318530718f) * 57.2957795f;
    if (hdg < 0) hdg += 360.0f;
    mavlink_msg_vfr_hud_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        0.0f, 0.0f, (int16_t)hdg, (uint16_t)s.throttle_pct, -s.depth, 0.0f);
    return mav::tx(m);
}

static void sendBattery(uint8_t id, float volts, float amps) {
    mavlink_message_t m;
    uint16_t voltages[10];
    voltages[0] = isfinite(volts) && volts > 0 && volts < 65.535f
                   ? (uint16_t)(volts * 1000.0f) : UINT16_MAX;
    for (int i = 1; i < 10; ++i) voltages[i] = UINT16_MAX;
    uint16_t voltages_ext[4] = {0, 0, 0, 0};
    int16_t curr_ca = isfinite(amps) && amps > 0.001f && amps < 327.68f
                       ? (int16_t)(amps * 100.0f) : -1; // cA, -1 = unknown
    mavlink_msg_battery_status_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        id, id == 0 ? MAV_BATTERY_FUNCTION_AVIONICS : MAV_BATTERY_FUNCTION_PROPULSION,
        MAV_BATTERY_TYPE_UNKNOWN, INT16_MAX,
        voltages, curr_ca, -1, -1, -1, 0, MAV_BATTERY_CHARGE_STATE_UNDEFINED,
        voltages_ext, 0, 0);
    mav::tx(m);
}

// Both packs on the battery rate. Shared by the normal path and a parameter download, so a
// download cannot silently stop the companion's battery reads (issue #53).
static void sendBatteries(const Snap& s) {
    if (s.pm1_present) sendBattery(0, s.pm1, s.curr);   // current on the main battery
    if (s.pm2_present) sendBattery(1, s.pm2, 0);
}

static bool sendSysStatus(const Snap& s) {
    mavlink_message_t m;
    // Advertise IMU + baro + control subsystems (mag omitted — it's disabled).
    uint32_t sensors = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL |
                       MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE | MAV_SYS_STATUS_AHRS |
                       MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL |
                       MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION |
                       MAV_SYS_STATUS_SENSOR_YAW_POSITION |
                       MAV_SYS_STATUS_SENSOR_Z_ALTITUDE_CONTROL;
#if THRUSTER_BACKEND == THRUSTER_PICO
    sensors |= MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS;
#endif
    // Health must reflect reality — this used to report every subsystem healthy
    // unconditionally, so the GCS showed a good AHRS even with the IMU dropped out.
    uint32_t health = sensors;
#if THRUSTER_BACKEND == THRUSTER_PICO
    const auto* frame = frames::get(mixer::activeFrameClass());
    const int count = frame ? frame->n : NUM_THRUSTERS;
    const uint8_t expected = (uint8_t)((1u << count) - 1u);
    if (!s.thr_link_ok || ((s.esc_fault | s.esc_starting) & expected) ||
        (g_params.dshot_bidir >= 0.5f && (s.esc_present & expected) != expected))
        health &= ~(uint32_t)MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS;
#endif
    if (!s.imu_ok) {
        health &= ~(uint32_t)(MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL |
                              MAV_SYS_STATUS_AHRS |
                              MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION |
                              MAV_SYS_STATUS_SENSOR_YAW_POSITION);
    }
    if (!s.depth_ok) {
        health &= ~(uint32_t)(MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE |
                              MAV_SYS_STATUS_SENSOR_Z_ALTITUDE_CONTROL);
    }
    // The summary battery is the propulsion pack watched by the battery failsafe.
    uint16_t vbat = s.pm2_present && isfinite(s.pm2) && s.pm2 > 0 && s.pm2 < 65.535f
                    ? (uint16_t)(s.pm2 * 1000.0f) : UINT16_MAX;
    // LEAK on the EXTENDED sensor-health bitfield. It was carried only as a
    // NAMED_VALUE_FLOAT, multiplexed with MV_STATE/WTEMP/GAIN -- and pymavlink caches exactly
    // one message per msgid, so whichever arrived last won and leak DETECTION on the companion
    // was probabilistic. A flooding hull is not something to report by lottery. Here it is a
    // dedicated bit that a temperature reading cannot overwrite.
    //
    // Health-bit semantics are inverted by MAVLink convention: bit SET = healthy = DRY.
    // The vehicle-side failsafe (task_control_loop) and the pre-arm (arming.cpp) are
    // untouched and remain the actual safety mechanism -- this is a REPORTING fix.
    const uint32_t ext_present = MAV_SYS_STATUS_SENSOR_LEAK;
    const uint32_t ext_enabled = (g_params.leak_en > 0.5f) ? MAV_SYS_STATUS_SENSOR_LEAK : 0u;
    const uint32_t ext_health  = s.leak ? 0u : MAV_SYS_STATUS_SENSOR_LEAK;
    // EXTENSION_USED belongs in `present` only -- it announces that the *_extended words are
    // meaningful, and is not itself a sensor that can be enabled or healthy.
    // Arg order after msg: present, enabled, health, load, voltage, current,
    // battery_remaining, drop_rate, errors_comm, errors_count1..4, then the THREE extended
    // words. The trailing zeros here WERE those extended words -- they are replaced, not
    // appended to.
    const auto rx = mav::rxDiagnostics();
    mavlink_msg_sys_status_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        sensors | (uint32_t)MAV_SYS_STATUS_EXTENSION_USED, sensors, health, 0,
        vbat, -1, -1, rx.drop_rate_comm, rx.errors_comm, 0, 0, 0, 0,
        ext_present, ext_enabled, ext_health);
    return mav::tx(m);
}

static bool sendPowerStatus(const Snap& s) {
    mavlink_message_t m;
    mavlink_msg_power_status_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        5000, (uint16_t)(s.pm2 * 1000.0f), 0);
    return mav::tx(m);
}

// Packed for a listener that asked for them (SET_MESSAGE_INTERVAL on TUNNEL): packed_names.h.
static PackedNames s_packed;
static uint32_t s_packed_ms = 0;      // when it was last asked for

// Diagnostics, names and traces go out only while the wire is nearly idle. 115200 baud carries
// 115 bytes in a 10 ms pass, and whatever stands in the buffer delays the next ATTITUDE. They
// were let in while half the buffer (512 bytes, 45 ms) was free: the gyro reached the companion
// 33 ms late and 61 ms at the 95th percentile (pool, 2026-12-15), and the camera's speed is
// corrected with it. 60 bytes are 5 ms, plus the one message that started within them.
static constexpr int BACKGROUND_BYTES = 60;
static bool linkQuiet() { return mav::pending() + int(s_packed.waiting()) <= BACKGROUND_BYTES; }

static bool sendTunnel(uint16_t type, const uint8_t* payload, unsigned length) {
    uint8_t padded[MAVLINK_MSG_TUNNEL_FIELD_PAYLOAD_LEN] = {};
    memcpy(padded, payload, length);
    mavlink_message_t m;
    mavlink_msg_tunnel_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m, 0, 0, type, uint8_t(length), padded);
    return mav::tx(m);
}

static void sendNamed(uint32_t t, const char* name, float v) {
    // The pack copies all ten name bytes whatever the string's length. Pad here, so a
    // shorter name is not read past its terminator and onto the wire.
    char padded[MAVLINK_MSG_NAMED_VALUE_FLOAT_FIELD_NAME_LEN] = {};
    strncpy(padded, name, sizeof(padded));
    mavlink_message_t m;
    mavlink_msg_named_value_float_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m, t, padded, v);
    if (s_packed.add(t, name, v, sendTunnel)) mav::tapOnly(m);
    else mav::tx(m);
}

static void sendPilotSource(const Snap& s, uint32_t now) {
    if (!s.control_valid) return;
    const bool fresh = s.pilot_source_valid && now - s.pilot_stamp_ms < MANUAL_FRESH_MS;
    const float source = fresh ? (float)((uint16_t(s.pilot_src_sys) << 8) | s.pilot_src_comp) : NAN;
    sendNamed(fresh ? s.pilot_stamp_ms : now, "PILOT_SRC", source);
}


static bool trySendStatusText(uint8_t severity, const char* text) {
    if (!text) return false;
    ui_log::set(text);    // mirror onto the OLED log ticker
    char padded[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN]{};
    strncpy(padded, text, sizeof(padded));
    mavlink_message_t m;
    mavlink_msg_statustext_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        severity, padded, 0, 0);
    return mav::txReliable(m);
}

void sendStatusText(uint8_t severity, const char* text) {
    (void)trySendStatusText(severity, text);
}

// --- cross-core STATUSTEXT queue ---------------------------------------------
// The Core-1 control loop must not write UART0 (a TX wait would stall the real-time
// loop), but it is where auto-disarms and failsafes
// are decided. So it queues the text here and Task_MAVLink drains it below.
static portMUX_TYPE s_qmux = portMUX_INITIALIZER_UNLOCKED;
static const uint8_t QCAP = 16;
struct QueuedStatus {
    char text[51]{};
    uint8_t order = 0;
    uint8_t severity = 0;
    bool used = false;
};
static QueuedStatus s_q[QCAP];
static uint8_t s_qcount = 0;
static int s_qsending = -1;
static uint32_t s_qdropped = 0;

// Caller holds s_qmux. Bounded ranks keep FIFO order independent of uptime.
static void removeStatusSlot(int slot) {
    for (auto& item : s_q)
        if (item.used && item.order > s_q[slot].order) --item.order;
    s_q[slot].used = false;
    --s_qcount;
}

void queueStatusText(uint8_t severity, const char* text) {
    if (!text) return;
    portENTER_CRITICAL(&s_qmux);
    int slot = -1;
    for (int i = 0; i < QCAP; ++i) {
        if (!s_q[i].used) { slot = i; break; }
    }
    if (slot < 0) {
        // An in-flight slot stays reserved until TX succeeds or the attempt ends.
        for (int i = 0; i < QCAP; ++i) {
            if (i == s_qsending) continue;
            if (slot < 0 || s_q[i].severity > s_q[slot].severity ||
                (s_q[i].severity == s_q[slot].severity &&
                 s_q[i].order < s_q[slot].order)) slot = i;
        }
        if (s_qdropped != UINT32_MAX) ++s_qdropped;
        if (slot < 0 || severity >= s_q[slot].severity) {
            portEXIT_CRITICAL(&s_qmux);
            return;
        }
        removeStatusSlot(slot);
    }
    strncpy(s_q[slot].text, text, sizeof(s_q[slot].text) - 1);
    s_q[slot].text[sizeof(s_q[slot].text) - 1] = '\0';
    s_q[slot].severity = severity;
    s_q[slot].order = s_qcount++;
    s_q[slot].used = true;
    portEXIT_CRITICAL(&s_qmux);
}

// Bounded drain on Core 0, with priority/FIFO selection and UART outside the lock.
static void flushQueuedStatusText() {
    for (unsigned sent = 0; sent < 4; ++sent) {
        char text[51];
        uint8_t severity;
        portENTER_CRITICAL(&s_qmux);
        int slot = -1;
        for (int i = 0; i < QCAP; ++i) {
            if (!s_q[i].used) continue;
            if (slot < 0 || s_q[i].severity < s_q[slot].severity ||
                (s_q[i].severity == s_q[slot].severity &&
                 s_q[i].order < s_q[slot].order)) slot = i;
        }
        if (slot < 0) { portEXIT_CRITICAL(&s_qmux); break; }
        s_qsending = slot;
        memcpy(text, s_q[slot].text, sizeof(text));
        severity = s_q[slot].severity;
        portEXIT_CRITICAL(&s_qmux);
        const bool accepted = trySendStatusText(severity, text);
        portENTER_CRITICAL(&s_qmux);
        s_qsending = -1;
        if (accepted) removeStatusSlot(slot);
        portEXIT_CRITICAL(&s_qmux);
        if (!accepted) return;
    }
    portENTER_CRITICAL(&s_qmux);
    const uint32_t dropped = s_qcount == 0 ? s_qdropped : 0;
    portEXIT_CRITICAL(&s_qmux);
    if (dropped) {
        char text[51];
        snprintf(text, sizeof(text), "%s%lu status messages dropped",
                 dropped == UINT32_MAX ? ">=" : "", (unsigned long)dropped);
        if (trySendStatusText(MAV_SEVERITY_WARNING, text)) {
            portENTER_CRITICAL(&s_qmux);
            s_qdropped -= dropped;
            portEXIT_CRITICAL(&s_qmux);
        }
    }
}

// --- QGC compass-cal streaming (ardupilotmega MAG_CAL_*) ---------------------
static void sendMagProgress(uint8_t pct) {
    mavlink_message_t m;
    uint8_t completion_mask[10] = {0};
    mavlink_msg_mag_cal_progress_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        0 /*compass_id*/, 1 /*cal_mask*/, MAG_CAL_RUNNING_STEP_TWO,
        0 /*attempt*/, pct, completion_mask, 0, 0, 0);
    mav::tx(m);
}

static void sendMagReport(bool ok, float ox, float oy, float oz) {
    mavlink_message_t m;
    mavlink_msg_mag_cal_report_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        0 /*compass_id*/, 1 /*cal_mask*/, ok ? MAG_CAL_SUCCESS : MAG_CAL_FAILED,
        1 /*autosaved*/, ok ? 5.0f : 100.0f, ox, oy, oz,
        1.0f, 1.0f, 1.0f, 0, 0, 0, 0, 0, 0, 1.0f);
    mav::tx(m);
}

// Do not rely on observing routine transitions: start+abort can happen between
// two comms snapshots. Clear each sticky marker only after UART TX accepts it.
// TX acceptance is not receipt/acknowledgement; clients must fail unconfirmed if
// either marker is missing. No state mutex is held while waiting for UART space.
static void sendMotorDetectReport(const MotorDetectReport& report) {
    if (report.run_id == 0) return;
    char b[50];
    if (report.start_pending) {
        snprintf(b, sizeof(b), "MotorDetect start: %lu", (unsigned long)report.run_id);
        if (!trySendStatusText(MAV_SEVERITY_INFO, b)) return;
        StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(3));
        if (!lk.ok() || g_state.cal.motor_detect.run_id != report.run_id) return;
        g_state.cal.motor_detect.start_pending = false;
    }
    if (!report.terminal_pending) return;
    const char* result = report.result == CalResult::SUCCESS ? "SUCCESS"
                       : report.result == CalResult::FAIL ? "FAIL"
                       : report.result == CalResult::ABORT ? "ABORT" : nullptr;
    if (!result) return;
    const uint8_t severity = report.result == CalResult::SUCCESS ? MAV_SEVERITY_INFO
                           : report.result == CalResult::FAIL ? MAV_SEVERITY_ERROR
                           : MAV_SEVERITY_WARNING;
    snprintf(b, sizeof(b), "MotorDetect result: %lu %s valid=%02X",
             (unsigned long)report.run_id, result, (unsigned)report.valid_mask);
    if (!trySendStatusText(severity, b)) return;
    {
        StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(3));
        if (!lk.ok() || g_state.cal.motor_detect.run_id != report.run_id) return;
        g_state.cal.motor_detect.terminal_pending = false;
    }
    // Compatibility diagnostics, frozen at completion. Neither line implies
    // SUCCESS: only the correlated terminal result and full valid mask do.
    char detected[50] = "MotorDetect:", effective[50] = "MotorDetect eff:";
    for (int i=0; i<NUM_THRUSTERS; ++i) {
        char t[4];
        snprintf(t, sizeof(t), " %c", report.motor_dir[i] < 0 ? '-' : '+');
        strncat(detected, t, sizeof(detected)-strlen(detected)-1);
        const int8_t pdir = g_params.mot_dir[i] < 0 ? -1 : 1;
        snprintf(t, sizeof(t), " %c", report.motor_dir[i]*pdir < 0 ? '-' : '+');
        strncat(effective, t, sizeof(effective)-strlen(effective)-1);
    }
    sendStatusText(MAV_SEVERITY_INFO, detected);
    sendStatusText(MAV_SEVERITY_INFO, effective);
}

static void sendSensorCalReport(const SensorCalReport& report) {
    if (!report.run_id) return;
    char text[50];
    if (report.start_pending) {
        snprintf(text, sizeof(text), "Cal start: %lu type=%u",
                 (unsigned long)report.run_id, (unsigned)report.routine);
        if (!trySendStatusText(MAV_SEVERITY_INFO, text)) return;
        StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(3));
        if (!lk.ok() || g_state.cal.sensor_report.run_id != report.run_id) return;
        g_state.cal.sensor_report.start_pending = false;
    }
    if (!report.terminal_pending) return;
    const char* result = report.result == CalResult::SUCCESS ? "SUCCESS"
                       : report.result == CalResult::ABORT ? "ABORT" : "FAIL";
    const char* reason = "none";
    switch (report.reason) {
        case CalFailure::MOTION: reason = "motion"; break;
        case CalFailure::IMU: reason = "imu"; break;
        case CalFailure::PRESSURE: reason = "pressure"; break;
        case CalFailure::RANGE: reason = "range"; break;
        case CalFailure::TIMEOUT: reason = "timeout"; break;
        case CalFailure::CANCELLED: reason = "cancelled"; break;
        case CalFailure::UNSUPPORTED: reason = "unsupported"; break;
        case CalFailure::OUTPUT_BUSY: reason = "output"; break;
        default: break;
    }
    snprintf(text, sizeof(text), "Cal result: %lu %s %s",
             (unsigned long)report.run_id, result, reason);
    if (!trySendStatusText(report.result == CalResult::SUCCESS ? MAV_SEVERITY_INFO
                                                             : MAV_SEVERITY_WARNING, text)) return;
    StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(3));
    if (lk.ok() && g_state.cal.sensor_report.run_id == report.run_id)
        g_state.cal.sensor_report.terminal_pending = false;
}

// Watch the calibration state and emit QGC-facing progress/result messages.
static void updateCalReports(uint32_t now) {
    static uint8_t s_last_seq = 0;
    static uint32_t s_last_prog = 0;

    CalRoutine routine = CalRoutine::NONE, last = CalRoutine::NONE;
    CalResult result = CalResult::NONE;
    uint8_t seq = 0;
    float prog = 0, ox = 0, oy = 0, oz = 0;
    MotorDetectReport motor_detect;
    SensorCalReport sensor_report;
    {
        StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(3));
        if (!lk.ok()) return;
        routine = g_state.cal.routine;
        last = g_state.cal.last_routine;
        result = g_state.cal.result;
        seq = g_state.cal.result_seq;
        prog = g_state.cal.progress;
        ox = g_state.cal.mag_offset.x; oy = g_state.cal.mag_offset.y; oz = g_state.cal.mag_offset.z;
        motor_detect = g_state.cal.motor_detect;
        sensor_report = g_state.cal.sensor_report;
    }

    sendMotorDetectReport(motor_detect);
    sendSensorCalReport(sensor_report);

    // Live compass progress while the MAG routine runs.
    if (routine == CalRoutine::MAG && now - s_last_prog >= 200) {
        s_last_prog = now;
        sendMagProgress((uint8_t)(prog * 100.0f));
    }

    // On completion (result_seq bumped), report the outcome.
    if (seq != s_last_seq) {
        s_last_seq = seq;
        bool ok = (result == CalResult::SUCCESS);
        switch (last) {
            case CalRoutine::MAG:
                sendMagReport(ok, ox, oy, oz);
                break;
            case CalRoutine::ACCEL_6PT:
                sendStatusText(MAV_SEVERITY_INFO, ok ? "Calibration successful" : "Calibration FAILED");
                break;
            case CalRoutine::GYRO:
                sendStatusText(ok ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING,
                               ok ? "Gyro calibration complete" : "Gyro calibration failed");
                break;
            case CalRoutine::BARO_ZERO:
                sendStatusText(ok ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING,
                               ok ? "Barometer calibration complete" : "Barometer calibration failed");
                break;
            case CalRoutine::LEVEL:
                sendStatusText(ok ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING,
                               ok ? "Level calibration complete" : "Level calibration failed");
                break;
            case CalRoutine::MOTOR_DETECT:
                // Reported by the independent sticky slot, not the uint8 edge.
                break;
            default:
                break;
        }
    }
}

// --- public ------------------------------------------------------------------
void sendHeartbeatNow() {
    Snap s; snapshot(s); sendHeartbeat(s);
}

void sendBootIdentity() {
    // Honest own-name boot banner — Hengla firmware, no autopilot spoof of any kind.
    mavlink_message_t m;
    char banner[50];
    snprintf(banner, sizeof(banner), "%s ready", HENGLA_FW_VERSION_STR);
    mavlink_msg_statustext_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        MAV_SEVERITY_INFO, banner, 0, 0);
    mav::tx(m);
}

bool sendAutopilotVersion() {
    mavlink_message_t m;
    // flight_custom_version is 8 bytes, NOT null-terminated by the protocol — copy at
    // most 8 and leave the rest zeroed rather than relying on strncpy semantics.
    uint8_t custom[8] = {0};
    { const char* n = HENGLA_MAV_CUSTOM_VER;
      for (int i = 0; i < 8 && n[i]; ++i) custom[i] = (uint8_t)n[i]; }
    uint8_t build_id[16] = {0};
    uint32_t identity_schema = 0;
    const auto* app = esp_ota_get_app_description();
    if (app && app->magic_word == ESP_APP_DESC_MAGIC_WORD) {
        bool known = false;
        for (uint8_t byte : app->app_elf_sha256) known = known || byte != 0;
        if (known) {
            memcpy(build_id, app->app_elf_sha256, sizeof(build_id));
            identity_schema = SROT_BUILD_ID_SCHEMA;
        }
    }
    uint64_t caps = MAV_PROTOCOL_CAPABILITY_MAVLINK2 |
                    MAV_PROTOCOL_CAPABILITY_PARAM_FLOAT |
                    MAV_PROTOCOL_CAPABILITY_COMMAND_INT |
                    MAV_PROTOCOL_CAPABILITY_MISSION_INT;
    // Real Hengla version. Vendor id = the SROT board, product id = this firmware.
    //
    // middleware_sw_version carries SROT_FW_BEHAVIOUR_REV. We have no middleware, so the
    // field was 0 and free, and this is the ONLY place a companion can learn what this
    // firmware DOES rather than what version string it calls itself.
    //
    // Why it has to be on the wire at all: the ROS workspace removed its host-side MOVE_STOP brake
    // because rev 2 brakes on-board. Old firmware + new host = the hull COASTS on every
    // stop and abort, silently. Their check for that was a pytest that reads this repo's
    // headers off disk -- which skips on the Jetson, where the firmware source is not
    // checked out, i.e. it protects nothing on the vehicle. A number they can read at
    // connect time does.
    //
    // 0 therefore means "firmware older than 2026-08-01", NOT "unknown" -- a companion is
    // correct to treat 0 as rev 1 and fail closed. Never send 0 from a build that has a
    // meaningful revision.
    mavlink_msg_autopilot_version_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        caps, HENGLA_FW_VERSION_PACKED, SROT_FW_BEHAVIOUR_REV, identity_schema, 0,
        custom, build_id, build_id + 8, HENGLA_MAV_VENDOR_ID, HENGLA_MAV_PRODUCT_ID, 0, nullptr);
    return mav::tx(m);
}

// One-shot requests use the same encoders and health gates as scheduled telemetry.
uint8_t requestMessage(uint32_t id) {
    if (id == MAVLINK_MSG_ID_DEBUG_FLOAT_ARRAY)
        return sendRpmEvidence() ? MAV_RESULT_ACCEPTED : MAV_RESULT_TEMPORARILY_REJECTED;
    if (id == MAVLINK_MSG_ID_AUTOPILOT_VERSION)
        return sendAutopilotVersion() ? MAV_RESULT_ACCEPTED : MAV_RESULT_TEMPORARILY_REJECTED;
    switch (id) {
        case MAVLINK_MSG_ID_HEARTBEAT:
        case MAVLINK_MSG_ID_ATTITUDE:
        case MAVLINK_MSG_ID_SCALED_IMU2:
        case MAVLINK_MSG_ID_SCALED_PRESSURE2:
        case MAVLINK_MSG_ID_VFR_HUD:
        case MAVLINK_MSG_ID_SYS_STATUS:
        case MAVLINK_MSG_ID_POWER_STATUS:
            break;
        default: return MAV_RESULT_UNSUPPORTED;
    }
    Snap s;
    snapshot(s);
    if (!s.control_valid || !s.sensors_valid) return MAV_RESULT_TEMPORARILY_REJECTED;
    const uint32_t now = millis();
    bool sent = false;
    switch (id) {
        case MAVLINK_MSG_ID_HEARTBEAT: sent = sendHeartbeat(s); break;
        case MAVLINK_MSG_ID_SYS_STATUS: sent = sendSysStatus(s); break;
        case MAVLINK_MSG_ID_POWER_STATUS: sent = sendPowerStatus(s); break;
        case MAVLINK_MSG_ID_ATTITUDE:
            if (!s.imu_ok) return MAV_RESULT_TEMPORARILY_REJECTED;
            sent = sendAttitude(s, now);
            break;
        case MAVLINK_MSG_ID_SCALED_IMU2:
            if (!s.imu_ok) return MAV_RESULT_TEMPORARILY_REJECTED;
            sent = sendScaledImu(s, now);
            break;
        case MAVLINK_MSG_ID_SCALED_PRESSURE2:
            if (!s.depth_ok) return MAV_RESULT_TEMPORARILY_REJECTED;
            sent = sendScaledPressure(s, now);
            break;
        case MAVLINK_MSG_ID_VFR_HUD:
            if (!s.depth_ok) return MAV_RESULT_TEMPORARILY_REJECTED;
            sent = sendVfrHud(s);
            break;
    }
    return sent ? MAV_RESULT_ACCEPTED : MAV_RESULT_TEMPORARILY_REJECTED;
}

// COMMAND_ACK addressed back to the move's sender (Jetson), carrying progress %.
// A tokened request's ACK carries its token above the detail byte (move_token.h).
static bool sendMoveAck(uint8_t sys, uint8_t comp, uint8_t result, uint8_t progress,
                        int32_t detail = 0, int32_t token = 0, uint16_t command = MAV_CMD_SROT_MOVE) {
    mavlink_message_t m;
    mavlink_msg_command_ack_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        command, result, progress, srotMoveAckParam2(token, detail), sys, comp);
    return mav::txReliable(m);
}

struct MoveReceipt {
    uint8_t sys, comp, result, progress;
    int32_t token, detail;
};
static MoveReceipt s_move_receipts[4]{};
static unsigned s_next_move_receipt = 0;

bool repeatMoveAck(uint8_t sys, uint8_t comp, int32_t token) {
    if (token <= 0) return false;
    for (const auto& reply : s_move_receipts) {
        if (reply.token == token && reply.sys == sys && reply.comp == comp) {
            sendMoveAck(sys, comp, reply.result, reply.progress, reply.detail, token);
            return true;
        }
    }
    return false;
}

// What this firmware does with SROT_MOVE that an older one does not, as bits.
// A client that sends a token needs to know a reply without one is not its own.
static void sendMoveCapability(uint32_t now) {
    // Ten bytes, zero-padded: the packer copies the whole name field, and the
    // LoRa tap compares all of it.
    static constexpr char name[10] = "MOVE_CAP";
    sendNamed(now, name, (float)SROT_MOVE_CAP_TOKEN);
    sendNamed(now, "USER_CAP", 1.0f);
}

static uint8_t moveResult(MoveOutcome outcome) {
    switch (outcome) {
        case MoveOutcome::REACHED:
        case MoveOutcome::TOUCHED: return MAV_RESULT_ACCEPTED;
        case MoveOutcome::CANCELLED: return MAV_RESULT_CANCELLED;
        case MoveOutcome::FAILED: return MAV_RESULT_FAILED;
        case MoveOutcome::TIMED_OUT:
        case MoveOutcome::NONE:
        default: return MAV_RESULT_FAILED;
    }
}

// Completion is explicit and sequence-bound. Neither a failed snapshot nor an
// idle phase implies success. Preserve the chosen result/address across TX retries.
static void updateMove(const Snap& s, uint32_t now) {
    if (!s.control_valid) return;
    static uint32_t s_seq = 0, s_registered_seq = 0, t_ack = 0, s_track_ms = 0;
    static bool s_seen_active = false, s_resolved = false;
    static uint8_t s_src_sys = 0, s_src_comp = 0;
    static uint8_t s_result = MAV_RESULT_IN_PROGRESS;
    static int32_t s_detail = 0, s_token = 0;

    auto setOutcome = [&](MoveOutcome outcome) {
        s_result = moveResult(outcome);
        s_detail = 0;
        if (outcome == MoveOutcome::TIMED_OUT) s_detail = SROT_MOVE_DETAIL_TIMED_OUT;
        if (outcome == MoveOutcome::REACHED) s_detail = SROT_MOVE_DETAIL_REACHED;
#ifdef SROT_DISTANCE_CONTROL
        if (outcome == MoveOutcome::VELOCITY_LOST) s_detail = SROT_MOVE_DETAIL_VELOCITY_LOST;
        if (outcome == MoveOutcome::TARGET_LOST) s_detail = SROT_MOVE_DETAIL_TARGET_LOST;
        if (outcome == MoveOutcome::TOUCHED) s_detail = SROT_MOVE_DETAIL_TOUCHED;
#endif
    };

    auto terminal = [&]() -> bool {
        const uint8_t pct = s_result == MAV_RESULT_ACCEPTED ? 100 : 0;
        if (!sendMoveAck(s_src_sys, s_src_comp, s_result, pct, s_detail, s_token)) return false;
        if (s_token) {
            s_move_receipts[s_next_move_receipt] = {s_src_sys, s_src_comp, s_result, pct,
                                                   s_token, s_detail};
            s_next_move_receipt = (s_next_move_receipt + 1) %
                (sizeof(s_move_receipts) / sizeof(s_move_receipts[0]));
        }
        sendNamed(now, "MV_STATE", 0); // phase values are unchanged
        sendNamed(now, "MV_PROG", s_result == MAV_RESULT_ACCEPTED ? 1.0f : 0.0f);
        s_resolved = true;
        return true;
    };

    if (s.mv_seq != 0 && s.mv_seq != s_seq) {
        if (s_seq != 0 && !s_resolved) {
            if (s_result == MAV_RESULT_IN_PROGRESS) {
                setOutcome(s.mv_displaced_seq == s_seq ? s.mv_displaced_outcome :
                    s.mv_done_seq == s_seq ? s.mv_done_outcome : MoveOutcome::CANCELLED);
            }
            if (!terminal()) return; // keep old peer/result until this frame is accepted
        }
        s_seq = s.mv_seq; t_ack = 0; s_seen_active = false; s_track_ms = now;
        s_resolved = false; s_result = MAV_RESULT_IN_PROGRESS; s_detail = 0;
        s_src_sys = s.mv_src_sys; s_src_comp = s.mv_src_comp; s_token = s.mv_token;
    }
    if (s_seq != s_registered_seq) {
        StateLock lk(g_state.mtx_control, 0);
        if (lk.ok() && g_state.control.mv_seq == s_seq) {
            g_state.control.mv_tracked_seq = s_registered_seq = s_seq;
        }
    }
    if (s_seq == 0 || s_resolved) return;
    const bool running = s.mv_running_seq == s_seq;
    if (running) s_seen_active = true;

    if (s_result == MAV_RESULT_IN_PROGRESS) {
        if (s.mv_done_seq == s_seq) {
            setOutcome(s.mv_done_outcome);
        } else if (s.mv_retired_seq == s_seq) {
            setOutcome(MoveOutcome::CANCELLED);
        } else if (!s_seen_active && s.mode != (uint8_t)FlightMode::AUTO &&
                   (now-s_track_ms) > 500) {
            // Existing refused-AUTO escape hatch, now retried on TX failure too.
            s_result = MAV_RESULT_FAILED;
            s_detail = SROT_MOVE_DETAIL_NOT_STARTED;
        }
    }
    if (s_result != MAV_RESULT_IN_PROGRESS) { terminal(); return; }
    if (now-t_ack >= 300) {
        t_ack = now;
        const uint8_t pct = running ? (uint8_t)constrain(s.mv_progress*100.0f, 0.0f, 99.0f) : 0;
        sendMoveAck(s_src_sys, s_src_comp, MAV_RESULT_IN_PROGRESS, pct, 0, s_token);
        sendNamed(now, "MV_STATE", running ? (float)s.mv_state : 0.0f);
        sendNamed(now, "MV_PROG", running ? s.mv_progress : 0.0f);
        sendNamed(now, "MV_TYPE", (float)s.mv_type);
    }
}

// USER manoeuvres retain their request/result until reliable TX and retirement both succeed.
bool repeatManoeuvreAck(uint8_t sys, uint8_t comp, uint16_t command, float request_p1) {
    ManoeuvreCommand ticket;
    {
        StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(3));
        if (!lk.ok()) return false;
        ticket = g_state.control.manoeuvre;
    }
    if (!ticket.seq || ticket.pending || ticket.outcome == MoveOutcome::NONE ||
        ticket.command != command || ticket.source_system != sys ||
        ticket.source_component != comp || ticket.request_p1 != request_p1) return false;
    sendMoveAck(sys, comp, moveResult(ticket.outcome),
                ticket.outcome == MoveOutcome::REACHED ? 100 : 0,
                (int32_t)ticket.reason, 0, command);
    return true;
}

static void updateManoeuvre(uint32_t now) {
    ManoeuvreCommand ticket;
    {
        StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(3));
        if (!lk.ok()) return;
        auto& control = g_state.control;
        auto& current = control.manoeuvre;
        if (!current.pending) return;
        if (control.kill_inhibit) current.finish(MoveOutcome::FAILED, ManoeuvreReason::POWER);
        else if (control.failsafe_surface || control.mode == FlightMode::SURFACE)
            current.finish(MoveOutcome::FAILED, ManoeuvreReason::FAILSAFE);
        else if (!control.armed) current.finish(MoveOutcome::CANCELLED, ManoeuvreReason::DISARM);
        else if (control.mode != current.mode)
            current.finish(MoveOutcome::CANCELLED, ManoeuvreReason::MODE_CHANGE);
        else if (current.outcome == MoveOutcome::NONE &&
                 now - current.admitted_ms >= (uint32_t)(SROT_MOVE_MAX_DURATION_S * 1000)) {
            current.finish(MoveOutcome::TIMED_OUT, ManoeuvreReason::TIMEOUT);
            control.mode = FlightMode::STABILIZE;
            control.sp_stamp_ms = 0;
            control.pilot_resume_pending = true;
            control.pilot_resume_after_ms = now;
        }
        ticket = current;
    }
    static uint32_t sent_seq = 0, progress_seq = 0, last_progress_ms = 0;
    static bool seen_start = false;
    if (ticket.outcome == MoveOutcome::NONE) {
        if (progress_seq == ticket.seq && seen_start == ticket.started && now - last_progress_ms < 500)
            return;
        const uint8_t progress = ticket.started
            ? (uint8_t)constrain(1 + ticket.progress * 98, 1, 99) : 0;
        if (sendMoveAck(ticket.source_system, ticket.source_component, MAV_RESULT_IN_PROGRESS,
                        progress, 0, 0, ticket.command)) {
            progress_seq = ticket.seq;
            seen_start = ticket.started;
            last_progress_ms = now;
        }
        return;
    }
    if (sent_seq != ticket.seq) {
        if (!sendMoveAck(ticket.source_system, ticket.source_component, moveResult(ticket.outcome),
                         ticket.outcome == MoveOutcome::REACHED ? 100 : 0,
                         (int32_t)ticket.reason, 0, ticket.command)) return;
        sent_seq = ticket.seq;
    }
    StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(3));
    if (lk.ok() && g_state.control.manoeuvre.seq == ticket.seq)
        g_state.control.manoeuvre.pending = false;
}

// --- runtime stream rates (MAV_CMD_SET_MESSAGE_INTERVAL, 511) -----------------
//
// These were hardcoded literals, which made the fixed 10 Hz ATTITUDE the hard ceiling for
// every loop the companion runs — it could not turn it up for a control loop or down for a
// slow link, and with neither 511 nor REQUEST_DATA_STREAM (66) implemented there was no
// standard mechanism at all (COMPANION_FEEDBACK.md §5).
//
// `ms` is the live interval; `def_ms` is what a `0` request restores. 0 in `ms` means the
// stream is DISABLED (a -1 request), which is why the send tests below check it.
struct StreamRate { uint32_t msgid; uint16_t ms; uint16_t def_ms; };
static StreamRate s_rates[] = {
    { MAVLINK_MSG_ID_HEARTBEAT,         1000, 1000 },
    { MAVLINK_MSG_ID_SYS_STATUS,         500,  500 },
    { MAVLINK_MSG_ID_ATTITUDE,           100,  100 },
    { MAVLINK_MSG_ID_SCALED_IMU2,        100,  100 },
    { MAVLINK_MSG_ID_SCALED_PRESSURE2,   200,  200 },
    { MAVLINK_MSG_ID_VFR_HUD,            200,  200 },
    { MAVLINK_MSG_ID_BATTERY_STATUS,    1000, 1000 },
    { MAVLINK_MSG_ID_POWER_STATUS,      1000, 1000 },
    { MAVLINK_MSG_ID_ESC_STATUS,         200,  200 },
    { MAVLINK_MSG_ID_DEBUG_FLOAT_ARRAY,    0,    0 },
    { MAVLINK_MSG_ID_NAMED_VALUE_FLOAT,  500,  500 },
};
static const int N_RATES = (int)(sizeof(s_rates) / sizeof(s_rates[0]));

// Floor on any requested interval. 20 ms = 50 Hz; ATTITUDE at that rate is ~1.8 kB/s, about
// 16 % of a 115200 link. Without a floor a companion can ask for 1 kHz and starve the
// PARAM_VALUE and COMMAND_ACK traffic that missions depend on.
static const uint16_t RATE_MIN_MS = 20;
static const uint16_t RATE_MAX_MS = 10000;

static uint16_t rateMs(uint32_t msgid) {
    for (int i = 0; i < N_RATES; ++i) if (s_rates[i].msgid == msgid) return s_rates[i].ms;
    return 0;
}

bool setMessageInterval(uint32_t msgid, int32_t interval_us) {
    // HEARTBEAT may be re-rated but never disabled, and the REFUSAL is explicit rather than
    // being swallowed by the output-side fallback. Accepting a disable and then transmitting
    // anyway would make GET_MESSAGE_INTERVAL report a state the vehicle is not in — the
    // companion would believe it had silenced the one message its liveness test keys on.
    if (msgid == MAVLINK_MSG_ID_HEARTBEAT && interval_us < 0) return false;
    if (msgid == MAVLINK_MSG_ID_TUNNEL) {     // named values packed (> 0) or plain; no rate of its own
        s_packed_ms = millis();
        if (interval_us > 0) s_packed.start(uint16_t(esp_random()));
        else s_packed.stop();
        return true;
    }
    for (int i = 0; i < N_RATES; ++i) {
        if (s_rates[i].msgid != msgid) continue;
        if (interval_us < 0)       s_rates[i].ms = 0;                  // disable
        else if (interval_us == 0) s_rates[i].ms = s_rates[i].def_ms;  // restore default
        else {
            uint32_t ms = (uint32_t)interval_us / 1000u;
            if (ms < RATE_MIN_MS) ms = RATE_MIN_MS;
            if (ms > RATE_MAX_MS) ms = RATE_MAX_MS;
            s_rates[i].ms = (uint16_t)ms;
        }
        return true;
    }
    return false;   // not a stream we own -> caller replies DENIED
}

int32_t getMessageInterval(uint32_t msgid) {
    if (msgid == MAVLINK_MSG_ID_TUNNEL) return s_packed.on() ? 1000 : -1;
    for (int i = 0; i < N_RATES; ++i) {
        if (s_rates[i].msgid != msgid) continue;
        return s_rates[i].ms ? (int32_t)s_rates[i].ms * 1000 : -1;   // -1 = disabled
    }
    return 0;   // unknown -> "default", per the MAVLink convention
}

// CONFIG BANNER — announce the stored config that changes how the vehicle MOVES.
//
// Asked for by the ROS workspace (Round 8 §8.3/§8.4) after a real near-miss: FRAME_REVERSE lives in
// NVS, so SROT_FW_BEHAVIOUR_REV cannot describe it. Five commits shipped inside one 6->7 bump
// and their drift suite passed clean -- correctly, since it reads headers and no constant
// moved -- while the meaning of every axis command on that hull had changed. A monotonic
// integer describes COMPILED behaviour; on an architecture where we own every control loop,
// CONFIGURATION IS BEHAVIOUR, and it has to be visible to whoever is deciding whether to arm.
//
// Repeated, not boot-only. A boot-only line is missed by every GCS that connects after the
// board powers up, which is the normal case. The INFO line stops after a few repeats so a
// correctly configured vehicle goes quiet; the WARNING repeats for as long as the failsafe
// is actually widened, because a widened safety margin should stay noisy.
static void sendPicoBuildIdentity(uint32_t now) {
    tl_identity_t identity{};
    uint32_t stamp_ms = 0;
    {
        StateLock lk(g_state.mtx_thrusters, pdMS_TO_TICKS(2));
        if (lk.ok()) {
            const auto& thr = g_state.thrusters;
            const uint32_t snapshot_ms = millis();
            if (thr.link_ok && thr.pico_tlm_stamp_ms &&
                snapshot_ms - thr.pico_tlm_stamp_ms < PICO_LINK_TIMEOUT_MS &&
                thr.pico_identity_stamp_ms && snapshot_ms - thr.pico_identity_stamp_ms < TL_ID_TIMEOUT_MS) {
                identity = thr.pico_identity;
                stamp_ms = thr.pico_identity_stamp_ms;
            }
        }
    }
    if (!stamp_ms) { sendNamed(now, "PIC_SCHEMA", 0); return; }
    sendNamed(stamp_ms, "PIC_SCHEMA", identity.schema);
    sendNamed(stamp_ms, "PIC_PROTO", identity.protocol_rev);
    sendNamed(stamp_ms, "PIC_TARGET", identity.target);
    sendNamed(stamp_ms, "PIC_BACKND", identity.backend);
    for (unsigned i = 0; i < 8; ++i) {
        char name[10]; snprintf(name, sizeof(name), "PIC_B%u", i);
        const uint16_t word = (uint16_t)identity.build_id[2*i] |
                              (uint16_t)identity.build_id[2*i+1] << 8;
        sendNamed(stamp_ms, name, word);
    }
}

static void configBanner(uint32_t now) {
    static uint32_t t_last  = 0;
    static uint8_t  info_n  = 0;
    const uint32_t  PERIOD_MS = 60000;

    if (t_last != 0 && (now - t_last) < PERIOD_MS) return;
    t_last = now;

    const bool wildcard = (g_params.fs_gcs_enable > 0.5f) &&
                          ((int)lroundf(g_params.fs_gcs_compid) == 0);

    if (info_n < 3) {
        info_n++;
        char buf[90];
        int8_t d[NUM_THRUSTERS];
        { StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(2));
          for (int i = 0; i < NUM_THRUSTERS; ++i)
              d[i] = lk.ok() ? g_state.cal.motor_dir[i] : 1; }
        // MUST fit 50 chars -- STATUSTEXT.text is char[50]. The rev-9 wording
        // ("CFG rev10 FRAME_REVERSE=1 MOT_DIR=-1,1,1,1,1,1,1,-1") was 51 and lost its final
        // digit on the wire, which is worse than a shorter label: a truncated -1 reads as -.
        snprintf(buf, sizeof(buf),
                 "CFG r%d FR=%d DIR=%d,%d,%d,%d,%d,%d,%d,%d",
                 SROT_FW_BEHAVIOUR_REV,
                 g_params.frame_reverse > 0.5f ? 1 : 0,
                 (int)lroundf(g_params.mot_dir[0]) * d[0], (int)lroundf(g_params.mot_dir[1]) * d[1],
                 (int)lroundf(g_params.mot_dir[2]) * d[2], (int)lroundf(g_params.mot_dir[3]) * d[3],
                 (int)lroundf(g_params.mot_dir[4]) * d[4], (int)lroundf(g_params.mot_dir[5]) * d[5],
                 (int)lroundf(g_params.mot_dir[6]) * d[6], (int)lroundf(g_params.mot_dir[7]) * d[7]);
        queueStatusText(MAV_SEVERITY_INFO, buf);

        // Key point: PER-AXIS AUTHORITY, on a geometric frame only.
        //
        // A +-1 mixer calls every axis "1.0". On the arati-5 hull the axes differ
        // by 5.71x -- sway 2.000 against yaw 0.350, which is exactly the reduced
        // matrix's condition number -- so the per-axis PID gains must differ by the
        // same factor. Until this line existed nothing anywhere could read those
        // numbers: an operator tuning yaw against sway's scale was fighting a 5.7x
        // error with no way to see it. Same argument as FR and DIR above --
        // configuration is behaviour, and this is the configuration that decides
        // what a demand of 1.0 MEANS.
        //
        // A ROLL authority of 0.000 is the unactuated axis saying so on the wire.
        if (mixer::activeFrameClass() != 0) {
            sendNamed(now, "FRAME_ACT", (float)mixer::activeFrameClass());
            snprintf(buf, sizeof(buf),
                     "AUTH sw%.2f su%.2f hv%.2f pi%.2f rl%.2f yw%.2f",
                     (double)allocator::authority(allocator::AX_SWAY),
                     (double)allocator::authority(allocator::AX_SURGE),
                     (double)allocator::authority(allocator::AX_HEAVE),
                     (double)allocator::authority(allocator::AX_PITCH),
                     (double)allocator::authority(allocator::AX_ROLL),
                     (double)allocator::authority(allocator::AX_YAW));
            queueStatusText(MAV_SEVERITY_INFO, buf);
        }
    }

    // A bench affordance that became permanent is the failure this catches: with COMPID = 0
    // any station satisfies companionLost(), so in water a dead Jetson is indistinguishable
    // from a live GCS and the vehicle station-keeps instead of surfacing.
    if (wildcard) {
        queueStatusText(MAV_SEVERITY_WARNING,
                        "FS_GCS_COMPID=0 (wildcard) - ANY station feeds the companion "
                        "failsafe. Set 191 before diving.");
    }
}

#ifdef SROT_ICM42605
// A single completion stamp for all fields. Never queue an old window after
// a parameter download or a link stall. Keep headroom for primary telemetry.
static void sendNavTiming(uint32_t now, uint16_t namedInterval) {
    static const nav_timing::Window* closed = nullptr;
    static unsigned field = 0;
    static uint32_t end = 0;
    if (!namedInterval) return;
    if (now-end >= 5000 && now-end >= namedInterval) {
        closed = &nav_timing::closeWindow(now);
        end = now;
        field = 0;
    }
#ifdef SROT_ICM_CONTROL
    // With the trace on, the window goes out packed: three DEBUG_FLOAT_ARRAY messages
    // (about 0.8 kB) instead of 163 named values (about 5 kB), which the trace leaves
    // no room for. Before this, every water test ran with the trace on and the bus
    // timeouts, loop overruns and link drops were never seen in water.
    // Packed too for a companion that takes packed names: 163 more names do not fit in the
    // name table, and what does not fit goes out whole, at 30 bytes a value.
    if (g_params.ctrl_trace == 1 || s_packed.on()) {
        using nav_timing::Window;
        if (!closed || field >= Window::fieldCount || now-end >= 2500 || !linkQuiet()) return;
        float data[58];
        char unused[11];
        data[0] = Window::packedSchema;
        data[1] = field / Window::packedFields;
        for (unsigned j = 0; j < Window::packedFields; ++j, ++field)
            data[2+j] = field < Window::fieldCount ? closed->field(field, unused) : NAN;
        mavlink_message_t m;
        mavlink_msg_debug_float_array_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
            uint64_t(end) * 1000u, "NAV_TIMING", Window::packedId, data);
        mav::tx(m);
        return;
    }
#endif
    if (!closed || field >= nav_timing::Window::fieldCount || now-end >= 2500 || !linkQuiet()) return;
    char name[11];
#if defined(SROT_ICM_ARATI_MOUNT) && !defined(SROT_ICM_OUTPUT_ISOLATED)
    // Only publish the detailed lock profile once per six windows. Never
    // delay task rates, publication gaps or fields following the lock table.
    if (field == nav_timing::Window::baseFields + 6 && (end / 5000u) % 6u != 0)
        field = nav_timing::Window::sectionStart;
#endif
    const float value = closed->field(field++, name);
    sendNamed(end, name, value);
}
#endif

// At most one low-priority field per 100 Hz pass, after the control and
// navigation streams. Leave half the TX ring free for the next burst. Every
// field in one observation has the same ESP32 receipt time, even across ticks.
static void sendEscReplyRate(const Snap& s, uint16_t named_interval_ms, bool edtOnly = false) {
    static uint32_t window_stamp = 0;
    static uint8_t field = 0;
    // Where the per-ESC fields resume. Each window used to restart at M1, so on a busy
    // link the later ESCs were never reached: 2026-12-15, M7's temperature went silent
    // at 83 deg C while M1 kept reporting.
    static uint8_t edt_offset = 0;
    const uint32_t stamp = s.esc_stats_stamp_ms;
    if (!named_interval_ms || !s.thr_link_ok || !stamp ||
        millis() - stamp >= TL_ESC_STALE_MS || !s.esc_stats.window_ms) return;
    if (stamp != window_stamp) {
        if (window_stamp && named_interval_ms > TL_ESC_WINDOW_MS &&
            stamp - window_stamp < named_interval_ms) return;
        window_stamp = stamp;
        if (field > 4 * TL_NUM_THRUSTERS)
            edt_offset = uint8_t((edt_offset + field - 4 * TL_NUM_THRUSTERS) % (3 * TL_NUM_THRUSTERS));
        field = 0;
    }
    if (edtOnly && field < 4 * TL_NUM_THRUSTERS) field = 4 * TL_NUM_THRUSTERS;
    if (field >= 7 * TL_NUM_THRUSTERS || !linkQuiet()) return;
    if (field >= 4 * TL_NUM_THRUSTERS) {
        if (s.edt.schema != TL_EDT_SCHEMA || s.edt.uptime_ms != s.esc_stats.uptime_ms) return;
        // Skip unsupported fields. Zero temperature/status is meaningful.
        const uint8_t masks[] = {s.edt.voltage_valid, s.edt.temperature_valid, s.edt.status_valid};
        static const char* const names[] = {"ESC_V", "ESC_TEMP", "ESC_STAT"};
        while (field < 7 * TL_NUM_THRUSTERS) {
            const uint8_t index = uint8_t((field++ - 4 * TL_NUM_THRUSTERS + edt_offset) %
                                          (3 * TL_NUM_THRUSTERS));
            const uint8_t pin = index / 3, kind = index % 3;
            if (!(masks[kind] & s.esc_present & (1u << pin))) continue;
            const float values[] = {0.25f * s.edt.voltage_qv[pin], float(s.edt.temperature_c[pin]),
                                    float(s.edt.status[pin])};
            char name[11];
            snprintf(name, sizeof(name), "%s%u", names[kind], unsigned(pin + 1));
            sendNamed(stamp, name, values[kind]);
            return;
        }
        return;
    }
    const uint8_t pin = field / 4;
    const auto& counts = s.esc_stats.counts[pin];
    const uint16_t values[] = {counts.erpm, counts.edt, counts.crc_error, counts.none};
    static const char* const prefixes[] = {"ESC_ERPM", "ESC_EDT", "ESC_CRC", "ESC_NONE"};
    char name[11];
    snprintf(name, sizeof(name), "%s%u", prefixes[field % 4], unsigned(pin + 1));
    sendNamed(stamp, name, values[field % 4] * 1000.0f / s.esc_stats.window_ms);
    ++field;
}

#ifdef SROT_ICM_CONTROL
static void sendControlTrace() {
    // MAVLink 2 truncates the unused zero tail.
    if (g_params.ctrl_trace != 1 || !linkQuiet()) return;
    float data[58]{};
    uint64_t stamp;
    {
        StateLock lk(g_state.mtx_thrusters, 0);
        auto& slot = control_trace::slot;
        if (!lk.ok() || !slot.ready(esp_timer_get_time())) return;
        stamp = slot.stamp;
        memcpy(data, slot.data, sizeof(slot.data));
        slot.stamp = 0; // consume exactly once
    }
    mavlink_message_t m;
    mavlink_msg_debug_float_array_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m,
        stamp, "CTRL_TRACE", control_trace::ID, data);
    mav::tx(m);
}
#endif

#ifdef SROT_FUSED_DISTANCE
// VM_V: x, y the body velocity (forward, starboard, m/s), z the larger of the two
// axis sigmas. VM_STAT packs what carries each axis and what is known:
// source_x + 8 * source_y + 64 * flags (dead_reckoning.h); at most 16383, exact in a float.
static bool sendVelocityModel() {
    dead_reckoning::Published p;
    if (!dead_reckoning::latest(p)) return false;
    mavlink_message_t m;
    mavlink_msg_debug_vect_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m, "VM_V", p.t_us,
                                p.vx, p.vy, p.sigma_x > p.sigma_y ? p.sigma_x : p.sigma_y);
    if (!mav::tx(m)) return false;
    // VM_C, the current the model estimates, on the same board time as VM_V so
    // the companion joins them exactly: x, y body m/s^2, z the sigma. Only once
    // a fit predicts; before that nothing is sent, never a zero.
    if (std::isfinite(p.current_x)) {
        mavlink_msg_debug_vect_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m, "VM_C", p.t_us,
                                    p.current_x, p.current_y, p.current_sigma);
        mav::tx(m);
    }
    return true;
}
#endif

void update(uint32_t now) {
    configBanner(now);
#ifdef SROT_ICM_CONTROL
    const bool tracing = g_params.ctrl_trace == 1;
#else
    constexpr bool tracing = false;
#endif
    static uint32_t t_hb = 0, t_sys = 0, t_att = 0, t_imu = 0,
                    t_prs = 0, t_hud = 0, t_bat = 0, t_pwr = 0, t_nvf = 0, t_diag = 0, t_esc = 0, t_rpm_evidence = 0;
    // Live intervals. HEARTBEAT is deliberately NOT allowed to be disabled: a GCS that turned
    // it off would look identical to a dead vehicle, and the companion's own liveness test
    // keys on it.
    const uint16_t iv_hb  = rateMs(MAVLINK_MSG_ID_HEARTBEAT) ? rateMs(MAVLINK_MSG_ID_HEARTBEAT) : 1000;
    const uint16_t iv_sys = rateMs(MAVLINK_MSG_ID_SYS_STATUS);
    const uint16_t iv_att = rateMs(MAVLINK_MSG_ID_ATTITUDE);
    const uint16_t iv_imu = rateMs(MAVLINK_MSG_ID_SCALED_IMU2);
    const uint16_t iv_prs = rateMs(MAVLINK_MSG_ID_SCALED_PRESSURE2);
    const uint16_t iv_hud = rateMs(MAVLINK_MSG_ID_VFR_HUD);
    const uint16_t iv_bat = rateMs(MAVLINK_MSG_ID_BATTERY_STATUS);
    const uint16_t iv_pwr = rateMs(MAVLINK_MSG_ID_POWER_STATUS);
    const uint16_t iv_esc = rateMs(MAVLINK_MSG_ID_ESC_STATUS);
    const uint16_t iv_nvf = rateMs(MAVLINK_MSG_ID_NAMED_VALUE_FLOAT);
    const uint16_t iv_rpm_evidence = rateMs(MAVLINK_MSG_ID_DEBUG_FLOAT_ARRAY);
    Snap s; snapshot(s);

    flushQueuedStatusText();   // auto-disarm / failsafe notices from the Core-1 loop
    updateCalReports(now);
    reportEscNotDetected(s, now);

    // Move progress/completion ACKs run BEFORE the param-download throttle below. They
    // are ~40 B at 3 Hz, so the bandwidth argument for suppressing them does not apply —
    // and suppressing them meant a move that completed inside a download window never got
    // its terminal ACK at all, hanging the companion's action. A GCS opening its Setup tab
    // (which triggers a download) must not be able to strand a move in flight.
    updateManoeuvre(now);
    updateMove(s, now);        // AUTO move progress/completion ACKs (SROT_MOVE)

    // While the GCS is downloading the parameter list, hold back the bulk stream (the
    // rest, below) so the download completes fast (→ setup tabs latch) and doesn't starve
    // the reliable PARAM_VALUE sends of TX bandwidth. The mission inputs in the branch
    // above keep their rates.
    // ESC_STATUS is deliberately EXEMPT: it is only ~70 B x2 at 5 Hz, and suppressing it
    // here is why the motor-test tab read 0 rpm — Bondor pulls the param list when you
    // open Setup, which is exactly when you are watching the motors.
    //
    // ATTITUDE is exempt for the same class of reason: it is the companion's control-loop
    // input, and a 10-15 s blackout mid-mission is a 10-15 s hole in every host-side loop
    // that closes on attitude. An operator opening Bondor's Setup tab must not be able to
    // blind an autonomous run. Anything a MISSION depends on belongs above this guard;
    // anything only a human reads belongs below it.
    // A missed control snapshot cannot supply the arm bit. Retry next pass
    // instead of silencing the link for a full heartbeat interval.
    if (now - t_hb >= iv_hb && sendHeartbeat(s)) t_hb = now;
    if (mav_commands::paramDownloadActive()) {
        // Issue #53: what a mission reads (depth, baro and leak health, battery, ATTITUDE, ESC)
        // keeps its own rate through a download. Only the rate of the bulk stream is held
        // back; ATTITUDE, ESC_STATUS and the depth and health frames are a few tens of bytes.
        servicePressure(s, now, iv_prs, t_prs);
        if (iv_sys && now - t_sys >= iv_sys) { t_sys = now; sendSysStatus(s); }
        if (iv_hud && now - t_hud >= iv_hud) { t_hud = now; sendVfrHud(s); }
        if (iv_bat && now - t_bat >= iv_bat) { t_bat = now; sendBatteries(s); }
        if (iv_esc && now - t_esc >= iv_esc) { t_esc = now; sendEscStatus(s, now); }
        if (iv_att && now - t_att >= iv_att && sendAttitude(s, now)) t_att = now;
        return;
    }

    servicePressure(s, now, iv_prs, t_prs);
    if (iv_sys && now - t_sys >= iv_sys) { t_sys = now; sendSysStatus(s); }
    if (iv_att && now - t_att >= iv_att && sendAttitude(s, now)) t_att = now;
    if (iv_imu && now - t_imu >= iv_imu) { t_imu = now; sendScaledImu(s, now); }
#ifdef SROT_ICM42605
    // 2 Hz: the meter's own bandwidth is 2 Hz, so faster repeats the same number.
    static uint32_t t_vibe = 0;
    if (now - t_vibe >= 500 && sendVibration(s, now)) t_vibe = now;
#endif
    if (iv_hud && now - t_hud >= iv_hud) { t_hud = now; sendVfrHud(s); }
    if (iv_bat && now - t_bat >= iv_bat) { t_bat = now; sendBatteries(s); }
    if (iv_pwr && now - t_pwr >= iv_pwr) { t_pwr = now; sendPowerStatus(s); }
    if (iv_esc && now - t_esc >= iv_esc) { t_esc = now; sendEscStatus(s, now); }  // per-thruster RPM
    if (iv_rpm_evidence && now - t_rpm_evidence >= iv_rpm_evidence) {
        t_rpm_evidence = now;
        sendRpmEvidence();
    }
#ifdef SROT_FUSED_DISTANCE
    // The board's model velocity at 10 Hz, stamped with the board time it is about:
    // the velocity the companion's filter falls back on in a camera gap.
    static uint32_t t_vm = 0;
    if (now - t_vm >= 100 && sendVelocityModel()) t_vm = now;
    // Where everything the cameras see stands (movement.h, TargetRecord): five times a second while
    // a move flies to one, else twice, because the link is five sixths full.
    static uint32_t t_target = 0;
    movement::TargetRecord targets;
    const uint32_t iv_target = s.mv_type == uint8_t(movement::Type::TARGET) && s.mode == uint8_t(FlightMode::AUTO) ? 200 : 500;
    if (now - t_target >= iv_target && movement::targetRecord(targets)) {
        t_target = now;
        float data[58]{};
        memcpy(data, targets.data, sizeof targets.data);
        static constexpr char name[10] = "TGT_REC";
        mavlink_message_t m;
        mavlink_msg_debug_float_array_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m, esp_timer_get_time(), name, 1, data);
        mav::tx(m);
    }
    // Which point a flow hold is holding, 10 Hz while one runs, as ONE record
    // (hold_record.h: DEBUG_FLOAT_ARRAY PH_REC), and one exit record when it
    // stops. PH_V and PH_STAT stay for older companions: PH_V x the anchor ID,
    // y the reacquisitions, z the displacement sigma (m), time the last camera
    // capture; PH_STAT kind + 4 * state + 16 * loss.
    static uint32_t t_ph = 0;
    static uint16_t ph_seq = 0;
    static bool ph_active = false;
    static hold_record::Snapshot ph_last;
    static const uint32_t ph_session = esp_random() & 0xFFFFFFu;
    hold_record::Snapshot hr;
    const bool active = movement::holdSnapshot(hr);
    if ((active && now - t_ph >= 100) || (!active && ph_active)) {
        t_ph = now;
        if (!active) {                     // the exit record: kind NONE, last anchor kept
            hr = ph_last;
            hr.kind = 0;
            hr.holding = false;
        }
        const uint64_t now_us = esp_timer_get_time();
        float data[58] = {};
        hold_record::pack(hr, now_us, ph_session, data);
        mavlink_message_t m;
        mavlink_msg_debug_float_array_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m, now_us, "PH_REC",
                                           ph_seq++, data);
        mav::tx(m);
        if (active) {
            mavlink_msg_debug_vect_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &m, "PH_V", hr.capture_us,
                                        float(hr.anchor), float(hr.reacquisitions), hr.sigma_m);
            mav::tx(m);
            sendNamed(now, "PH_STAT", float(hr.kind + 4 * hr.state + 16 * hr.loss));
            ph_last = hr;
        }
        ph_active = active;
    }
#endif
#ifdef SROT_ICM42605
    static NamedBatch batch;
#endif
    if (iv_nvf && now - t_nvf >= iv_nvf) {
        t_nvf = now;
#ifdef SROT_ICM42605
        batch.begin(now);
        batch.add("NV_DROP", batch.dropped);
        auto diagnostic = [](const char* key, float value) { batch.add(key, value); };
#else
        auto diagnostic = [now](const char* key, float value) { sendNamed(now, key, value); };
#endif
        // What a companion waits for goes first: a batch the link has no room for loses its tail,
        // and a measured leg was refused because DIST_CAP was in the tail for 4 s.
        // Which MANUAL_CONTROL extension axes this board reads (manual_axes.h), once
        // a second. A board that does not send it drops s and t without a word, so a
        // companion must hear this before it believes a commanded pitch or roll.
        static constexpr char manual_ext_name[10] = "MC_EXT";
        static uint32_t last_manual_ext_ms = 0;
        if (now - last_manual_ext_ms >= 1000) {
            last_manual_ext_ms = now;
            diagnostic(manual_ext_name,
                      (float)(manual_axes::EXT_PITCH | manual_axes::EXT_ROLL));
        }
#ifdef SROT_DISTANCE_CONTROL
        static constexpr char distance_cap_name[10] = "DIST_CAP";
        static uint32_t last_distance_cap_ms = 0;
        if (now - last_distance_cap_ms >= 1000) {
            last_distance_cap_ms = now;
            diagnostic(distance_cap_name, 1.0f);
#ifdef SROT_FUSED_DISTANCE
            diagnostic("FLOW_CAP", 1.0f);
#endif
        }
#endif
#ifdef SROT_ICM42605
        diagnostic("ICM_OK", s.icm_fresh ? 1 : 0);
        diagnostic("ICM_MISS", (float)s.icm_missed);
        diagnostic("ICM_N", (float)s.icm_received);
        diagnostic("ICM_IO", (float)s.icm_io_errors);
#if defined(SROT_ICM_ARATI_MOUNT) && !defined(SROT_ICM_OUTPUT_ISOLATED)
        static uint32_t lastDetail = 0;
        const bool detail = !lastDetail || now - lastDetail >= 2000u;
        if (detail) lastDetail = now;
#else
        constexpr bool detail = true;
#endif
        if (detail && !tracing) {
            diagnostic("ICM_EDGE", (float)s.icm_gpio_edges);
            diagnostic("ICM_SKIP", (float)s.icm_late_starts);
            diagnostic("ICM_DEFER", (float)s.icm_admission_deferrals);
            diagnostic("ICM_OVR", (float)s.icm_superseded_reads);
            diagnostic("ICM_REINIT", (float)s.icm_restarts);
            diagnostic("ICM_ST_RDY", (float)s.icm_stalled_ready);
            diagnostic("ICM_ST_0", (float)s.icm_stalled_idle);
            diagnostic("ICM_ST_IO", (float)s.icm_stalled_io);
            diagnostic("ICM_AGE", s.icm_max_age_us/1000.f);
            diagnostic("ICM_GAP", s.icm_max_gap_us/1000.f);
            diagnostic("ICM_LATE", (float)s.icm_late_gaps);
            diagnostic("ICM_BNO", s.icm_bno_max_us/1000.f);
            diagnostic("ICM_BARO", s.icm_baro_max_us/1000.f);
            diagnostic("ICM_TASK", s.icm_task_max_us/1000.f);
        }
#ifdef SROT_ICM_CONTROL
        sendNamed(now, "ICM_CTRL", s.imu_ok ? 1 : 0);
        sendNamed(now, "ICM_REF", s.icm_reference_ok ? 1 : 0);
        diagnostic("ICM_CTL_LO", (float)s.icm_control_losses);
        diagnostic("ICM_ARM_LK", (float)s.icm_arm_lock_misses);
        diagnostic("ICM_LOST", (float)s.icm_attitude_losses);
        diagnostic("ICM_BTRK", s.icm_bias_change);
        diagnostic("BNO_LOST", (float)bno085::lostReports());
        diagnostic("BNO_REINIT", (float)bno085::reinitCount());
        if (params::espnowWanted()) {
            diagnostic("ESPN_GAPS", (float)espnow_link::gaps());
            diagnostic("ESPN_GAPMS", (float)espnow_link::gapMaxMs());
        }
        diagnostic("PD_RLL", s.rate_feedback_scale.x);
        diagnostic("PD_PIT", s.rate_feedback_scale.y);
        diagnostic("PD_YAW", s.rate_feedback_scale.z);
#endif
        if (detail && !tracing && s.icm_fresh) {
            diagnostic("ICM_GX", s.icm_gyro.x);
            diagnostic("ICM_GY", s.icm_gyro.y);
            diagnostic("ICM_GZ", s.icm_gyro.z);
            diagnostic("ICM_AX", s.icm_accel.x);
            diagnostic("ICM_AY", s.icm_accel.y);
            diagnostic("ICM_AZ", s.icm_accel.z);
        }
#endif
        sendPilotSource(s, now);
        diagnostic("ESC_PRES", (float)s_esc_ever_seen);
        diagnostic("ESC_WARN", s.esc_warning);
        diagnostic("RPM_DIR", s.rpm_direction);
        diagnostic("RPM_REV", s.rpm_reversing);
        // LEAK also rides SYS_STATUS's extended health bits now (see sendSysStatus). Kept here
        // for ONE release as a deprecated duplicate so the companion has a migration window --
        // pymavlink caches one message per msgid, so LEAK sharing NAMED_VALUE_FLOAT with
        // MV_STATE/WTEMP/GAIN made leak REPORTING probabilistic. Their finding, and a good one.
        // Not sent when LEAK_EN is off: nobody is looking, and a 0 would read as a dry hull.
        if (g_params.leak_en > 0.5f) diagnostic("LEAK", s.leak ? 1.0f : 0.0f);
        // Suppressed when the baro is unhealthy or stale. A consumer caching NAMED_VALUE_FLOAT
        // simply ages it out; a fabricated -160 it cannot distinguish from a measurement.
        if (s.depth_ok) diagnostic("WTEMP", s.wtemp);
        diagnostic("STUNT_PRG", s.stunt_prog);
        diagnostic("ATUNE", s.atune ? 1.0f : 0.0f);
        // Limit-cycle measurement, live, so an autotune run can be WATCHED instead of only
        // explained after it aborts. AT_TU and AT_OKPCT read 0 during collection and settle
        // when the phase ends -- the median is not meaningful half-formed.
        if (s.atune) {
            diagnostic("AT_N",     (float)autotune::sampleCount());
            diagnostic("AT_AMP",   autotune::amplitude());
            diagnostic("AT_TU",    autotune::periodTu());
            diagnostic("AT_OKPCT", autotune::consensusPct());
        }
        // Suppress rather than zero. The kill state crosses from the second board over
        // ESP-NOW, and with that link down `s.kill == false` is a default, not a reading:
        // a consumer could not tell "power is live" from "nobody is telling us".
        // pm2_present is the link liveness (the same gate as BATTERY_STATUS id 1), and
        // absence is the signal, as for SCALED_PRESSURE2.
        if (s.pm2_present) sendNamed(now, "KILL", s.kill ? 1.0f : 0.0f);
        sendNamed(now, "KILL_FAULT", s.kill_fault);
        // The kill state the control loop acts on, whatever the link: 0 clear by the power
        // board, 1 cut, 2 unknown, 3 clear witnessed by the ESCs (KILL_ESC_WIT, the power
        // board out of reach underwater). KILL above goes silent with ESP-NOW; this does not.
        // KILL_INH is the output inhibit those states latch until disarm.
        if (s.control_valid && s.kill_state >= 0) sendNamed(now, "KILL_ST", (float)s.kill_state);
        if (s.control_valid) sendNamed(now, "KILL_INH", s.kill_inhibit ? 1.0f : 0.0f);
        // The hull's own air pressure, from the power board's BME280 over ESP-NOW
        // (srot_power_subsystem), which only the OLED showed: absolute kPa, and kPa
        // above the stored ambient (HULL_REF_KPA) once one is set, so a companion can
        // watch a seal from the dock to depth. Suppressed while stale, as KILL is: a
        // zero would read as a vacuum, not as "no reading".
        if (params::espnowWanted()) {
            const uint16_t hull_dhpa = espnow_link::hullPressure();
            if (hull_dhpa) {
                sendNamed(now, "HULL_KPA", hull_pressure_gauge::absoluteKpa(hull_dhpa));
                if (hull_pressure_gauge::validReference(g_params.hull_ref_kpa))
                    sendNamed(now, "HULL_DKPA",
                              hull_pressure_gauge::deltaTenthsKpa(hull_dhpa, g_params.hull_ref_kpa) / 10.0f);
            }
            // The air inside, from the same BME280: sealed air gains ~0.3 kPa per
            // degree C, so HULL_DKPA is read against it before it is read as a leak.
            int16_t hull_cdeg = 0;
            if (espnow_link::hullTemperature(hull_cdeg)) sendNamed(now, "HULL_C", hull_cdeg / 100.0f);
        }
        // The translation demand the mixer was handed, in every mode and before
        // FRAME_REVERSE. In AUTO the board ramps its own demand, which the companion
        // otherwise never sees, so models that learn hull speed from demand went silent
        // for exactly the verbs a mission uses most.
#ifdef SROT_ICM_CONTROL
        diagnostic("CTRL_CAP", 2.0f);
#endif
#ifdef SROT_FUSED_DISTANCE
        {
            dead_reckoning::Published vm;
            if (dead_reckoning::latest(vm))
                diagnostic("VM_STAT", float(vm.source_x + 8 * vm.source_y + 64 * vm.flags));
        }
#endif
        diagnostic("DEM_FWD", controlDemandFwd());
        diagnostic("DEM_LAT", controlDemandLat());
        diagnostic("CURR", s.curr);
        static uint32_t last_move_cap_ms = 0;
        if (now - last_move_cap_ms >= 1000) {
            last_move_cap_ms = now;
            sendMoveCapability(now);
            diagnostic("RPM_CAP", TL_RPM_SCHEMA);
            sendPicoBuildIdentity(now);
        }
        // Live pilot gain — the gain buttons change this at runtime, so a joystick UI has
        // no other way to know the current value (JS_GAIN_DEFAULT is only the boot value).
        diagnostic("GAIN", mav_commands::pilotGain());
        // BNO085 magnetic accuracy 0..3. Published because "mag not calibrated" was
        // previously an unfalsifiable claim: the operator could calibrate repeatedly with no
        // way to see whether the number the refusal keys on was moving at all. yaw_ref needs
        // >= 2, and the DCD save fires at >= 2.
        diagnostic("MAGACC", (float)s.mag_acc);
        // YAW_REF — the alignment state itself (yaw_ref::State enum), which nothing published.
        //
        // Without it there is no way to tell an ABSOLUTE heading from a relative one. If the
        // reference never locked, ATTITUDE.yaw is measured from the BNO's boot orientation and
        // an absolute MOVE_TURN turns to a meaningless number, silently. The ROS workspace needs this
        // to gate absolute turns and fall back to relative on its own.
        //
        // MAGACC is NOT a proxy for it and must not be used as one (see yaw_ref.cpp:179-182):
        // the alignment is protected by the |B| plausibility band and the sample-agreement
        // test, neither of which consults the sensor's self-assessment, and both of which can
        // refuse at MAGACC 3. With a stored CAL_MAG_* need_acc drops to 0, so accuracy stops
        // correlating with lock at all.
        //
        // 0 IDLE, 1 SAMPLING, 2 LOCKED, 3 REFUSED_CAL, 4 REFUSED_FIELD, 5 REFUSED_NOISE.
        // Only 2 means the heading is absolute.
        diagnostic("YAW_REF", (float)yaw_ref::state());
        // FLARE_* only once an order has been latched. Silence before that is the signal:
        // publishing 0 would be a value the host has to know to distrust.
        {
            uint32_t digits, stamp_ms;
            uint16_t nonce;
            if (flare_order::get(digits, nonce, stamp_ms)) {
                diagnostic("FLARE_ORD", (float)digits);
                diagnostic("FLARE_NON", (float)nonce);
                diagnostic("FLARE_AGE", (float)(millis() - stamp_ms) / 1000.0f);
            }
        }
        // Raw pressure change includes depth motion. BARO_HEALT carries the
        // health decision. Publish both even when depth has been withdrawn.
        diagnostic("BARO_P2P", bar30::jitterP2P());
        // WHY the baro is (un)healthy, not just that depth vanished. Ungated for the same
        // reason BARO_P2P is: its whole job is to explain a withdrawal, so gating it on the
        // health it reports would hide it exactly when it matters.
        // 0 healthy | 1 jitter | 2 read failures | 3 awaiting initialisation/sample
        diagnostic("BARO_HEALTH", (float)bar30::healthReason());
        diagnostic("BARO_INIT", static_cast<float>(bar30::initStatus()));
        // COMP_SEEN: has the CONFIGURED companion (FS_GCS_SYSID/COMPID) been heard since
        // boot? 0 = never, 1 = yes.
        //
        // This exists so a GCS can tell which side of the seen-then-lost latch it is on.
        // companionLost() only arms once the named companion has actually appeared, so a
        // freshly-booted board with only Bondor connected can arm perfectly safely -- but
        // Bondor had no way to know that, so it warned on EVERY session and offered to
        // wildcard the failsafe (bench mode) even when nothing was wrong. A warning that
        // fires when it does not apply teaches operators to widen a failsafe by reflex.
        //
        // With this, the warning and the bench-mode offer can be gated on the one condition
        // that actually matters: the companion has been seen, so arming Bondor-only really
        // would trip "companion lost".
        diagnostic("COMP_SEEN", mav_commands::companionSeen() ? 1.0f : 0.0f);
        // DEPTH LOOP OBSERVABILITY (AUDIT R1). The loop closed in DEPTH_HOLD in water on
        // 2026-08-06/07, and held 0.20 to 0.21 m in AUTO on 2026-12-15 (this hull). The
        // documented bench check ("hand-move the vehicle in DEPTH_HOLD") only works in
        // WATER — in air a metre of height is ~1.2 mm of equivalent depth. So the sign was
        // untestable on a bench, which is much of why it stayed unverified.
        //
        // DEPTH_CMD is the demand a DISARMED vehicle WOULD make for the current depth vs a
        // target 0.5 m below it. Pressurise the Bar30 by hand and read the sign, with
        // nothing spinning:
        //   measured deeper than target  -> POSITIVE -> ascend   (correct)
        //   measured shallower           -> NEGATIVE -> descend  (correct)
        // Moving AWAY from the target means the sign is inverted. Do not dive.
        //
        // DEPTH_ERR/DEPTH_OUT are the REAL controller's last error and output, so the water
        // test can confirm the armed loop agrees with what the bench preview showed.
        if (s.depth_ok) {
            // FIXED target of 0.10 m depth, not an offset from the measurement.
            //
            // An offset target holds the error CONSTANT, so DEPTH_CMD never moves and only
            // the sign is readable — and at 0.5 m the proportional term also saturates the
            // clamp, hiding even that. A fixed shallow target keeps the output in its LINEAR
            // range and makes it TRACK the measurement, so the response is visible too:
            // s.depth is POSITIVE-DOWN, so at the surface (~0 m) the demand is negative
            // (descend toward 0.10 m) and rises toward 0 as the vehicle actually gets deeper.
            diagnostic("DEPTH_CMD", depth::preview(s.depth, 0.10f));
            // DEPTH_ERR / DEPTH_OUT come from the REAL controller, so they are only
            // meaningful while it is running. Publishing them unconditionally made them a
            // frozen register whenever it was not: disarmed they held whatever they had when
            // the loop last executed, streamed at full rate, and looked completely live.
            //
            // That is worse than saying nothing. The ROS workspace refuses to arm while
            // |DEPTH_OUT| >= 0.90, so a stale 0.00 passed that guard for the wrong reason --
            // "settled" and "never ran" were indistinguishable. Absence fails it closed.
            //
            // Deliberately NOT fixed by running the loop while disarmed: a depth controller
            // integrating against a stationary hull on the bench is a worse answer than a
            // gap. DEPTH_CMD above is unaffected -- it is a preview() computed on demand and
            // is genuinely live at all times.
            if (depth::outputFresh()) {
                diagnostic("DEPTH_ERR", depth::lastError());
                diagnostic("DEPTH_OUT", depth::lastOutput());
                if (g_params.depth_vel_max > 0.0f) diagnostic("DTRIM_LRN", depth::holdTrim());
#ifdef SROT_ICM_CONTROL
                if (depth::estimatorInUse()) diagnostic("DEPTH_VEL", depth::estimatedVelocity());
#endif
            }
        }
        // The heading being held, degrees 0-360 like VFR_HUD's; absent while none is. ATTITUDE says
        // where a wave has the bow now, and what stands on the course is judged from the course.
        const float held = attitude::heldHeading();
        if (isfinite(held)) diagnostic("HDG_HOLD", held * RAD_TO_DEG + (held < 0 ? 360.0f : 0.0f));
        // MIXER SIGN, previewed with NOTHING SPINNING.
        //
        // depth::update()'s output goes straight into mixer::mix()'s THROTTLE column
        // (task_control_loop: `mixer::mix(roll, pitch, yaw, thr, fwd, lat, norm)`), and
        // mix() is a PURE FUNCTION with no state — so the mixer's contribution to the depth
        // chain can be read exactly, disarmed, by calling it with a known demand.
        //
        // This matters because the chain has four arrows and the original R1 inversion could
        // live in any of them:
        //     depth error -> heave demand -> MIXER -> motor output -> MOT_n_DIRECTION -> spin
        // DEPTH_CMD closed the first. This closes the second. Only the last (a physical
        // motor direction) then needs power, which keeps the armed bench test as short and
        // as low-risk as possible.
        //
        // Convention, from docs/THRUSTER_MAP.md: positive throttle demand = ASCEND, and the
        // vertical rows carry a -1 throttle column, so an ascend demand must produce a
        // NEGATIVE normalized output on all four verticals (a negative motor command pushes
        // the vehicle up). Two negations that must not be read as one — which is precisely
        // how the original bug happened.
        {
            float probe[NUM_THRUSTERS] = {0};
            mixer::mix(0, 0, 0, /*throttle=ascend*/ 1.0f, 0, 0, probe);
            mixer::VerticalPreview vertical;
            mixer::previewVertical(probe, vertical);
            diagnostic("MIX_VERT", vertical.first);
            diagnostic("MIX_VSGN", (float)vertical.sign_agree);
            diagnostic("MIX_ZSUM", vertical.up_sum);
            diagnostic("MIX_ZNUM", (float)vertical.count);
        }
        {
            // The worst the allocation cut the flight loop since the last line: 1 = it
            // delivered everything, 0.667 = a third of that axis was scaled away.
            float sat_yaw, sat_vertical;
            mixer::takeWorstAuthority(sat_yaw, sat_vertical);
            diagnostic("MIX_SAT_H", sat_yaw);
            diagnostic("MIX_SAT_V", sat_vertical);
            // The pack fraction thrust is compensated for: 0 = compensation off (not
            // configured, or no thruster-pack voltage has arrived), else V/V_max.
            diagnostic("BAT_COMP", mixer::batteryScale());
            // Late companions need the active allocator, including legacy class 0.
            sendNamed(now, "FRAME_ACT", (float)mixer::activeFrameClass());
        }
    }
    // Diagnostics: task stack high-water (words free, min ever) + free heap.
    // A stack value trending toward 0 identifies a task about to overflow/reboot.
    if (!tracing && now - t_diag >= 2000) {
        t_diag = now;
        g_stack_hw[0] = uxTaskGetStackHighWaterMark(nullptr);   // this = MAVLink task
        sendNamed(now, "STK_MAV",  (float)g_stack_hw[0]);
        sendNamed(now, "STK_SEN",  (float)g_stack_hw[1]);
        sendNamed(now, "STK_CTL",  (float)g_stack_hw[2]);
        sendNamed(now, "STK_UI",   (float)g_stack_hw[3]);
        sendNamed(now, "STK_LORA", (float)g_stack_hw[4]);
        sendNamed(now, "STK_DSH",  (float)g_stack_hw[5]);
        sendNamed(now, "HEAP", (float)ESP.getFreeHeap());
        // The low-water mark: a leak that allocates and frees between two reads of
        // HEAP never shows in a current value.
        sendNamed(now, "HEAP_MIN", (float)ESP.getMinFreeHeap());
    }
    // The names first: until they are told, every value goes whole and fills the quiet link itself.
    if (linkQuiet()) s_packed.tell(now, sendTunnel);
#ifdef SROT_ICM42605
#ifdef SROT_ICM_CONTROL
    // Under load the diagnostic batch can consume every spare TX slot.
    // Give fresh EDT a turn before draining the batch during PID capture.
    if (tracing) {
        sendControlTrace(); // after heartbeat, ACK, pressure, RPM and fault reporting
        sendEscReplyRate(s, iv_nvf, true);
    }
#endif
    if (iv_nvf) batch.drain(now, linkQuiet, sendNamed);
    else batch.begin(now);
#endif
    // One low-priority field a pass, or enough of them to fill a packed frame.
    for (int left = s_packed.on() ? 12 : 1; left > 0; --left)
        if (!tracing) sendEscReplyRate(s, iv_nvf);
#ifdef SROT_ICM42605
    for (int left = s_packed.on() ? 12 : 1; left > 0; --left) sendNavTiming(now, iv_nvf);
#endif
    s_packed.flush(sendTunnel);
    // Whoever asked is gone: back to the form every ground station reads.
    if (s_packed.on() && now - s_packed_ms > GCS_FAILSAFE_MS && !mav_commands::companionLinkOk()) s_packed.stop();
}

}  // namespace mav_stream
