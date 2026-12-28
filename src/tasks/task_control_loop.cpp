// =============================================================================
//  Task_ControlLoop (Core 1) — flight controller core @ CONTROL_LOOP_HZ (500 Hz)
//  Arming enforcement, motor-test override, mode→demands cascade, Vectored-8 mixing
//  + thrust shaping. Snapshots shared state under short locks, computes on locals.
// =============================================================================

#include "control/flight_iram.h"
#include "tasks.h"
#include "tasks/flight_watchdog.h"
#include "config.h"
#ifdef SROT_ICM_CONTROL
#include "control_trace.h"
#endif
#ifdef SROT_ICM42605
#include "drivers/nav_timing.h"
#include "flight_schedule.h"
#endif
#include "state_types.h"
#include "control/mixer.h"
#include "drivers/bar30.h"
#ifdef SROT_FUSED_DISTANCE
#include "control/dead_reckoning.h"
#endif   // healthReason() — name WHY depth was refused
#include "control/arming.h"
#include "control/attitude_control.h"
#ifdef SROT_ICM_CONTROL
#include "control/icm_control_sample.h"
#include "control/inertial_attitude.h"
#endif
#if defined(SROT_ICM_CONTROL) && defined(SROT_ICM_VIBRATION_LOG)
#include "control/pid.h"
#include "drivers/sd_log.h"
#endif
#ifdef SROT_ICM_NOTCH_SOURCES
#include "control/rpm_notch.h"
#endif
#include "control/depth_control.h"
#include "control/depth_carry.h"
#include "control/power_witness.h"
#include "control/feedforward.h"
#include "control/calibration.h"
#include "control/stunt.h"
#include "control/pattern.h"
#include "control/autotune.h"
#include "control/motor_tune.h"
#include "control/movement.h"
#include "control/safety_monitor.h"
#include "comms/ui_log.h"
#include "comms/params.h"
#include "comms/mav_commands.h"
#include "comms/mav_stream.h"   // queueStatusText: Core-1-safe disarm/failsafe notices
#if defined(SROT_DISTANCE_CONTROL) || defined(SROT_ICM_NOTCH_SOURCES) || defined(SROT_ICM_VIBRATION_LOG)
#include <esp_timer.h>
#endif

#ifdef SROT_ICM_NOTCH_SOURCES
static constexpr attitude::NotchSource kNotchSources[]{SROT_ICM_NOTCH_SOURCES};
static_assert(attitude::validNotchSources(kNotchSources),
              "Configure up to four distinct {motor, harmonic} notch sources");
static constexpr size_t kNotchCount = sizeof(kNotchSources)/sizeof(*kNotchSources);
#endif

// The translation demand actually handed to the mixer this tick, in the same
// [-1, 1] units as MANUAL_CONTROL x/y, BEFORE FRAME_REVERSE (so it reads in the
// companion's frame, not the actuator's). Zero while disarmed and during a motor
// test or MOTOR_TUNE, matching what g_state.thrusters.norm publishes.
//
// Written by this task on Core 1 and read by Task_MAVLink on Core 0. A 32-bit
// aligned float store is atomic on the ESP32, the same contract
// depth::lastOutput() already relies on; a reader can see one tick's fwd with
// the next tick's lat, which at 500 Hz is immaterial to a 10-50 Hz consumer.
static volatile float s_dem_fwd = 0.0f;
static volatile float s_dem_lat = 0.0f;
float controlDemandFwd() { return s_dem_fwd; }
float controlDemandLat() { return s_dem_lat; }

static bool companionOwnsAutoMove(const ControlState& control) {
    return control.mode == FlightMode::AUTO && control.mv_seq != control.mv_retired_seq &&
           control.mv_seq != control.mv_done_seq &&
           mav_commands::companionSource(control.mv_src_sys, control.mv_src_comp);
}

// Local snapshot of everything the loop needs from shared state.
struct LoopIn {
    bool       armed;
    FlightMode mode;
    float      sp_roll, sp_pitch, sp_yaw, sp_throttle, sp_forward, sp_lateral;
    // sensors
    float      roll, pitch, yaw, gx, gy, gz, depth;
    bool       companion_pilot; // Last admitted pilot source matches the configured companion.
    bool       companion_move;  // The current AUTO request belongs to the configured companion.
    bool       depth_ok;     // Bar30 present AND reporting recently — see readInputs()
    uint32_t   depth_stamp_ms; // age cached depth even on a later sensor-lock miss
    bool       imu_ok;       // fused attitude fresh (drives the in-flight health warning)
    bool       imu_ever_valid; // has the IMU EVER produced a fix? gates the "lost" warning
                               // so a cold boot (BNO needs seconds) is not reported as a
                               // failure -- it is not lost until it has first been found.
    float      grav_x, grav_y, grav_z, mx, my, mz, pressure;
    uint32_t   gravity_stamp_ms, mag_stamp_ms;
    bool       kill;
    bool       kill_valid;
    uint32_t   kill_stamp_ms;
    bool       pico_fresh;   // Pico telemetry this recent: its ESC presence is current
    uint8_t    esc_present;  // bit i = ESC i answering (Pico PRESENT, 500 ms timeout)
    bool       leak;
    float      pm1;          // SBC / electronics battery (local ADC)
    float      thr_volts;    // THRUSTER battery (2nd board via ESP-NOW); 0 = none/stale
    // Hottest ESC that is present, reports temperature and is fresh (deg C); NaN = none.
    float      esc_temp_max = NAN;
    uint8_t    esc_temp_motor = 0;   // 1-based motor of esc_temp_max, 0 = none
    // stunt / pattern / autotune
    uint32_t   manoeuvre_seq;
    StuntAxis  stunt_axis;
    float      stunt_target_deg;
    float      pattern_headroom;
    bool       autotune;
    // motor test
    bool       test_override;
    int8_t     test_motor;
    float      test_throttle;
    uint32_t   test_expire;
    // motor directions
    int8_t     dir[NUM_THRUSTERS];
    bool       direction_snapshot_valid;
    // per-thruster RPM (Pico telemetry) — used by MOTOR_TUNE + the safety monitor
    int16_t    rpm[NUM_THRUSTERS];
    uint32_t   rpm_stamp_ms[NUM_THRUSTERS];
    uint16_t   rpm_magnitude[NUM_THRUSTERS];
    uint32_t   rpm_magnitude_ms[NUM_THRUSTERS];
    bool       pico_recovery_pending;
#ifdef SROT_ICM_NOTCH_SOURCES
    uint64_t rpm_receipt_us;
    uint32_t rpm_output_stamp_ms;
    uint16_t rpm_evidence_epoch;
    tl_rpm_sample_t notch_rpm[kNotchCount];
#endif
    uint32_t   pico_recovery_seq;
    // AUTO-mode move command (from Task_MAVLink)
    uint8_t    mv_type; float mv_primary, mv_speed, mv_aux; uint8_t mv_submode; float mv_timeout;
    uint32_t   mv_seq, mv_retired_seq;
    uint32_t imu_attitude_stamp_ms, imu_gyro_stamp_ms;
#ifdef SROT_ICM_CONTROL
    rotation::Quaternion attitude;
    uint32_t control_gyro_stamp_us;
    Vec3f bno_angles, bno_gyro;
    uint32_t bno_attitude_stamp_ms, bno_gyro_stamp_ms;
    bool bno_valid;
#endif
#ifdef SROT_DISTANCE_CONTROL
    vision_speed_bench::Receiver companion_velocity;
#ifdef SROT_FUSED_DISTANCE
    uint32_t imu_linear_stamp_ms, imu_generation;
    Vec3f linear_accel;
    float level_n = 0, level_e = 0;     // m/s^2, to add to it: the gyro's own level (inertial_attitude.h, pulled)
#endif
#endif
};

static void readInputs(LoopIn& in) {
    {
        StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 1);
        if (lk.ok()) {
            const ControlState& c = g_state.control;
            in.armed = c.armed;  in.mode = c.mode;
#ifdef SROT_ICM_CONTROL
            icm_control_sample::publishArmed(c.armed, micros());
#endif
            in.companion_pilot = c.pilot_source_valid &&
                mav_commands::companionSource(c.pilot_src_sys, c.pilot_src_comp);
            in.companion_move = companionOwnsAutoMove(c);
            in.sp_roll = c.sp_roll; in.sp_pitch = c.sp_pitch; in.sp_yaw = c.sp_yaw;
            in.sp_throttle = c.sp_throttle; in.sp_forward = c.sp_forward; in.sp_lateral = c.sp_lateral;
            in.manoeuvre_seq = c.manoeuvre.seq;
            in.stunt_axis = c.stunt_axis;
            in.stunt_target_deg = c.stunt_target_deg;
            in.pattern_headroom = c.pattern_return_depth;
            in.autotune = c.autotune_active;
            in.mv_type = c.mv_type; in.mv_primary = c.mv_primary; in.mv_speed = c.mv_speed;
            in.mv_aux = c.mv_aux; in.mv_submode = c.mv_submode; in.mv_timeout = c.mv_timeout;
            in.mv_seq = c.mv_seq;
            in.mv_retired_seq = c.mv_retired_seq;
#ifdef SROT_DISTANCE_CONTROL
            in.companion_velocity = c.companion_velocity;
#endif

            // Age out the pilot sticks. Applied HERE, once, so every mode downstream sees
            // decayed intent without needing to know about it — rather than adding a
            // freshness test to each of six mode branches and forgetting one.
            //
            // A stale stick is not a held stick: it means nobody is driving. Keeping the last
            // value is how a GCS-loss failsafe ended up ascending while still translating on
            // the final packet. Ramp rather than cliff — see MANUAL_FRESH_MS.
            const uint32_t sp_age = (c.sp_stamp_ms != 0) ? (millis() - c.sp_stamp_ms) : UINT32_MAX;
            float sp_auth = 1.0f;
            if (c.sp_stamp_ms == 0 || sp_age >= MANUAL_DECAY_MS)      sp_auth = 0.0f;
            else if (sp_age > MANUAL_FRESH_MS)
                sp_auth = 1.0f - (float)(sp_age - MANUAL_FRESH_MS) /
                                 (float)(MANUAL_DECAY_MS - MANUAL_FRESH_MS);
            if (sp_auth < 1.0f) {
                in.sp_roll *= sp_auth; in.sp_pitch *= sp_auth; in.sp_yaw *= sp_auth;
                in.sp_throttle *= sp_auth; in.sp_forward *= sp_auth; in.sp_lateral *= sp_auth;
            }
        }
    }
    {
        StateLock lk(g_state.mtx_sensors, pdMS_TO_TICKS(2), 2);
        if (lk.ok()) {
            const SensorState& s = g_state.sensors;
#ifndef SROT_ICM_CONTROL
            in.roll = s.roll; in.pitch = s.pitch; in.yaw = s.yaw;
            in.gx = s.gyro.x; in.gy = s.gyro.y; in.gz = s.gyro.z;
            in.imu_ok = s.imuFresh(millis());
            in.imu_attitude_stamp_ms = s.imu_attitude_stamp_ms;
            in.imu_gyro_stamp_ms = s.imu_gyro_stamp_ms;
            in.imu_ever_valid = s.imu_ever_valid;
#ifdef SROT_FUSED_DISTANCE
            in.imu_linear_stamp_ms = s.imu_linear_stamp_ms;
            in.imu_generation = s.imu_generation;
            in.linear_accel = s.lin_accel;
#endif
#endif
            in.depth = s.depth_m;
            in.kill = s.kill_switch;
            in.kill_valid = s.aux_valid;
            in.kill_stamp_ms = s.aux_stamp_ms;
            // With no Bar30 fitted, depth_m is never written and sits at 0.0 forever —
            // which silently made the SURFACE failsafe a no-op (target 0 - measured 0 = no
            // thrust) and made the depth-runaway guard untrippable. Require both the
            // driver's health flag AND a recent sample, so a sensor that dies mid-dive is
            // caught too.
            in.depth_ok = s.baro_valid && (s.baro_stamp_ms != 0) &&
                          isfinite(s.depth_m) && (millis() - s.baro_stamp_ms < DEPTH_STALE_MS);
            in.depth_stamp_ms = s.baro_stamp_ms;
#ifdef SROT_ICM_CONTROL
            in.bno_angles = s.bno_angles;
            in.bno_gyro = s.bno_gyro;
            in.bno_attitude_stamp_ms = s.bno_attitude_stamp_ms;
            in.bno_gyro_stamp_ms = s.bno_gyro_stamp_ms;
            in.bno_valid = s.bno_valid;
#endif
            in.grav_x = s.gravity.x; in.grav_y = s.gravity.y; in.grav_z = s.gravity.z;
            in.mx = s.mag.x; in.my = s.mag.y; in.mz = s.mag.z;
            in.gravity_stamp_ms = s.imu_gravity_stamp_ms;
            in.mag_stamp_ms = s.imu_mag_stamp_ms;
            in.pressure = s.pressure_mbar;
            in.leak = s.leak; in.pm1 = s.pm1_voltage;
            // Thruster pack: only trust it while the ESP-NOW link is genuinely fresh —
            // aux_voltage holds its last value on link loss.
            in.thr_volts = (s.aux_valid && s.aux_stamp_ms != 0 &&
                            (millis() - s.aux_stamp_ms < ESPNOW_STALE_MS))
                               ? s.aux_voltage : 0.0f;
        }
    }
    in.kill_valid = in.kill_valid && in.kill_stamp_ms != 0 &&
                    (millis() - in.kill_stamp_ms < ESPNOW_STALE_MS);
    if (!in.kill_valid) in.kill = false;
    {
        StateLock lk(g_state.mtx_thrusters, pdMS_TO_TICKS(2), 3);
        if (lk.ok()) {
            in.test_override = g_state.thrusters.test_override;
            in.esc_present = g_state.thrusters.esc_present;
            in.pico_fresh = g_state.thrusters.link_ok;
            in.test_motor    = g_state.thrusters.test_motor;
            in.test_throttle = g_state.thrusters.test_throttle;
            in.test_expire   = g_state.thrusters.test_expire_ms;
            in.pico_recovery_pending = g_state.thrusters.pico_recovery_pending;
#ifdef SROT_ICM_NOTCH_SOURCES
            const auto& thrusters = g_state.thrusters;
            const uint8_t eligible = mixer::activeOutputMask() & thrusters.esc_present & ~thrusters.esc_fault;
            const int16_t neutral = mixer::dutyToDshot(0.0f);
            in.rpm_receipt_us = thrusters.link_ok && thrusters.armed && !thrusters.kill_inhibit &&
                thrusters.output_valid && !thrusters.test_override &&
                !thrusters.pico_recovery_pending ? thrusters.rpm_evidence_stamp_us : 0;
            in.rpm_output_stamp_ms = thrusters.output_stamp_ms;
            in.rpm_evidence_epoch = thrusters.rpm_evidence_epoch;
            for (size_t i = 0; i < kNotchCount; ++i) {
                const unsigned motor = kNotchSources[i].motor - 1;
                const int16_t duty = thrusters.throttle[motor];
                const bool usable = (eligible & (1u << motor)) &&
                    !(thrusters.esc_status[motor] & (TL_ST_STARTING | TL_ST_REVERSING)) &&
                    duty >= DSHOT_THROTTLE_MIN && duty <= DSHOT_THROTTLE_MAX && duty != neutral;
                in.notch_rpm[i] = usable ? thrusters.rpm_evidence.sample[motor] : tl_rpm_sample_t{};
            }
#endif
            in.pico_recovery_seq = g_state.thrusters.pico_recovery_seq;
            {
                // The hottest ESC, read here rather than from the telemetry stream: the
                // stream rotates through fields when the link has room, so a busy link
                // can withhold the one ESC that matters (2026-12-15, M7 at 83 deg C).
                const auto& thr = g_state.thrusters;
                in.esc_temp_max = NAN;
                in.esc_temp_motor = 0;
                if (thr.esc_stats_stamp_ms && millis() - thr.esc_stats_stamp_ms < TL_ESC_STALE_MS &&
                    thr.edt.schema == TL_EDT_SCHEMA) {
                    const uint8_t ok = thr.edt.temperature_valid & thr.esc_present;
                    for (int i = 0; i < TL_NUM_THRUSTERS && i < NUM_THRUSTERS; ++i) {
                        if (!(ok & (1u << i))) continue;
                        const float c = float(thr.edt.temperature_c[i]);
                        if (!(c <= in.esc_temp_max)) { in.esc_temp_max = c; in.esc_temp_motor = i + 1; }
                    }
                }
            }
            for (int i = 0; i < NUM_THRUSTERS; ++i) {
                in.rpm[i] = g_state.thrusters.rpm[i];
                in.rpm_stamp_ms[i] = g_state.thrusters.rpm_stamp_ms[i];
                in.rpm_magnitude[i] = g_state.thrusters.rpm_magnitude[i];
                in.rpm_magnitude_ms[i] = g_state.thrusters.rpm_magnitude_ms[i];
            }
        }
    }
    {
        // Effective direction = QGC-editable MOTn_DIR reverse toggle × any
        // direction detected by MOTOR_DETECT calibration.
        StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(2), 4);
        if (lk.ok()) {
            bool valid = true;
            int8_t next_dir[NUM_THRUSTERS];
            for (int i = 0; i < NUM_THRUSTERS; ++i) {
                const int8_t detected = g_state.cal.motor_dir[i];
                if (detected != -1 && detected != 1) valid = false;
                const int8_t param_dir = (g_params.mot_dir[i] < 0) ? -1 : 1;
                next_dir[i] = detected * param_dir;
            }
            // Adopt a coherent complete snapshot. On a lock miss retain the
            // previous one; never replace a calibrated -1 with an invented +1.
            if (valid) {
                for (int i = 0; i < NUM_THRUSTERS; ++i) in.dir[i] = next_dir[i];
            }
            in.direction_snapshot_valid = valid;
        }
    }
}

// Mode → body-axis demands (−1..1). AUTO takes surge/sway from the
// movement primitive and SURFACE zeroes them. Other modes use pilot input.
// STUNT/PATTERN are handled by their own state machines in P6; until then they
// fall through to STABILIZE behaviour.
static void computeDemands(const LoopIn& in, float dt,
                           float& roll, float& pitch, float& yaw,
                           float& thr, float& fwd, float& lat) {
    roll = pitch = yaw = thr = fwd = lat = 0;
    const float gx = in.gx, gy = in.gy, gz = in.gz;
    // Forward/lateral: scale by PILOT_SPEED and shape with PILOT_EXPO so small stick
    // = small, precise translation (thrust itself is linearized in the mixer).
    {
        float pe = constrain(g_params.pilot_expo, 0.0f, 1.0f);
        float ps = (g_params.pilot_speed > 0.0f) ? g_params.pilot_speed : 1.0f;
        float f = in.sp_forward, l = in.sp_lateral;
        fwd = ((1.0f - pe) * f + pe * f * f * f) * ps;
        lat = ((1.0f - pe) * l + pe * l * l * l) * ps;
    }

    switch (in.mode) {
        case FlightMode::MANUAL:
            // No stabilization — direct passthrough of all pilot axes.
            roll  = in.sp_roll;
            pitch = in.sp_pitch;
            yaw   = in.sp_yaw;
            thr   = in.sp_throttle;
            break;

        case FlightMode::ACRO:
            attitude::acro(in.sp_roll, in.sp_pitch, in.sp_yaw,
                           gx, gy, gz, dt, roll, pitch, yaw);
            thr = in.sp_throttle;
            break;

        case FlightMode::DEPTH_HOLD: {
            attitude::stabilize(in.sp_roll, in.sp_pitch, in.sp_yaw,
                                in.roll, in.pitch, in.yaw, gx, gy, gz, dt,
                                roll, pitch, yaw);
            float tgt;
            thr = depth::update(in.sp_throttle, in.depth, dt, tgt);
            break;
        }

#if defined(SROT_DISTANCE_CONTROL) && defined(SROT_FUSED_DISTANCE)
        case FlightMode::POS_HOLD: {
            // DEPTH_HOLD, and the point over the floor held on the camera (pos_hold.h).
            attitude::stabilize(in.sp_roll, in.sp_pitch, in.sp_yaw,
                                in.roll, in.pitch, in.yaw, gx, gy, gz, dt,
                                roll, pitch, yaw);
            float tgt;
            thr = depth::update(in.sp_throttle, in.depth, dt, tgt);
            movement::setDistanceSample(in.companion_velocity, esp_timer_get_time());
            movement::posHoldStep(in.sp_forward, in.sp_lateral, in.sp_yaw, dt, fwd, lat);
            break;
        }
#endif

        case FlightMode::SURFACE: {
            // Hold attitude and drive depth target to the surface (0 m).
            //
            // TRANSLATION AND YAW ARE ZEROED. SURFACE is a failsafe destination — reached on
            // leak, low thruster battery, or GCS loss — and on the GCS-loss case the last
            // sticks are stale by definition. This used to inherit fwd/lat from the
            // unconditional block above and pass in.sp_yaw straight through, so the vehicle
            // ascended while continuing to translate and yaw on whatever the last packet
            // said, indefinitely. A vehicle that has lost its operator should not still be
            // driving somewhere. (COMPANION_FEEDBACK.md §3.)
            //
            // Belt and braces with the staleness ramp in readInputs(): that handles a sender
            // that went quiet, this handles a sender that is still talking while the vehicle
            // is surfacing for an unrelated reason (a leak with the pilot still on the sticks).
            fwd = 0; lat = 0;
            attitude::stabilize(0, 0, 0,
                                in.roll, in.pitch, in.yaw, gx, gy, gz, dt,
                                roll, pitch, yaw);
            if (in.depth_ok) {
                thr = depth::surface(in.depth, dt);
            } else {
                // No depth sensor: the PID would see target 0 - measured 0 = no error and
                // command NO vertical thrust, i.e. a leak/battery/GCS failsafe would leave
                // the sub sitting where it is. Ascend open-loop instead — surfacing blind
                // beats not surfacing. (+throttle = ascend.)
                thr = DEPTH_LOST_ASCENT;
            }
            break;
        }

        case FlightMode::AUTO: {
            // Jetson-offloaded movement: heading + smoothed depth hold, translation/turn from
            // the movement primitive (which brakes on-board). STYLE spins via the demand directly.
            bool running = false;
#ifdef SROT_ICM42605
            const uint32_t moveStart = micros();
#endif
#ifdef SROT_DISTANCE_CONTROL
            movement::setDistanceSample(in.companion_velocity, esp_timer_get_time());
#endif
#ifdef SROT_ICM_CONTROL
            movement::setFusedDepthRate(depth::estimatorInUse() ? depth::estimatedVelocity() : NAN);
#endif
            movement::Demand md = movement::update(in.roll, in.pitch, in.yaw,
                                                   in.gx, in.gy, in.gz, in.depth, in.rpm, dt, running,
                                                   in.imu_ok, in.depth_ok, in.depth_stamp_ms);
#ifdef SROT_ICM42605
            nav_timing::section(nav_timing::Move, micros()-moveStart);
#endif
            if (md.spin) {
                roll = md.roll; pitch = md.pitch; yaw = md.yaw; thr = in.sp_throttle;
                fwd = 0; lat = 0;
            } else {
                // Explicit heading lock: a translate/hold leg locks the heading it started
                // with, and a finished TURN locks the heading it was commanded to reach. A
                // Centred yaw then holds exactly that, so "forward 3 s" tracks straight
                // instead of relying on whatever the attitude loop last latched.
#ifdef SROT_ICM42605
                const uint32_t attitudeStart = micros();
#endif
                if (md.yaw_lock_valid) attitude::holdYaw(md.yaw_lock);
                attitude::stabilize(0, 0, 0, in.roll, in.pitch, in.yaw, gx, gy, gz, dt,
                                    roll, pitch, yaw, md.yaw_rate_rad_s);
#ifdef SROT_ICM42605
                nav_timing::section(nav_timing::Attitude, micros()-attitudeStart);
                const uint32_t depthStart = micros();
#endif
                depth::setTarget(md.depth_target, md.depth_rate);
                float tgt; thr = depth::update(0, in.depth, dt, tgt);
#ifdef SROT_ICM42605
                nav_timing::section(nav_timing::Depth, micros()-depthStart);
#endif
                fwd = md.fwd; lat = md.lat;
            }
            break;
        }

        case FlightMode::STABILIZE:
        case FlightMode::STUNT:
        case FlightMode::PATTERN:
        case FlightMode::MOTOR_DETECT:
        default:
            attitude::stabilize(in.sp_roll, in.sp_pitch, in.sp_yaw,
                                in.roll, in.pitch, in.yaw, gx, gy, gz, dt,
                                roll, pitch, yaw);
            thr = in.sp_throttle;
            break;
    }
}

#ifdef SROT_ICM_CONTROL
static bool usesSharedFlightRates(FlightMode mode) {
    return mode == FlightMode::STABILIZE || mode == FlightMode::ACRO ||
           mode == FlightMode::DEPTH_HOLD || mode == FlightMode::AUTO ||
           mode == FlightMode::POS_HOLD;
}
#endif

SROT_FLIGHT_IRAM void Task_ControlLoop(void* pv) {
    const TickType_t period = pdMS_TO_TICKS(1000 / CONTROL_LOOP_HZ);
    TickType_t last = xTaskGetTickCount();
#ifdef SROT_ICM42605
    const uint32_t flightCpuMHz = getCpuFrequencyMhz();
#endif

    LoopIn in{};   // zero-init: a contended first-cycle lock must not feed garbage
    float norm[NUM_THRUSTERS] = {0};
    int16_t dshot[NUM_THRUSTERS] = {0};
    FlightMode prev_mode = FlightMode::MANUAL;
    bool prev_armed = false;         // disarmed->armed edge: reset controllers
#ifdef SROT_ICM_CONTROL
    bool previousRateControl = false;
#endif
    bool prev_autotune = false;
    bool prev_mtune = false;
    bool s_fs_surface = false;
    uint32_t pico_recovery_seen = 0, pico_recovery_ack = 0;
    uint32_t preserve_auto_hold_seq = 0;
    uint32_t prev_manoeuvre_seq = 0;
    uint32_t prev_mv_seq = 0;        // AUTO move-command edge
    bool kill_inhibit = false;
    bool kill_inhibit_published = false;
    bool kill_mode_reset = false;
    int previous_kill_state = -1;
    int kill_reported_published = -1;
    float at_depth0 = 0;             // depth captured at autotune start (runaway guard)
    const float dt = CONTROL_LOOP_DT;
    uint32_t stk_cnt = 0;
    extern volatile uint32_t g_stack_hw[6];
    extern volatile bool g_mtune_active;   // tells the DShot task to send RAW during MOTOR_TUNE

    flight_watchdog::watch();
    for (;;) {
        flight_watchdog::feed();
#ifdef SROT_QEMU_SPIN_S
        while (millis() > SROT_QEMU_SPIN_S * 1000u) {}   // test/qemu/boot.sh hangs this task
#endif
#ifdef SROT_ICM42605
        const uint32_t profileStart = micros();
#endif
        readInputs(in);
#ifdef SROT_ICM42605
        const uint32_t profileRead = micros();
#endif
#ifdef SROT_ICM_CONTROL
        // Take the latest coherent estimate after the slower state snapshots.
        const auto icm = icm_control_sample::take();
        const auto& imu = icm.sample;
        in.attitude = imu.attitude;
        in.roll = imu.angles.x; in.pitch = imu.angles.y; in.yaw = imu.angles.z;
        in.gx = imu.rates.x; in.gy = imu.rates.y; in.gz = imu.rates.z;
        in.control_gyro_stamp_us = imu.stamp_us;
        in.imu_attitude_stamp_ms = in.imu_gyro_stamp_ms = imu.stamp_ms;
        in.imu_ok = imu.stamp_us != 0;
        in.imu_ever_valid = imu.ever_valid;
#ifdef SROT_FUSED_DISTANCE
        in.imu_linear_stamp_ms = imu.holdover ? 0 : imu.stamp_ms;
        in.imu_generation = imu.generation;
        in.linear_accel = {imu.linear.x, imu.linear.y, imu.linear.z};
#endif
#endif
        in.imu_ok = in.imu_ok && in.imu_attitude_stamp_ms && in.imu_gyro_stamp_ms &&
            millis() - in.imu_attitude_stamp_ms < IMU_STALE_MS &&
            millis() - in.imu_gyro_stamp_ms < IMU_STALE_MS;
#ifdef SROT_ICM_CONTROL
        in.imu_ok = in.imu_ok && in.control_gyro_stamp_us &&
                    micros()-in.control_gyro_stamp_us < inertial::Attitude::gyroMaxAgeUs;
        const rotation::Vector rawRates{in.gx, in.gy, in.gz};
        const uint32_t gyroStamp = in.imu_ok ? in.control_gyro_stamp_us : 0;
        bool filterRates = false;
        rotation::Vector rates = rawRates;
        static uint32_t previousGeneration = 0;
        bool continuousRates = gyroStamp && imu.generation == previousGeneration;
        previousGeneration = imu.generation;
#ifdef SROT_ICM_NOTCH_SOURCES
        static attitude::RpmNotchBank<kNotchCount> notch;
        static uint16_t previousEpoch = 0;
        filterRates = in.armed && in.imu_ok && in.mode != FlightMode::AUTOTUNE &&
                                 (!in.autotune || in.mode == FlightMode::SURFACE);
        static bool filterWasEnabled = false;
        const bool sameFilter = filterRates == filterWasEnabled &&
            (!filterRates || in.rpm_evidence_epoch == previousEpoch);
        continuousRates = continuousRates && sameFilter;
        if (!filterRates || !continuousRates) notch = {};
        filterWasEnabled = filterRates;
        previousEpoch = in.rpm_evidence_epoch;
        constexpr uint32_t frameTransitUs =
            (sizeof(tl_rpm_evidence_t)*10000000u + PICO_LINK_BAUD-1)/PICO_LINK_BAUD;
        const bool demandFresh = in.rpm_output_stamp_ms &&
                                 millis()-in.rpm_output_stamp_ms < CTRL_OUTPUT_MAX_AGE_MS;
        float hz[kNotchCount]{};
        if (demandFresh && filterRates && in.rpm_receipt_us) {
            const uint64_t nowUs = esp_timer_get_time();
            for (size_t i = 0; i < kNotchCount; ++i) {
                hz[i] = attitude::motorHarmonicHz(in.notch_rpm[i], in.rpm_receipt_us, nowUs,
                                                 kNotchSources[i].order, frameTransitUs);
            }
        }
#endif
        // A late control tick can see several gyro edges. Advance measurement
        // filters in sample order and run the controller once on the newest
        // attitude and rate. Source changes clear the measurement history.
        icm_control_sample::RateSample earlier[icm_control_sample::historySize];
        unsigned earlierCount = 0;
        const uint32_t nowUs = micros();
        for (unsigned i = 0; gyroStamp && i < icm.count; ++i) {
            const auto& edge = icm.history[i];
            if (edge.stamp_us == gyroStamp ||
                nowUs-edge.stamp_us >= inertial::Attitude::gyroMaxAgeUs) continue;
            rotation::Vector replayed = edge.rates;
#ifdef SROT_ICM_VIBRATION_LOG
            uint8_t filterStatus = 0;
#endif
#ifdef SROT_ICM_NOTCH_SOURCES
            if (filterRates && continuousRates) {
                replayed = notch.update(edge.rates, edge.stamp_us, hz);
#ifdef SROT_ICM_VIBRATION_LOG
                filterStatus = notch.filterStatus();
#endif
            }
#endif
            if (continuousRates) {
                auto& sample = earlier[earlierCount++];
                sample.rates = replayed;
                sample.stamp_us = edge.stamp_us;
            }
#ifdef SROT_ICM_VIBRATION_LOG
            sd_log::queueIcmFilter(edge.stamp_us, edge.rates, replayed,
                                   static_cast<uint8_t>(in.mode), in.armed, filterStatus);
#endif
        }
#ifdef SROT_ICM_NOTCH_SOURCES
        if (filterRates) rates = notch.update(rawRates, gyroStamp, hz);
#endif
        if (!continuousRates) attitude::resetRateMeasurement();
        attitude::setMeasurement(in.attitude, gyroStamp, filterRates ? &rates : nullptr,
                                 earlier, earlierCount);
#ifdef SROT_ICM_VIBRATION_LOG
        uint8_t filterStatus = 0;
#ifdef SROT_ICM_NOTCH_SOURCES
        if (filterRates) filterStatus = notch.filterStatus();
#endif
        sd_log::queueIcmFilter(gyroStamp, rawRates, filterRates ? rates : rawRates,
                               static_cast<uint8_t>(in.mode), in.armed, filterStatus);
#endif
#endif
        const int kill_state = power_witness::state(in.kill_valid, in.kill, in.armed,
                                                    g_params.kill_esc_witness >= 0.5f &&
                                                        g_params.dshot_bidir >= 0.5f,
                                                    previous_kill_state, in.pico_fresh,
                                                    in.esc_present, mixer::activeOutputMask());
        const int kill_reported = power_witness::reported(kill_state, in.kill_valid);
        if (kill_reported != kill_reported_published) {
            StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 5);
            if (lk.ok()) {
                g_state.control.kill_state = static_cast<int8_t>(kill_reported);
                kill_reported_published = kill_reported;
            }
        }
        const bool was_kill_inhibited = kill_inhibit;
        if (!in.armed) kill_inhibit = false;
        else if (kill_state != 0) kill_inhibit = true;
        if (!kill_inhibit) kill_mode_reset = false;
        if (kill_inhibit != kill_inhibit_published) {
            StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 5);
            if (lk.ok()) {
                g_state.control.kill_inhibit = kill_inhibit;
                if (kill_inhibit)
                    g_state.control.manoeuvre.finish(MoveOutcome::FAILED, ManoeuvreReason::POWER);
                kill_inhibit_published = kill_inhibit;
            }
        }

        if (kill_inhibit && !was_kill_inhibited) {
            if (movement::type() != movement::Type::NONE) {
                movement::cancel(in.depth, in.depth_ok, MoveOutcome::FAILED);
            }
            autotune::abort(); motor_tune::abort();
            stunt::abort(); pattern::abort();
            attitude::reset(); depth::reset(in.depth); feedforward::reset();
            mav_stream::queueStatusText(kill_state == 1 ? MAV_SEVERITY_ERROR : MAV_SEVERITY_WARNING,
                kill_state == 1 ? "Thruster power cut - outputs inhibited"
                               : "Thruster power unknown - outputs inhibited");
        } else if (kill_state == 0 && previous_kill_state != 0 && kill_inhibit) {
            attitude::reset(); depth::reset(in.depth); feedforward::reset();
            mav_stream::queueStatusText(MAV_SEVERITY_INFO,
                                        "Thruster power restored - disarm to re-arm");
        }
        previous_kill_state = kill_state;
        if (kill_inhibit && !kill_mode_reset) {
            in.mode = FlightMode::STABILIZE;
            StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 6);
            if (lk.ok()) {
                g_state.control.mode = FlightMode::STABILIZE;
                g_state.control.autotune_active = false;
                kill_mode_reset = true;
            }
        }
#ifdef SROT_FUSED_DISTANCE
        {
            const uint64_t now_us = esp_timer_get_time();
#ifdef SROT_ICM_CONTROL
            const uint64_t sample_us = in.imu_ok
                ? now_us-(static_cast<uint32_t>(now_us)-in.control_gyro_stamp_us) : 0;
            const uint64_t acceleration_us = in.imu_linear_stamp_ms ? sample_us : 0;
            fused_distance::Pose pose{sample_us, acceleration_us,
                in.roll, in.pitch, in.yaw, in.linear_accel.x, in.linear_accel.y, in.linear_accel.z,
                in.imu_generation};
            in.level_n = pose.level_n = inertial::Attitude::gravity * imu.pulled.y;
            in.level_e = pose.level_e = -inertial::Attitude::gravity * imu.pulled.x;
            movement::setDistancePose(pose);
#else
            const uint32_t now_ms = static_cast<uint32_t>(now_us / 1000);
            auto toBootUs = [&](uint32_t stamp, uint32_t max_age_ms) -> uint64_t {
                const uint32_t age_ms = now_ms - stamp;
                return stamp && age_ms <= max_age_ms ? (now_us / 1000 - age_ms) * 1000 : 0;
            };
            movement::setDistancePose({
                in.imu_ok ? toBootUs(in.imu_attitude_stamp_ms, 60) : 0,
                toBootUs(in.imu_linear_stamp_ms, 100),
                in.roll, in.pitch, in.yaw, in.linear_accel.x, in.linear_accel.y, in.linear_accel.z,
                in.imu_generation
            });
#endif
            movement::trackTargets(now_us);
        }
#endif
        if (s_fs_surface) {
            StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 7);
            if (lk.ok()) {
                auto& control = g_state.control;
                s_fs_surface = control.armed;
                control.failsafe_surface = s_fs_surface;
                if (s_fs_surface) {
                    control.mode = FlightMode::SURFACE;
                    control.manoeuvre.finish(MoveOutcome::FAILED, ManoeuvreReason::FAILSAFE);
                    if (in.pico_recovery_pending) pico_recovery_ack = in.pico_recovery_seq;
                }
                else { in.armed = false; pico_recovery_ack = 0; }
            }
            if (s_fs_surface) in.mode = FlightMode::SURFACE;
        }
        in.depth_ok = in.depth_ok && in.depth_stamp_ms != 0 &&
                      millis()-in.depth_stamp_ms < DEPTH_STALE_MS && isfinite(in.depth);
        depth::setPressureSampleStamp(in.depth_ok ? in.depth_stamp_ms : 0);
#ifdef SROT_ICM_CONTROL
        depth::beginControlTick();
        // The vertical aid stays through a BNO tilt holdover. A tilt error of t leaks
        // gravity into earth-down acceleration as g(1 - cos t), 0.006 m/s^2 at 2 degrees,
        // which the estimator's bias term absorbs; withdrawing the aid instead put the depth
        // loop back on the differentiated pressure, 2.6x noisier (measured-bars 125), every
        // time a turn or a rocking hull paused the reference (ICM_CTL_LO), and switched it
        // back on restore. in.imu_ok still bounds the holdover (tiltMaxAgeUs). The horizontal
        // channel, where the leak is g sin t, keeps its holdover gate (imu_linear_stamp_ms).
        const bool depthAidFresh = in.depth_ok && in.imu_ok;
        depth::setVerticalAcceleration(depthAidFresh ? imu.stamp_us : 0,
                                      depthAidFresh ? imu.attitude.rotate(imu.linear).z : 0.0f);
        depth::observe(in.depth_ok ? in.depth : NAN);
#endif
        if (++stk_cnt >= CONTROL_LOOP_HZ) { stk_cnt = 0; g_stack_hw[2] = uxTaskGetStackHighWaterMark(nullptr); }

        // Advance any active calibration routine (it may drive motors via the
        // test-override hook, honoured below).
        if (in.armed && in.pico_recovery_pending) calibration::cancelMotorTests();
#ifdef SROT_ICM_CONTROL
        const uint32_t cal_now = millis();
        const bool cal_imu_fresh = in.bno_valid && in.bno_attitude_stamp_ms && in.bno_gyro_stamp_ms &&
            cal_now-in.bno_attitude_stamp_ms < IMU_STALE_MS && cal_now-in.bno_gyro_stamp_ms < IMU_STALE_MS;
        calibration::update(in.bno_angles.x, in.bno_angles.y, in.bno_angles.z,
                            in.bno_gyro.x, in.bno_gyro.y, in.bno_gyro.z,
                            in.grav_x, in.grav_y, in.grav_z, in.mx, in.my, in.mz,
                            in.pressure, cal_now, cal_imu_fresh,
#else
        calibration::update(in.roll, in.pitch, in.yaw, in.gx, in.gy, in.gz,
                            in.grav_x, in.grav_y, in.grav_z, in.mx, in.my, in.mz,
                            in.pressure, millis(), in.imu_ok,
#endif
                            in.depth_ok && millis() - in.depth_stamp_ms <= 250,
                            in.gravity_stamp_ms && millis() - in.gravity_stamp_ms < IMU_STALE_MS,
                            in.mag_stamp_ms && millis() - in.mag_stamp_ms < IMU_STALE_MS);

        // On the DISARMED -> ARMED edge, reset the controllers. While disarmed the PID
        // integrators, the feedforward trim (s_trim_*) and the yaw-hold latch keep
        // accumulating against an attitude error nobody is correcting, so by the time you
        // arm they can hold a large demand — the sub would lurch on arm with the sticks
        // centred. Same canonical trio used on mode entry below.
        if (in.armed && !prev_armed) {
            attitude::reset();
            depth::reset(in.depth);
            feedforward::reset();
            // Also drop any stale motor-test override left over from a previous session,
            // so re-arming can never resume driving the last-tested motor.
            StateLock lk(g_state.mtx_thrusters, pdMS_TO_TICKS(2), 8);
            if (lk.ok()) {
                g_state.thrusters.test_override = false;
                g_state.thrusters.test_motor    = -1;
                g_state.thrusters.test_expire_ms = 0;
            }
            in.test_override = false;
        }
        // ARMED -> DISARMED: stop everything that would otherwise keep advancing while
        // disarmed and resume the moment you re-arm. None of these state machines had an
        // armed gate, so a tune/move interrupted by a disarm silently continued and then
        // drove the motors again on the next arm.
        if (!in.armed && prev_armed) {
            calibration::cancelMotorDetect();
            // A motor-test/calibration override must not outlive disarm. Clear the
            // local snapshot even if the shared-state lock is busy; the final
            // armed gate below independently protects this cycle's output.
            {
                StateLock lk(g_state.mtx_thrusters, pdMS_TO_TICKS(2), 9);
                if (lk.ok()) {
                    g_state.thrusters.test_override = false;
                    g_state.thrusters.test_motor = -1;
                    g_state.thrusters.test_throttle = 0;
                    g_state.thrusters.test_expire_ms = 0;
                }
            }
            in.test_override = false;
            in.test_motor = -1;
            in.test_throttle = 0;
            in.test_expire = 0;
            motor_tune::abort();
            autotune::abort();
            movement::abort(in.depth, in.depth_ok);
            // STUNT and PATTERN had no abort(), so they kept their phase across a disarm
            // and resumed driving thrusters on the next arm with no new command — e.g. a
            // panic-disarm 200 deg into a 360 deg spin would finish the remaining 160 deg
            // the instant you re-armed. Disarming does not change the GCS mode selector,
            // so the mode-entry reset never re-fired to restart them cleanly.
            stunt::abort();
            pattern::abort();
            {   // drop any calibration routine (MOTOR_DETECT/MOTOR_TEST re-assert
                // test_override every cycle, which would defeat the arm-edge clear above)
                StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(2), 10);
                if (lk.ok()) g_state.cal.routine = CalRoutine::NONE;
            }
            {   // A stale stick from before the disarm must not become thrust on re-arm.
                StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 11);
                if (lk.ok()) {
                    g_state.control.manoeuvre.finish(MoveOutcome::CANCELLED, ManoeuvreReason::DISARM);
                    g_state.control.sp_forward = 0; g_state.control.sp_lateral  = 0;
                    g_state.control.sp_throttle = 0; g_state.control.sp_yaw     = 0;
                    g_state.control.sp_roll = 0;     g_state.control.sp_pitch   = 0;
                    g_state.control.autotune_active = false;
                }
            }
            in.sp_forward = 0; in.sp_lateral = 0; in.sp_throttle = 0; in.sp_yaw = 0;
        }
        prev_armed = in.armed;

        // Depth-dependent modes need a working Bar30. Without one, depth is a constant 0
        // and these modes don't just degrade — DEPTH_HOLD's integrator winds up against a
        // fixed 0 and AUTO's dive legs can never complete. Refuse them (with a reason) and
        // fall back to STABILIZE, which flies fine without depth. SURFACE is NOT blocked:
        // it has an open-loop ascent fallback above and is a failsafe destination.
        //
        // PATTERN is in this list. It was missing, and that only became harmful once PATTERN
        // came under the safety monitor: its HEADROOM step commands entry_depth + headroom
        // while depth reads a constant 0, so any headroom beyond ST_DEPTH_DELTA now reads as
        // a depth runaway and DISARMS. Refusing the mode says the same thing in the right
        // way — a message the pilot can act on instead of a disarm they have to diagnose.
        if (!in.depth_ok &&
            (in.mode == FlightMode::DEPTH_HOLD || in.mode == FlightMode::AUTO ||
             in.mode == FlightMode::PATTERN || in.mode == FlightMode::POS_HOLD)) {
            static uint32_t s_last_warn = 0;
            if (millis() - s_last_warn > 3000) {
                s_last_warn = millis();
                // Name the REASON. Three different faults produced this one message, so an
                // intermittent refusal at the water was undiagnosable -- the operator saw a
                // good depth number beside a "no sensor" error with no way to tell which
                // fired. Jitter is by far the most common and is now tunable (BARO_JIT_MAX).
                const uint8_t why = bar30::healthReason();
                char b[64];
                if (why == 1) {
                    snprintf(b, sizeof(b), "Depth refused: baro jitter %.1f mbar",
                             (double)bar30::jitterP2P());
                } else if (why == 2) {
                    snprintf(b, sizeof(b), "Depth refused: baro read failures");
                } else if (why == 3) {
                    snprintf(b, sizeof(b), "Depth refused: %s", bar30::initStatusText());
                } else {
                    snprintf(b, sizeof(b), "Depth refused: baro sample stale");
                }
                mav_stream::queueStatusText(MAV_SEVERITY_ERROR, b);
            }
            in.mode = FlightMode::STABILIZE;
            StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 12);
            if (lk.ok()) {
                g_state.control.manoeuvre.finish(MoveOutcome::FAILED, ManoeuvreReason::SENSOR);
                g_state.control.mode = FlightMode::STABILIZE;
            }
        }

        // MOTOR_DETECT finished (the routine cleared itself) -> return to MANUAL so the
        // vehicle doesn't sit in a mode whose job is done. prev_mode is still MOTOR_DETECT
        // here, so the leave-mode cleanup below is a no-op and this is the only transition.
        if (in.mode == FlightMode::MOTOR_DETECT && prev_mode == FlightMode::MOTOR_DETECT) {
            bool detect_running = true; // a lock miss is not proof of completion
            { StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(2), 13);
              if (lk.ok()) detect_running = (g_state.cal.routine == CalRoutine::MOTOR_DETECT); }
            if (!detect_running) {
                // MANUAL and DISARMED, not STABILIZE-still-armed.
                //
                // MOTOR_DETECT has just rewritten the very direction signs the attitude
                // controllers depend on. Handing an armed hull straight to a closed-loop
                // controller means the first thing that happens after an unverified sign
                // change is a control loop acting on it. On 2026-08-07 that flipped the
                // vehicle in water the instant detect finished.
                //
                // The operator re-arms when they are ready to check the result. Disarming is
                // the part that matters -- a mode change alone would still leave thrusters live.
                in.mode  = FlightMode::MANUAL;
                in.armed = false;
                StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 14);
                if (lk.ok()) {
                    g_state.control.mode  = FlightMode::MANUAL;
                    g_state.control.armed = false;
                }
                mav_stream::queueStatusText(MAV_SEVERITY_INFO,
                    "Motor detect done - DISARMED in MANUAL. Re-arm to verify axes.");
            }
        }

        // MOTOR_DETECT drives the thrusters, so it needs to be armed. Refuse otherwise
        // rather than sitting in a mode that silently does nothing.
        if (in.mode == FlightMode::MOTOR_DETECT && !in.armed) {
            static uint32_t s_last_md_warn = 0;
            if (millis() - s_last_md_warn > 3000) {
                s_last_md_warn = millis();
                mav_stream::queueStatusText(MAV_SEVERITY_WARNING,
                                            "Motor detect: arm first (needs water, free to rotate)");
            }
            in.mode = FlightMode::STABILIZE;
            StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 15);
            if (lk.ok()) g_state.control.mode = FlightMode::STABILIZE;
        }

        // On mode entry, reset controllers and arm the stunt/pattern SMs.
        const bool new_manoeuvre = in.manoeuvre_seq != prev_manoeuvre_seq &&
            (in.mode == FlightMode::STUNT || in.mode == FlightMode::PATTERN);
        if (in.mode != prev_mode || new_manoeuvre) {
            prev_manoeuvre_seq = in.manoeuvre_seq;
            const bool completed_move_handoff = preserve_auto_hold_seq != 0 &&
                preserve_auto_hold_seq == in.mv_seq;
            preserve_auto_hold_seq = 0;
            const bool keep_depth = depth_carry::keepsController(
                prev_mode, in.mode, in.armed, in.depth_ok, completed_move_handoff);
            const bool depth_hold_to_auto = keep_depth && in.mode == FlightMode::AUTO;
            if (!keep_depth) {
                depth::reset(in.depth);
#ifdef SROT_ICM_CONTROL
                const bool keepRates = previousRateControl && in.armed && in.imu_ok &&
                    !kill_inhibit && !in.pico_recovery_pending && in.direction_snapshot_valid &&
                    !in.test_override && !in.autotune && usesSharedFlightRates(in.mode);
                if (keepRates) {
                    attitude::handoff();
                    feedforward::resetDepthTrim();
                } else
#endif
                {
                    attitude::reset();
                    feedforward::reset();
                }
            }
            if (in.mode == FlightMode::STUNT) {
                stunt::start(in.stunt_axis, in.stunt_target_deg, g_params.stunt_rate);
            } else if (in.mode == FlightMode::PATTERN) {
                float hr = (in.pattern_headroom > 0) ? in.pattern_headroom : g_params.headroom_depth;
                pattern::start(hr, in.depth, in.yaw);
#if defined(SROT_DISTANCE_CONTROL) && defined(SROT_FUSED_DISTANCE)
            } else if (in.mode == FlightMode::POS_HOLD) {
                // ArduSub refuses POSHOLD without a position; so do we, with the reason,
                // and fall back to DEPTH_HOLD, which the depth gate above already allows.
                movement::setDistanceSample(in.companion_velocity, esp_timer_get_time());
                if (movement::posHoldEnter()) {
                    mav_stream::queueStatusText(MAV_SEVERITY_INFO, "POS_HOLD: holding position on flow");
                } else {
                    mav_stream::queueStatusText(MAV_SEVERITY_WARNING,
                        "POS_HOLD refused: no fresh flow or pose; DEPTH_HOLD");
                    in.mode = FlightMode::DEPTH_HOLD;
                    StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 30);
                    if (lk.ok() && g_state.control.mode == FlightMode::POS_HOLD)
                        g_state.control.mode = FlightMode::DEPTH_HOLD;
                }
#endif
            } else if (in.mode == FlightMode::AUTO) {
                // Latch the depth setpoint, idle station-keep. From DEPTH_HOLD that is the
                // held target, not the depth of the moment (depth_carry.h).
                movement::enter(depth_hold_to_auto && isfinite(depth::target())
                                ? depth::target() : in.depth);
            } else if (in.mode == FlightMode::MOTOR_DETECT) {
                // Actually START the detect routine. Selecting the mode used to do nothing
                // at all — FlightMode::MOTOR_DETECT falls through to the STABILIZE branch
                // and CalRoutine::MOTOR_DETECT was never assigned anywhere, so the button
                // was dead. calibration::update() calls beginRoutine() on the change, which
                // resets the routine's own per-motor state.
                StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(2), 16);
                if (lk.ok()) {
                    g_state.cal.routine  = CalRoutine::MOTOR_DETECT;
                    g_state.cal.step     = 0;
                    g_state.cal.progress = 0;
                    g_state.cal.result   = CalResult::NONE;
                }
                mav_stream::queueStatusText(MAV_SEVERITY_WARNING,
                    "Motor detect: thrusters will pulse - needs water, free to rotate");
            }
            // Leaving MOTOR_DETECT must stop it driving motors.
            if (prev_mode == FlightMode::MOTOR_DETECT && in.mode != FlightMode::MOTOR_DETECT) {
                calibration::cancelMotorDetect();
                in.test_override = false;
                in.test_motor = -1;
                in.test_throttle = 0;
                in.test_expire = 0;
            }
            // Leaving AUTO must END the running move, or it is stranded on IN_PROGRESS for
            // ever and the companion's action hangs. (COMPANION_FEEDBACK.md §1 — their highest
            // severity item, and it fires exactly when the vehicle is already in trouble.)
            //
            // Displace AUTO mid-move and the mv_* publish at the bottom of this loop stops
            // running, so mv_active freezes true and mv_done_seq never advances — and
            // mav_stream's done-condition `(mv_done_seq == s_seq) || (s_seen_active &&
            // !mv_active)` then has BOTH terms permanently false. The un-started escape hatch
            // there needs !s_seen_active, so it cannot rescue a move that had already begun.
            // Nothing else writes those fields: COMMAND_ACK IN_PROGRESS at 3 Hz, for ever.
            //
            // cancel(), NOT abort(): abort() parks the command in PH_BRAKE, which only
            // advances inside movement::update() — and update() is only reached from the AUTO
            // branch we are leaving. It would swap one permanent non-terminal state for
            // another. See movement.h.
            //
            // This one hook covers BOTH ways AUTO is displaced. An operator/GCS mode change
            // arrives through readInputs(). A failsafe forces the mode further down this same
            // loop, after this block has run — so it is caught on the next cycle (2 ms later),
            // by which point computeDemands() has already stopped calling movement::update().
            if (prev_mode == FlightMode::AUTO && in.mode != FlightMode::AUTO) {
                movement::cancel(in.depth, in.depth_ok);
            }
            prev_mode = in.mode;
        }

        // AUTO: start a new movement command on a rising mv_seq (from Task_MAVLink). A new
        // command preempts the current one.
        //
        // start() now carries the outgoing leg's travel axis and speed forward (see the
        // capture in movement::start), so a preempting STOP brakes the momentum it inherited
        // instead of coasting. For every other verb the acceleration ramp smooths the
        // transition as before.
        //
        // COMPANION_COMMS.md claimed preemption did "a quick brake first". It never did — there
        // is no null-momentum phase between the two commands, just a direct hand-over. Rather
        // than insert a brake (which would add an unbounded stall to every mission sequence,
        // and the companion sequences legs back-to-back deliberately), the doc is corrected to
        // describe what actually happens. See Stage C3 of the L0 plan.
        if (in.mode == FlightMode::AUTO && in.mv_seq != prev_mv_seq &&
            in.mv_seq != in.mv_retired_seq) {
#ifdef SROT_ICM42605
            const uint32_t admitStart = micros();
#endif
            if (kill_inhibit) {
                bool rejected = false;
                {
                    StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(1), 17);
                    if (lk.ok() && g_state.control.kill_inhibit &&
                        g_state.control.mv_seq == in.mv_seq) {
                        movement::cancel(in.depth, in.depth_ok, MoveOutcome::FAILED);
                        prev_mv_seq = in.mv_seq;
                        rejected = true;
                    }
                }
                if (rejected) {
                    mav_stream::queueStatusText(MAV_SEVERITY_WARNING,
                        "SROT_MOVE failed: thruster power inhibited");
                }
            } else {
                bool prior_result_saved = true;
                if (prev_mv_seq != 0 && movement::type() == movement::Type::NONE &&
                    movement::outcome() != MoveOutcome::NONE) {
                    StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(1), 18);
                    prior_result_saved = lk.ok();
                    if (lk.ok()) {
                        g_state.control.mv_done_seq = prev_mv_seq;
                        g_state.control.mv_done_outcome = movement::outcome();
                    }
                }
                // A new start resets the module's terminal outcome. If its prior
                // publication missed the lock, retry before consuming the new seq.
                if (prior_result_saved) {
#ifdef SROT_DISTANCE_CONTROL
                    movement::setDistanceSample(in.companion_velocity, esp_timer_get_time());
#endif
                    movement::start((movement::Type)in.mv_type, in.mv_primary, in.mv_speed,
                                    in.mv_submode, in.mv_aux, in.mv_timeout, in.yaw, in.depth,
                                    attitude::heldHeading());
                    prev_mv_seq = in.mv_seq;
                }
            }
#ifdef SROT_ICM42605
            nav_timing::section(nav_timing::Admit, micros()-admitStart);
#endif
        }

        // Tune modes. AUTOTUNE = flight-loop relay tune (ATUNE param also triggers it).
        // MOTOR_TUNE = per-thruster RPM tune (gated by MTUNE_EN; spins motors in water).
        // Both require ARMED: previously the state machines advanced while disarmed, so a
        // tune "ran" against dead motors, consumed its phases, and then drove the motors on
        // the next arm. Requiring armed also makes DISARM the universal stop button.
        bool at_active = !kill_inhibit && in.armed && in.mode != FlightMode::SURFACE &&
                         (in.autotune || in.mode == FlightMode::AUTOTUNE);
        bool mt_active = !kill_inhibit && (in.mode == FlightMode::MOTOR_TUNE) &&
                         (g_params.mtune_en > 0.5f) && in.armed;
        g_mtune_active = mt_active;
        if (at_active && !prev_autotune) {
            autotune::start(in.depth_ok); at_depth0 = in.depth;
            // Put the vehicle IN AutoTune mode, whichever way the tune was triggered.
            // The ATUNE param (and MAV_CMD_USER_5) set autotune_active with no reference to
            // the flight mode, and the gate below is `in.autotune || mode == AUTOTUNE` — so
            // setting ATUNE while disarmed latched, and the next arm started a full-authority
            // relay tune in whatever mode the pilot happened to be in, with the GCS and OLED
            // still showing MANUAL (or STABILIZE, or...). Reflecting it in the mode makes
            // what the vehicle is actually doing visible everywhere the mode is displayed.
            if (in.mode != FlightMode::AUTOTUNE) {
                StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 19);
                if (lk.ok()) g_state.control.mode = FlightMode::AUTOTUNE;
                in.mode = FlightMode::AUTOTUNE;
            }
            // Kept under 50 chars — MAVLink's STATUSTEXT.text field is char[50] and
            // anything past it is silently dropped, tail first.
            mav_stream::queueStatusText(MAV_SEVERITY_WARNING,
                                        "AUTOTUNE started - thrusters WILL drive");
        }
        // Leaving AUTOTUNE mode / clearing ATUNE must actually STOP the tuner. Previously
        // the loop just stopped calling update(), freezing the state machine mid-phase so
        // it resumed where it left off next time.
        if (!at_active && prev_autotune) {
            autotune::abort();
            mav_stream::queueStatusText(MAV_SEVERITY_INFO, "Autotune stopped");
        }
        if (mt_active && !prev_mtune) { motor_tune::start(); at_depth0 = in.depth;
                                        ui_log::set("MTune: motors will spin");
                                        mav_stream::queueStatusText(MAV_SEVERITY_WARNING,
                                            "Motor tune started - thrusters will spin"); }
        if (!mt_active && prev_mtune) {   // same freeze problem as autotune — really stop it
            motor_tune::abort();
            mav_stream::queueStatusText(MAV_SEVERITY_INFO, "Motor tune stopped");
        }
        // Explain the two ways these silently do nothing, instead of leaving the pilot guessing.
        if (in.mode == FlightMode::MOTOR_TUNE && !in.armed && !prev_mtune)
            ui_log::set("MTune: arm, then select");   // canArm refuses arming IN this mode
        if (in.mode == FlightMode::MOTOR_TUNE && g_params.mtune_en <= 0.5f && !prev_mtune)
            ui_log::set("MTune off: set MTUNE_EN=1");
        prev_autotune = at_active;
        prev_mtune = mt_active;

        // Safety monitor: while any AUTOMATIC maneuver is armed, a tumble/spin-out (and
        // RPM/NaN/depth-runaway) aborts it and DISARMS. The leak/battery/GCS
        // surface-failsafe below is separate.
        //
        // STUNT and PATTERN are included. They were not, which left the two modes that
        // drive full authority with no pilot in the loop as the ONLY automatic modes with
        // no guard at all — a PATTERN step that never converged (a current holding the
        // vehicle off depth, a stuck sensor) drove full heave indefinitely with nothing to
        // stop it. They now get the same coverage as a tune or a move.
        bool auto_armed  = (in.mode == FlightMode::AUTO)    && in.armed;
        bool stunt_armed = (in.mode == FlightMode::STUNT)   && in.armed;
        bool patt_armed  = (in.mode == FlightMode::PATTERN) && in.armed;
        if ((at_active || mt_active || auto_armed || stunt_armed || patt_armed) && in.armed) {
            const char* why = nullptr;
            // Depth reference for the runaway guard. A tune must not move depth at all, so it
            // is checked against where it started. AUTO and PATTERN *command* depth, so check
            // against the active SETPOINT instead: passing the current depth (as this did)
            // made the delta identically zero, i.e. AUTO had no depth protection whatsoever.
            // depth::target() is one cycle stale at 500 Hz, irrelevant next to ST_DEPTH_DELTA.
            float d0 = (at_active || mt_active) ? at_depth0 : depth::target();
            // Commanded rotations pass ST_ANGLE_MAX almost immediately and used to disarm
            // themselves mid-manoeuvre. Exempt ONLY the angle guard for those: a STYLE move,
            // and STUNT (whose whole purpose is a 360 deg rotation about one axis). The rate,
            // depth and RPM guards still apply, and those are what catch a genuine tumble.
            bool spinning = (auto_armed && movement::type() == movement::Type::STYLE) ||
                            stunt_armed;
            // STUNT owns no depth setpoint — it passes the pilot's throttle straight through
            // and never calls depth::setTarget(), so d0 is frozen at the mode-entry depth.
            // Checking against it would disarm mid-roll, possibly inverted, for a deliberate
            // pilot climb. Every other guard still applies to STUNT.
            bool depth_ref_valid = !stunt_armed;
            bool safe = safety_monitor::ok(in.roll, in.pitch, in.gx, in.gy, in.gz, in.depth, d0,
                                           mt_active ? in.rpm : nullptr, mt_active ? NUM_THRUSTERS : 0, &why,
                                           spinning, depth_ref_valid);
#ifdef SROT_ICM_CONTROL
            if (!in.imu_ok) { safe = false; why = "ICM attitude unavailable"; }
#endif
            if (!safe) {
                autotune::abort(); motor_tune::abort();
#ifdef SROT_ICM_CONTROL
                if (!in.imu_ok) movement::cancel(in.depth, in.depth_ok, MoveOutcome::FAILED);
                else
#endif
                movement::abort(in.depth, in.depth_ok);
                stunt::abort(); pattern::abort();
                char b[64]; snprintf(b, sizeof(b), "Disarmed: %s", why ? why : "safety abort");
                mav_stream::queueStatusText(MAV_SEVERITY_ERROR, b);   // -> GCS log + OLED
                StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 20);
                if (lk.ok()) {
                    g_state.control.manoeuvre.finish(MoveOutcome::FAILED, ManoeuvreReason::SAFETY);
                    g_state.control.armed = false;
                    g_state.control.autotune_active = false;
                }
                in.armed = false;
                // Clear the LOCAL latches too. They were captured before this check, so the
                // tune branch further down still ran on an aborted tuner, saw "not running"
                // and queued "Disarmed: autotune finished" immediately after the safety
                // reason — reporting success for a run that was killed.
                at_active = false;
                mt_active = false;
                g_mtune_active = false;
                // And the EDGE latches, which were assigned above this block. Leaving them
                // set means next cycle sees (!at_active && prev_autotune) and fires the
                // ordinary stop-edge: a redundant abort plus an "Autotune stopped" INFO
                // queued one cycle behind the safety ERROR that actually explains it. The
                // tuners are already aborted here, so there is no edge left to handle.
                prev_autotune = false;
                prev_mtune = false;
            }
        }

#if THRUSTER_BACKEND == THRUSTER_PICO
        if (in.armed && in.pico_recovery_pending && !kill_inhibit) {
            s_fs_surface = true;
            if (pico_recovery_seen != in.pico_recovery_seq) {
                pico_recovery_seen = in.pico_recovery_seq;
                if (movement::type() != movement::Type::NONE) {
                    movement::cancel(in.depth, in.depth_ok, MoveOutcome::FAILED);
                }
                autotune::abort(); motor_tune::abort(); stunt::abort(); pattern::abort();
                mav_stream::queueStatusText(MAV_SEVERITY_CRITICAL,
                    "Failsafe: Pico recovery - SURFACE after neutral");
            }
            calibration::cancelMotorTests();
            in.test_override = false;
            at_active = mt_active = g_mtune_active = false;
            prev_autotune = prev_mtune = false;
            in.mode = FlightMode::SURFACE;
            StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 21);
            if (lk.ok()) {
                auto& control = g_state.control;
                s_fs_surface = control.armed;
                control.failsafe_surface = s_fs_surface;
                if (s_fs_surface) {
                    control.mode = FlightMode::SURFACE;
                    control.autotune_active = false;
                    control.manoeuvre.finish(MoveOutcome::FAILED, ManoeuvreReason::FAILSAFE);
                    pico_recovery_ack = in.pico_recovery_seq;
                } else { in.armed = false; pico_recovery_ack = 0; }
            }
        }
#endif

        // Feed the thruster-pack voltage to the mixer's open-loop thrust linearisation.
        // 0 volts (no fresh ESP-NOW source) leaves the output uncompensated when
        // disarmed; armed, the mixer keeps the value it had.
        mixer::setBatteryVoltage(in.thr_volts, dt, in.armed);

        // --- Failsafes → controlled SURFACE ascent. ---
        // Declared OUTSIDE the mode guard so it can be cleared while already surfacing —
        // see the else branch at the bottom.
        static uint32_t s_bat_low_since = 0;
        // Was SURFACE entered BY A FAILSAFE, or did the operator ask for it?
        //
        // The auto-disarm below must only apply to the failsafe case. SURFACE is a normal,
        // directly selectable mode (JS_MODE_SURFACE / DO_SET_MODE 9), and a pilot who chooses
        // it to end a dive and hold at the top would otherwise be disarmed out from under
        // themselves after FS_SURFACE_HOLD_MS. Latch the failsafe at its source and
        // publish it for command admission. A confirmed disarm clears the latch.
        static uint32_t s_at_surface_since = 0;
        static bool s_surface_disarm_pending = false;
        // An operator-selected ascent can become a failsafe ascent if a fault appears.
        if (!s_fs_surface) {
            // A new surfacing must observe its own full hold window.
            s_at_surface_since = 0;
            s_surface_disarm_pending = false;
            bool fs = false;
            const char* fs_why = nullptr;
            // Kept in lockstep with fs_why: every branch that assigns fs_why also assigns
            // this, so a later branch overwriting the reason cannot leave a stale flag and
            // print another failsafe's reason with a voltage stapled to it.
            bool fs_is_bat = false;
            if (g_params.leak_en > 0 && in.leak) { fs = true; fs_why = "leak"; fs_is_bat = false; }
            // Watch the THRUSTER battery, not the electronics one. This used to test
            // in.pm1 (the local ADC = SBC/electronics pack) against FS_BAT_VOLTAGE, which
            // is clearly a thruster-pack threshold — so it was guarding the wrong battery.
            // in.thr_volts is 0 when no fresh thruster-voltage source exists, and the
            // > 1.0 test then makes this inert rather than surfacing on a 0 V reading.
            // DEBOUNCED, unlike the others. A 4S LiPo driving eight T200s sags well over a
            // volt under load, so an instantaneous test would surface the vehicle mid-burst on
            // a pack that is actually fine. Require the voltage to stay low continuously for
            // FS_BAT_HOLD_MS; any sample above the threshold resets the timer. The 2nd board
            // already averages its ADC over 500 ms and sends at 4 Hz, so 3 s is ~12
            // consecutive low readings — far too long for a transient, still early enough that
            // a genuinely flat pack surfaces with reserve to spare.
            //
            // Note this ALSO makes the failsafe real for the first time: thr_volts was 0 until
            // the 2nd board's ESP-NOW sender existed, so the > 1.0 guard kept the whole branch
            // inert. 0 still means "no source", never "flat battery".
            //
            // The timer only runs while ARMED. The failsafe only ACTS when armed, so
            // counting idle bench time would let the 3 s window expire long before anyone
            // armed — and then surface on the very first armed cycle with zero debounce
            // actually observed under load. That is the same false trip this exists to
            // prevent, just relocated to the arm boundary.
            const float bat_v = in.thr_volts;
            if (in.armed && g_params.fs_bat_enable > 0 &&
                bat_v > 1.0f && bat_v < g_params.fs_bat_voltage) {
                uint32_t nb = millis();
                if (s_bat_low_since == 0) s_bat_low_since = nb;
                if (nb - s_bat_low_since >= FS_BAT_HOLD_MS) {
                    fs = true; fs_why = "low thruster battery"; fs_is_bat = true;
                }
            } else {
                s_bat_low_since = 0;
            }
            // The depth floor. A finite reading only: an unhealthy barometer is reported by
            // its own path, and a NaN must never read as "too deep" or "fine" here.
            static uint32_t s_deep_since = 0;
            if (in.armed && g_params.fs_depth_max > 0 && in.depth_ok &&
                isfinite(in.depth) && in.depth > g_params.fs_depth_max) {
                const uint32_t nd = millis();
                if (s_deep_since == 0) s_deep_since = nd;
                if (nd - s_deep_since >= FS_DEPTH_HOLD_MS) {
                    fs = true; fs_why = "depth floor"; fs_is_bat = false;
                }
            } else {
                s_deep_since = 0;
            }
            // ESC temperature (ArduSub's FS_TEMP, on the part that heats). Warn once at
            // FS_ESC_TEMP - 10; at the limit for FS_ESC_TEMP_HOLD_MS, warn again every
            // FS_ESC_TEMP_REPEAT_MS, and surface only with FS_ESC_TEMP_ACT 1. Our ESC
            // firmware ships its own thermal cut disabled, so nothing else watches it.
            static uint32_t s_hot_since = 0, s_hot_said = 0;
            static bool s_hot_warned = false;
            if (in.armed && g_params.fs_esc_temp > 0 && isfinite(in.esc_temp_max)) {
                if (!s_hot_warned && in.esc_temp_max >= g_params.fs_esc_temp - FS_ESC_TEMP_WARN_C) {
                    s_hot_warned = true;
                    char b[64];
                    snprintf(b, sizeof(b), "ESC M%u at %.0f C (limit %.0f)",
                             unsigned(in.esc_temp_motor), in.esc_temp_max, g_params.fs_esc_temp);
                    mav_stream::queueStatusText(MAV_SEVERITY_WARNING, b);
                }
                if (in.esc_temp_max >= g_params.fs_esc_temp) {
                    const uint32_t nh = millis();
                    if (s_hot_since == 0) s_hot_since = nh;
                    if (nh - s_hot_since >= FS_ESC_TEMP_HOLD_MS) {
                        if (g_params.fs_esc_temp_act >= 0.5f) {
                            fs = true; fs_why = "ESC overheat"; fs_is_bat = false;
                        } else if (s_hot_said == 0 || nh - s_hot_said >= FS_ESC_TEMP_REPEAT_MS) {
                            s_hot_said = nh;
                            char b[64];
                            snprintf(b, sizeof(b), "ESC M%u %.0f C past limit %.0f - warning only",
                                     unsigned(in.esc_temp_motor), in.esc_temp_max, g_params.fs_esc_temp);
                            mav_stream::queueStatusText(MAV_SEVERITY_CRITICAL, b);
                        }
                    }
                } else {
                    s_hot_since = 0;
                    s_hot_said = 0;
                }
                if (in.esc_temp_max < g_params.fs_esc_temp - 2 * FS_ESC_TEMP_WARN_C) s_hot_warned = false;
            } else {
                s_hot_since = 0;
            }
            if (g_params.fs_gcs_enable  > 0 && in.armed && !mav_commands::gcsLinkOk()) {
                fs = true; fs_why = "GCS link lost"; fs_is_bat = false;
            }
            // Only commands owned by the companion depend on its dedicated heartbeat.
            const bool companion_pilot_mode = in.companion_pilot && !in.test_override &&
                (in.mode == FlightMode::MANUAL || in.mode == FlightMode::STABILIZE ||
                 in.mode == FlightMode::ACRO || in.mode == FlightMode::DEPTH_HOLD ||
                 in.mode == FlightMode::POS_HOLD);
            const bool companion_move = in.mode == FlightMode::AUTO && in.companion_move;
            const bool companion_fault = g_params.fs_gcs_enable > 0 && in.armed &&
                (companion_move || companion_pilot_mode) && mav_commands::companionLost();
            // Edge-trigger latch: this branch re-runs every loop while the fault holds,
            // so announce only when the reason changes, and re-arm once it clears.
            // (Comparing pointers is fine — every fs_why is a string literal.)
            static const char* s_fs_last = nullptr;
            if ((fs || companion_fault) && in.armed) {
                StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 22);
                if (lk.ok()) {
                    auto& control = g_state.control;
                    // Admission and the failsafe latch share this lock. A newer
                    // Bondor move or pilot handoff can retire the old owner.
                    if (companion_fault && control.armed && control.mode == in.mode &&
                        mav_commands::companionLost() &&
                        (companion_move ? companionOwnsAutoMove(control) :
                            (control.pilot_source_valid &&
                             mav_commands::companionSource(control.pilot_src_sys, control.pilot_src_comp)))) {
                        fs = true; fs_why = "companion lost"; fs_is_bat = false;
                    }
                    if (fs) {
                        control.mode = FlightMode::SURFACE;
                        control.failsafe_surface = true;
                        control.manoeuvre.finish(MoveOutcome::FAILED, ManoeuvreReason::FAILSAFE);
                        control.autotune_active = false;
                    }
                }
            }
            if (fs && in.armed) {
                s_fs_surface = true;
                in.mode = FlightMode::SURFACE;
                if (at_active) autotune::abort();
                if (mt_active) motor_tune::abort();
                at_active = mt_active = g_mtune_active = false;
                prev_autotune = prev_mtune = false;
                if (fs_why != s_fs_last) {           // was silent: it just started surfacing
                    s_fs_last = fs_why;
                    // 64, not more: queueStatusText copies into a 64-byte queue slot, so a
                    // larger local would imply headroom that does not exist. Worst case here
                    // is 49 chars.
                    char b[64];
                    // Quote the voltage on a battery trip. Without the number a spurious
                    // surface is impossible to diagnose after the fact — you cannot tell a
                    // flat pack from a load sag from a miscalibrated divider.
                    if (fs_is_bat)
                        snprintf(b, sizeof(b), "Failsafe: surfacing (%s %.1f V)", fs_why, bat_v);
                    else
                        snprintf(b, sizeof(b), "Failsafe: surfacing (%s)", fs_why ? fs_why : "?");
                    mav_stream::queueStatusText(MAV_SEVERITY_CRITICAL, b);
                }
            } else if (!fs) {
                s_fs_last = nullptr;
            }
        } else {
            // ALREADY SURFACING. Decide the end state, or there isn't one: a failsafe forces
            // SURFACE without disarming, so a permanent link loss left the vehicle armed and
            // station-keeping at 0 m indefinitely — thrusters live, nobody watching, until
            // the battery ran out. (COMPANION_FEEDBACK.md §4.)
            //
            // Once at the surface and settled, disarm. Gated on a real depth reading: with no
            // Bar30 the ascent is open-loop (DEPTH_LOST_ASCENT) and "am I at the surface?" is
            // unanswerable, so we keep pushing up rather than disarm at an unknown depth and
            // sink. Requires the depth to stay shallow continuously, so a wave slapping the
            // sensor cannot disarm a vehicle that is still 2 m down.
            //
            // s_fs_surface gates the whole thing: a pilot who SELECTS SurfaceMode is not
            // failsafing and must keep their thrusters. Both latches are cleared on leaving
            // SURFACE, so every failsafe surfacing observes its own full hold window.
            if (!s_surface_disarm_pending && in.armed && in.depth_ok &&
                in.depth < FS_SURFACE_DEPTH_M) {
                uint32_t ns = millis();
                if (s_at_surface_since == 0) s_at_surface_since = ns;
                s_surface_disarm_pending = ns - s_at_surface_since >= FS_SURFACE_HOLD_MS;
            } else if (!s_surface_disarm_pending) {
                s_at_surface_since = 0;
            }
            if (s_surface_disarm_pending) {
                // Keep outputs stopped until the shared disarm is committed, even
                // if the mutex was busy or the pressure sample became stale.
                in.armed = false;
                StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 23);
                if (lk.ok()) {
                    g_state.control.armed = false;
                    mav_stream::queueStatusText(MAV_SEVERITY_CRITICAL,
                                                "Failsafe: surfaced - disarmed");
                }
            }
            // Already surfacing, so everything above is skipped and the debounce timer would
            // freeze at an already-expired value — leaving SURFACE with the pack still low
            // would then re-trip on the very next cycle with no fresh window observed. Clear
            // it so any resumed flight mode gets a full FS_BAT_HOLD_MS again.
            s_bat_low_since = 0;
        }

        // --- In-flight IMU health: WARN and degrade, never disarm. ---
        // Pre-arm checks gate the ARM transition (mav_commands::setArmed -> canArm); they
        // must not re-fire mid-dive. Re-running the full canArm() here used to disarm on a
        // transient sensor-mutex miss ("state busy"), on a 150 ms BNO085 reset-recovery
        // window, and even on "calibrating" — which made MOTOR_DETECT impossible, since it
        // sets cal.routine itself. For a submarine, cutting the thrusters mid-water is
        // worse than losing attitude control, so we keep depth and translation and turn
        // the attitude axes OFF (see `imu_bad` below the mixer inputs).
        //
        // "Holding the last attitude" is what this used to claim, and it was false: a frozen
        // angle against a fixed target is a CONSTANT angle error, the outer loop turned it
        // into a constant desired rate, and the rate PID against the zeroed gyro answered
        // with constant P plus an integrator ramping to IMAX — a steady torque for as long
        // as the IMU stayed down, while the GCS was told the vehicle was holding.
        bool armed = in.armed;
        bool imu_bad = false;   // debounced IMU loss, for the demand gate further down
        {
            static bool     s_imu_bad = false;      // debounced state
            static uint32_t s_bad_since = 0;
            uint32_t now_ms = millis();
            // `imu_ever_valid` gate: at POWERON the BNO needs seconds to produce its first
            // attitude, so the 300 ms debounce tripped during normal startup and reported a
            // LOST IMU on every boot -- crying wolf about the one sensor you must be able to
            // trust a warning from. It is not "lost" until it has first been found.
            if (!in.imu_ok && in.imu_ever_valid) {
                if (s_bad_since == 0) s_bad_since = now_ms;
                // 300 ms swallows the BNO085's 150 ms post-reset recovery entirely.
                if (!s_imu_bad && now_ms - s_bad_since > 300) {
                    s_imu_bad = true;
                    // The arm state is REPORTED, not assumed. This string said "STILL ARMED"
                    // unconditionally, so a disarmed bench board announced itself as armed --
                    // exactly the claim an operator acts on, and the one it must never get
                    // wrong. `armed` is right here and was already being read.
                    // <= 50 chars (STATUSTEXT.text); says what the vehicle now DOES.
                    mav_stream::queueStatusText(MAV_SEVERITY_ERROR,
                        armed ? "IMU lost - attitude control off, STILL ARMED"
                              : "IMU lost - attitude control off (disarmed)");
                }
            } else {
                s_bad_since = 0;
                if (s_imu_bad) {
                    s_imu_bad = false;
                    mav_stream::queueStatusText(MAV_SEVERITY_INFO, "IMU recovered");
                }
            }
            // While the attitude is stale the gyro is stale too. Feeding a frozen non-zero
            // rate to the rate PIDs winds their integrators up against an error that can
            // never be corrected, so zero the rates instead of holding them.
            if (s_imu_bad) { in.gx = 0; in.gy = 0; in.gz = 0; }
#ifdef SROT_ICM_CONTROL
            imu_bad = !in.imu_ok;  // feedback gate is immediate and independent of warning debounce
#else
            imu_bad = s_imu_bad;
#endif
        }

        // --- Motor test override takes precedence over the mixer. ---
        bool test_active = armed && in.test_override &&
                           (in.mode == FlightMode::MANUAL || in.mode == FlightMode::STABILIZE ||
                            in.mode == FlightMode::MOTOR_DETECT) &&
                           ((int32_t)(in.test_expire - millis()) > 0);
        if (in.test_override && !test_active) {
            // Motor test keep-alive lapsed (normally: the operator released the button).
            // Clear the override so the motor stops immediately — but do NOT disarm.
            // ArduSub's verify_motor_test() disarms here; we deliberately don't, so one
            // arm session can cover several motors and arming stays the operator's call.
            // Safety is unaffected: the motor is commanded stop on this very cycle, and
            // every other auto-disarm path (arming checks, safety monitor, failsafes) is
            // untouched.
            { StateLock lk(g_state.mtx_thrusters, pdMS_TO_TICKS(2), 24);
              if (lk.ok()) { g_state.thrusters.test_override = false; g_state.thrusters.test_motor = -1; } }
            in.test_override = false;
            mav_stream::queueStatusText(MAV_SEVERITY_INFO, "Motor test ended");
        }

        float dem_fwd = 0.0f, dem_lat = 0.0f;   // stays 0 on the test / tune paths
        mixer::Authority delivered;                   // all of it, until the mixer says less
#ifdef SROT_ICM_CONTROL
        bool outputPublished = false;
#ifdef SROT_ICM_VIBRATION_LOG
        uint8_t limitedAxes = 0;
#endif
#endif
#ifdef SROT_ICM42605
        const uint32_t profilePre = micros();
        uint32_t profileDemand = 0;
#endif
        if (kill_inhibit) {
            for (int i = 0; i < NUM_THRUSTERS; ++i) dshot[i] = DSHOT_DISARMED;
        } else if (test_active) {
            for (int i = 0; i < NUM_THRUSTERS; ++i) dshot[i] = DSHOT_DISARMED;
            if (in.test_motor >= 0 && in.test_motor < NUM_THRUSTERS) {
                // Apply the configured direction (MOT_n_DIRECTION x detected). This used
                // to force +1 "raw stimulus", which meant the Motor Test tab could never
                // show a direction change — the operator flipped the parameter, saw no
                // difference, and concluded the parameter was broken. Motor Test is the
                // tool people use to verify thruster orientation, so it must show what the
                // vehicle will actually do. (MOTOR_TUNE below keeps raw +1: it
                // characterises the motor itself, not the frame.)
                dshot[in.test_motor] = mixer::oneToDshot(in.test_throttle, in.dir[in.test_motor]);
            }
        } else if (mt_active) {
            // MOTOR_TUNE: drive ONE motor's raw throttle (the tuner picks it), rest stopped.
            int am = -1; float mtthr = 0;
            bool running = motor_tune::update(in.rpm, in.rpm_stamp_ms, dt, millis(), am, mtthr);
            for (int i = 0; i < NUM_THRUSTERS; ++i) dshot[i] = DSHOT_DISARMED;
            if (armed && am >= 0 && am < NUM_THRUSTERS) dshot[am] = mixer::dutyToDshot(mtthr);
            StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 25);
            if (lk.ok()) {
                g_state.control.stunt_progress = motor_tune::progress();
                if (!running) { g_state.control.armed = false;         // done → safe, disarmed
                                g_state.control.mode = FlightMode::STABILIZE;
                                const char* failure = motor_tune::failureReason();
                                mav_stream::queueStatusText(failure ? MAV_SEVERITY_WARNING : MAV_SEVERITY_INFO,
                                    failure ? failure : "Disarmed: motor tune finished"); }
            }
        } else {
            float roll, pitch, yaw, thr, fwd, lat;
            fwd = in.sp_forward; lat = in.sp_lateral;

            if (at_active) {
                bool running = autotune::update(in.roll, in.pitch, in.yaw,
                                                in.gx, in.gy, in.gz, in.depth,
                                                in.depth_ok, dt, millis(),
                                                roll, pitch, yaw, thr);
                fwd = 0; lat = 0;   // thr driven by the depth-tune phase
                if (!running) armed = false; // stop this tick even on a control-lock miss
                StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 26);
                if (lk.ok()) {
                    g_state.control.stunt_progress = autotune::progress();  // reuse for ATUNE %
                    if (!running) {
                        g_state.control.autotune_active = false;
                        g_params.atune = 0;   // clear the trigger param
                        const char* failure = autotune::failureReason();
                        mav_stream::queueStatusText(failure ? MAV_SEVERITY_WARNING : MAV_SEVERITY_INFO,
                            failure ? failure : "Disarmed: autotune finished");
                        // Finished (or aborted): DISARM so the sub sits safely.
                        g_state.control.armed = false;
                        if (in.mode == FlightMode::AUTOTUNE) g_state.control.mode = FlightMode::STABILIZE;
                    }
                }
            } else if (in.mode == FlightMode::STUNT) {
                bool running = stunt::update(in.roll, in.pitch, in.gx, in.gy, in.gz, dt,
                                             roll, pitch, yaw);
                fwd = lat = 0;
                thr = running ? in.sp_throttle : 0;
                StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 27);
                if (lk.ok()) {
                    g_state.control.stunt_progress = stunt::progress();
                    auto& ticket = g_state.control.manoeuvre;
                    if (ticket.pending && ticket.seq == in.manoeuvre_seq &&
                        g_state.control.mode == FlightMode::STUNT) {
                        ticket.started = true;
                        ticket.progress = stunt::progress();
                        if (!running) ticket.finish(stunt::outcome(),
                            stunt::outcome() == MoveOutcome::REACHED ? ManoeuvreReason::NONE
                            : stunt::outcome() == MoveOutcome::TIMED_OUT ? ManoeuvreReason::TIMEOUT
                            : ManoeuvreReason::CONTROLLER);
                    }
                    if (!running && g_state.control.mode == FlightMode::STUNT) {
                        if (const char* reason = stunt::failureReason()) {
                            mav_stream::queueStatusText(MAV_SEVERITY_WARNING, reason);
                            g_state.control.mode = in.depth_ok ? FlightMode::DEPTH_HOLD
                                                               : FlightMode::STABILIZE;
                        } else {
                            g_state.control.mode = FlightMode::STABILIZE;
                        }
                    }
                }
            } else if (in.mode == FlightMode::PATTERN) {
                bool running = pattern::update(in.roll, in.pitch, in.yaw, in.gx, in.gy, in.gz,
                                               in.depth, dt, millis(), in.imu_ok && in.depth_ok,
                                               roll, pitch, yaw, thr);
                fwd = lat = 0;
                StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2), 28);
                if (lk.ok()) {
                    g_state.control.pattern_step = pattern::step();
                    auto& ticket = g_state.control.manoeuvre;
                    if (ticket.pending && ticket.seq == in.manoeuvre_seq &&
                        g_state.control.mode == FlightMode::PATTERN) {
                        ticket.started = true;
                        ticket.progress = (float)((int)pattern::step() - 1) / 4;
                        if (!running) ticket.finish(pattern::failureReason() ? MoveOutcome::FAILED : MoveOutcome::REACHED,
                            pattern::failureReason() ? ManoeuvreReason::CONTROLLER : ManoeuvreReason::NONE);
                    }
                    if (!running && g_state.control.mode == FlightMode::PATTERN) {
                        if (const char* reason = pattern::failureReason()) {
                            mav_stream::queueStatusText(MAV_SEVERITY_WARNING, reason);
                            g_state.control.mode = in.depth_ok ? FlightMode::DEPTH_HOLD
                                                               : FlightMode::STABILIZE;
                        } else {
                            g_state.control.mode = FlightMode::STABILIZE;
                        }
                    }
                }
            } else {
#ifdef SROT_ICM42605
                const auto peers = nav_timing::sampleActivity();
                const uint32_t cycles = ESP.getCycleCount();
                const uint32_t demandStart = micros();
#endif
                computeDemands(in, dt, roll, pitch, yaw, thr, fwd, lat);
                // The pusher turns the bow a little for every bit it pushes. Met here, before the yaw loop has to notice; not where the sticks go straight through.
                if (in.mode == FlightMode::STABILIZE || in.mode == FlightMode::DEPTH_HOLD || in.mode == FlightMode::AUTO || in.mode == FlightMode::POS_HOLD)
                    yaw += g_params.xc_fwd2yaw * fwd;
#ifdef SROT_ICM42605
                profileDemand = micros()-demandStart;
                if (in.mode == FlightMode::AUTO) {
                    const uint32_t elapsedCycles = ESP.getCycleCount()-cycles;
                    const auto after = nav_timing::sampleActivity();
                    nav_timing::observe(profileDemand, elapsedCycles, flightCpuMHz, peers, after);
                }
#endif
                // Learn CoB trim only when the pilot sticks are near centre.
                // Never learn while the IMU is lost: the trim is learned from the rate
                // integrators, which are being held at zero below.
                bool learn = fabsf(in.sp_roll) < 0.1f && fabsf(in.sp_pitch) < 0.1f &&
                             fabsf(in.sp_yaw) < 0.1f && fabsf(in.sp_throttle) < 0.1f &&
                             !imu_bad;
                feedforward::applyTrim(roll, pitch, thr, in.mode, learn);
            }

            // IMU lost: attitude control OFF. Every closed-loop attitude path (STABILIZE,
            // DEPTH_HOLD, SURFACE, AUTO, ACRO, STUNT, PATTERN, AUTOTUNE, and the feedforward
            // trim added just above) is acting on a frozen angle and a zeroed gyro, which
            // yields a constant torque, not a hold. Zero the three attitude demands and keep
            // the rate integrators empty, so recovery starts clean instead of releasing a
            // wound-up I-term. reset() also re-arms heading capture, so a recovered IMU
            // (whose yaw may have re-zeroed after a BNO reset) holds where it IS rather than
            // swinging back to a heading from before the loss.
            //
            // Depth and translation are untouched: they do not depend on the IMU, and
            // keeping them is what lets a SURFACE failsafe still surface.
            //
            // MANUAL is exempt — its roll/pitch/yaw are the pilot's sticks passed straight
            // through, not a controller, and a pilot flying by hand is the best attitude
            // control left once the IMU is gone.
            if (imu_bad && in.mode != FlightMode::MANUAL) {
                roll = 0; pitch = 0; yaw = 0;
                attitude::reset();
            }
            dem_fwd = armed ? fwd : 0.0f;   // before FRAME_REVERSE: the companion's frame
            dem_lat = armed ? lat : 0.0f;

            // FRAME_REVERSE: negate every axis demand, right before mixing.
            //
            // Applied HERE, after the controllers and before the mixer, deliberately. The
            // attitude PIDs keep working in the sensor's frame -- so their signs, integrators
            // and the autotune relay all stay consistent -- and only the actuator side is
            // flipped. Negating earlier (at the setpoints) would invert the pilot's stick but
            // NOT the stabilisation loops, which is the half-fix that leaves a vehicle
            // flyable in MANUAL and divergent in STABILIZE.
            const rotation::Vector requestedTorque{roll, pitch, yaw};
            const float requestedHeave = thr;
            if (g_params.frame_reverse > 0.5f) {
                roll = -roll; pitch = -pitch; yaw = -yaw;
                thr  = -thr;  fwd   = -fwd;   lat = -lat;
            }
            // What the allocation delivered goes back to the controllers for the next
            // tick, so an integrator cannot wind against a cut it cannot see (pid.h).
            delivered = mixer::Authority{};
#ifdef SROT_ICM42605
            const uint32_t mixStart = micros();
#endif
            mixer::mix(roll, pitch, yaw, thr, fwd, lat, norm, &delivered);
#ifdef SROT_ICM42605
            if (in.mode == FlightMode::AUTO) nav_timing::section(nav_timing::Mix, micros()-mixStart);
#endif
            if (in.pico_recovery_pending || !in.direction_snapshot_valid) {
                delivered.roll = delivered.pitch = delivered.yaw = delivered.heave = delivered.level = 0.0f;
            }
#if defined(SROT_ICM_CONTROL) && defined(SROT_ICM_VIBRATION_LOG)
            if (delivered.roll < PID::AUTHORITY_CUT) limitedAxes |= 1;
            if (delivered.pitch < PID::AUTHORITY_CUT) limitedAxes |= 2;
            if (delivered.yaw < PID::AUTHORITY_CUT) limitedAxes |= 4;
#endif
            attitude::setAuthority(delivered.roll, delivered.pitch, delivered.yaw, requestedTorque);
            depth::setAuthority(delivered.heave, requestedHeave);
            mixer::noteFlightAuthority(delivered);
            mixer::toDshot(norm, in.dir, armed, dshot);
        }

        s_dem_fwd = dem_fwd;   // already 0 while disarmed (see where it is set)
        s_dem_lat = dem_lat;
#ifdef SROT_FUSED_DISTANCE
        // The board's velocity model, every tick: it learns from the camera while
        // there is one and carries the velocity through a gap (dead_reckoning.h).
        {
            dead_reckoning::Inputs dr;
            dr.now_us = esp_timer_get_time();
            dr.now_ms = millis();
            // What the mixer delivered of it: at the thrust limit the demand is a push
            // nobody made, and the model would learn a weaker thruster from it.
            dr.demand_fwd = dem_fwd * delivered.level;
            dr.demand_lat = dem_lat * delivered.level;
            dr.yaw_rate = in.gz;
#ifdef SROT_ICM_CONTROL
            if (in.imu_ok && in.imu_linear_stamp_ms) {
                const float cp = cosf(in.pitch), sp = sinf(in.pitch), cr = cosf(in.roll), sr = sinf(in.roll), cy = cosf(in.yaw), sy = sinf(in.yaw);
                const float ahead = cp * in.linear_accel.x + sp * (sr * in.linear_accel.y + cr * in.linear_accel.z);
                const float right = cr * in.linear_accel.y - sr * in.linear_accel.z;
                dr.accel_n = cy * ahead - sy * right + in.level_n;
                dr.accel_e = sy * ahead + cy * right + in.level_e;
                dr.yaw = in.yaw;
                dr.frame = in.imu_generation;
            }
#endif
            dr.rpm = in.rpm;
            dr.rpm_stamp_ms = in.rpm_stamp_ms;
            dr.rpm_magnitude = in.rpm_magnitude;
            dr.rpm_magnitude_ms = in.rpm_magnitude_ms;
            dr.direction = in.dir;
            dr.direction_valid = in.direction_snapshot_valid;
            dr.frame_reverse = g_params.frame_reverse > 0.5f;
            dead_reckoning::step(dr, in.companion_velocity);
        }
#endif

        // Disarm dominates every demand producer, including service overrides.
        // Both backends receive an explicit stop; do not rely on the Pico alone
        // to suppress a nonzero throttle tagged with armed=false.
        if (!armed) {
            for (int i = 0; i < NUM_THRUSTERS; ++i) {
                dshot[i] = DSHOT_DISARMED;
                norm[i] = 0.0f;
            }
        }
        // --- Publish thruster demand + loop timestamp. ---
#ifdef SROT_ICM_CONTROL
        previousRateControl = false;
#endif
        {
            StateLock lk(g_state.mtx_thrusters, pdMS_TO_TICKS(2), 29);
            if (lk.ok()) {
                for (int i = 0; i < NUM_THRUSTERS; ++i) {
                    g_state.thrusters.throttle[i] = dshot[i];
                    // Bake the configured motor direction (MOT_n_DIRECTION × auto-detect)
                    // into the published norm, so the Pico closed-loop RPM path — which
                    // derives its signed target from norm — reverses a thruster exactly
                    // like the raw DShot path (toDshot already applies in.dir[]). Setup-time
                    // MOT_n_DIRECTION now takes effect on the Pico backend too.
                    // Publish ZERO while disarmed. The controllers keep running (so they
                    // track attitude and are warm on arm), but their output must not leave
                    // this task: task_dshot_rmt converts norm[] into a target RPM and sends
                    // it to the Pico every cycle regardless of arm state. With a live norm[]
                    // the integrators' wound-up demand was handed straight to the Pico, and
                    // the instant you armed it became real thrust with no pilot input.
                    g_state.thrusters.norm[i]     = (!armed || test_active)
                                                        ? 0.0f
                                                        : (norm[i] * (float)in.dir[i]);
                }
                g_state.thrusters.armed = armed;
                g_state.thrusters.kill_inhibit = kill_inhibit;
                g_state.thrusters.pico_recovery_ack = armed && s_fs_surface &&
                    in.mode == FlightMode::SURFACE && !test_active ? pico_recovery_ack : 0;
                g_state.thrusters.output_stamp_ms = millis();
#ifdef SROT_ICM42605
                nav_timing::published(micros());
#endif
                ++g_state.thrusters.output_seq;
                // No first snapshot, or invalid calibration, cannot authorize
                // output (including armed idle and raw motor-test/tune paths).
                g_state.thrusters.output_valid = in.direction_snapshot_valid;
#ifdef SROT_ICM_CONTROL
                {
                    const int16_t neutral = mixer::dutyToDshot(0.0f);
                    bool quiet = g_state.thrusters.output_valid && !g_state.thrusters.test_override;
                    for (int i = 0; i < NUM_THRUSTERS; ++i)
                        quiet = quiet && (dshot[i] == DSHOT_DISARMED || dshot[i] == neutral);
                    icm_control_sample::publishQuiet(quiet, g_state.thrusters.output_stamp_ms);
                }
                outputPublished = g_state.thrusters.output_valid;
                auto& trace = control_trace::slot;
                if (g_params.ctrl_trace == 1 && outputPublished) {
                    const uint64_t us = esp_timer_get_time();
                    if (trace.due(us)) {
                        const bool gyro = in.imu_ok &&
                            micros() - in.control_gyro_stamp_us < ICM_GYRO_FRESHNESS_US;
                        const bool tracking = armed && !kill_inhibit && !in.pico_recovery_pending &&
                            !test_active && !mt_active;
                        const bool heave = tracking && in.depth_ok && depth::updatedThisTick();
                        const auto& measured = filterRates ? rates : rawRates;
                        const control_trace::Controllers empty{};
                        trace.capture(us, dshot, mixer::activeOutputMask(),
                            tracking && gyro ? attitude::controlTrace() : empty,
                            heave ? depth::target() : NAN, heave ? depth::lastOutput() : NAN,
                            gyro ? measured.x : NAN, gyro ? measured.y : NAN, gyro ? measured.z : NAN,
                            in.imu_ok ? in.roll : NAN, in.imu_ok ? in.pitch : NAN,
                            in.imu_ok ? in.yaw : NAN, in.depth_ok ? in.depth : NAN);
                    }
                } else {
                    trace.stamp = trace.next = 0;
                }
                previousRateControl = armed && in.imu_ok && !test_active && !at_active && !mt_active &&
                    !kill_inhibit && !in.pico_recovery_pending && in.direction_snapshot_valid &&
                    usesSharedFlightRates(in.mode) &&
                    (in.mode != FlightMode::AUTO || movement::type() != movement::Type::STYLE);
#endif
            }
        }
#if defined(SROT_ICM_CONTROL) && defined(SROT_ICM_VIBRATION_LOG)
        if (sd_log::icmHealthy()) {
            static uint32_t lastTrackingMs = 0;
            const uint32_t now = millis();
            if (now-lastTrackingMs >= 10) {
                lastTrackingMs = now;
                sd_log::IcmRecord record{};
                record.stamp_us = esp_timer_get_time();
                record.control.mode = static_cast<uint8_t>(in.mode);
                rotation::Vector target;
                if (armed && outputPublished && !kill_inhibit && !in.pico_recovery_pending &&
                    !test_active && !at_active && !mt_active && in.imu_ok &&
                    micros()-in.control_gyro_stamp_us < ICM_GYRO_FRESHNESS_US &&
                    attitude::trackingTarget(target)) {
                    record.control.tracking = 1;
                    record.control.limited_axes = limitedAxes;
                    record.rates = {{target.x, target.y, target.z}, {in.gx, in.gy, in.gz}};
                }
                sd_log::queueIcmControl(record);
            }
        }
#endif
        {
            StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(1), 30);
            if (lk.ok()) {
                g_state.control.loop_stamp_ms = millis();
#ifdef SROT_ICM_CONTROL
                const bool working = armed && outputPublished && in.imu_ok && !kill_inhibit &&
                    !in.pico_recovery_pending && !test_active && !at_active && !mt_active &&
                    micros()-in.control_gyro_stamp_us < ICM_GYRO_FRESHNESS_US;
                g_state.control.rate_feedback_scale =
                    working ? attitude::rateFeedbackScale() : rotation::Vector{NAN,NAN,NAN};
#endif
            }
        }

        // Publish outside AUTO too, so displacement/cancel is observable. Retain
        // the explicit terminal outcome until it is copied; an active->idle edge
        // can be missed entirely when a lock fails during a short operation.
        {
            bool now_active = (movement::type() != movement::Type::NONE);
            bool handoff = false;
            {
                StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(1), 31);
                if (lk.ok()) {
                    auto& control = g_state.control;
                    control.mv_active   = now_active;
                    control.mv_running_seq = now_active ? prev_mv_seq : 0;
                    control.mv_state    = movement::phase();
                    control.mv_progress = movement::progress();
                    const MoveOutcome outcome = movement::outcome();
                    if (!now_active && prev_mv_seq != 0 && outcome != MoveOutcome::NONE) {
                        // Publish every terminal outcome. Only the first publication for
                        // the current move may hand back pilot control. Check the live
                        // state under the lock so new commands and safety overrides win.
                        handoff = control.mv_done_seq != prev_mv_seq && control.mv_seq == prev_mv_seq &&
                                  outcome != MoveOutcome::CANCELLED && armed && control.armed &&
                                  in.mode == FlightMode::AUTO && control.mode == FlightMode::AUTO;
                        control.mv_done_seq = prev_mv_seq;
                        control.mv_done_outcome = outcome;
                        if (handoff) {
                            // POS_HOLD's own entry check runs on the next tick and falls
                            // to DEPTH_HOLD, with the reason, if flow is gone.
                            control.mode = !in.depth_ok ? FlightMode::STABILIZE
                                : control.mv_return_pos_hold ? FlightMode::POS_HOLD
                                : FlightMode::DEPTH_HOLD;
                            // Only an input received after the handoff can take over.
                            control.sp_stamp_ms = 0;
                            control.pilot_source_valid = false;
                            control.pilot_resume_after_ms = millis();
                            control.pilot_resume_pending = true;
                            preserve_auto_hold_seq = in.depth_ok ? prev_mv_seq : 0;
                        }
                    }
                }
            }
            if (handoff) {
                mav_stream::queueStatusText(MAV_SEVERITY_INFO, in.depth_ok
                    ? "AUTO move ended - DEPTH_HOLD"
                    : "AUTO move ended - STABILIZE (no depth)");
            }
        }

#ifdef SROT_ICM42605
        nav_timing::profile(profileRead-profileStart, profilePre-profileRead, profileDemand,
                            micros()-profilePre-profileDemand);
#endif
#ifdef SROT_ICM42605
        const auto release = flight_schedule::wait(last, period);
        nav_timing::tick(nav_timing::Control, release.late, release.skipped);
#else
        vTaskDelayUntil(&last, period);
#endif
    }
}
