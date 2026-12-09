// =============================================================================
//  control/pattern — implementation
// =============================================================================

#include "control/pattern.h"
#include "control/attitude_control.h"
#include "control/depth_control.h"
#include "comms/params.h"

namespace pattern {

static const float DEG2RAD = 0.01745329f;
#ifndef SROT_ICM_CONTROL
static const float RAD2DEG = 57.2957795f;
#endif

static PatternStep s_step = PatternStep::IDLE;
static float       s_entry_depth = 0, s_entry_yaw = 0, s_headroom = 0;
#ifdef SROT_ICM_CONTROL
static attitude::AxisTurn s_turn;
#else
static float s_turn_done_deg = 0;
#endif
static uint32_t    s_step_start = 0;
static const char* s_failure = nullptr;

// Shortest signed angular error a→b (rad), wrapped to [−π, π]. Guards NaN.
static float yawError(float target, float meas) {
    float e = target - meas;
    if (!isfinite(e)) return 0.0f;
    return remainderf(e, 2.0f * static_cast<float>(M_PI));
}

// Level roll/pitch + hold a target heading; returns torques.
static void holdAttitude(float target_yaw, float meas_roll, float meas_pitch, float meas_yaw,
                         float gx, float gy, float gz, float dt,
                         float& r, float& p, float& y) {
#ifdef SROT_ICM_CONTROL
    attitude::holdYaw(target_yaw);
    attitude::stabilize(0,0,0,meas_roll,meas_pitch,meas_yaw,gx,gy,gz,dt,r,p,y);
#else
    float roll_rate  = (0 - meas_roll)  * g_params.ang_rll_p;
    float pitch_rate = (0 - meas_pitch) * g_params.ang_pit_p;
    float yaw_rate   = yawError(target_yaw, meas_yaw) * g_params.ang_yaw_p;
    r = attitude::rateAxis(0, roll_rate, gx, dt);
    p = attitude::rateAxis(1, pitch_rate, gy, dt);
    y = attitude::rateAxis(2, yaw_rate, gz, dt);
#endif
}

void start(float headroom_m, float entry_depth, float entry_yaw) {
    s_step = PatternStep::TURN_360;
    s_entry_depth = entry_depth;
    s_entry_yaw = entry_yaw;
    s_headroom = headroom_m;
#ifdef SROT_ICM_CONTROL
    s_turn.start(attitude::AxisTurn::Axis::Yaw, 360.f*DEG2RAD, g_params.stunt_rate*DEG2RAD);
#else
    s_turn_done_deg = 0;
#endif
    s_step_start = millis();
    s_failure = nullptr;
    attitude::reset();
    depth::reset(entry_depth);
}

PatternStep step() { return s_step; }
const char* failureReason() { return s_failure; }

void abort() {
    s_step = PatternStep::IDLE;
    s_failure = nullptr;
#ifdef SROT_ICM_CONTROL
    s_turn = {};
#else
    s_turn_done_deg = 0;
#endif
}

// Per-step wall-clock ceiling. TURN_360/HEADROOM/RETURN advanced ONLY on their goal
// condition being met (turn accumulated, depth converged, heading converged), so any
// condition that never converges — a current holding the vehicle off depth, a stuck
// sensor, or simply a headroom it cannot reach — wedged the step forever, driving full
// authority the whole time. The limit also covers a step that fails to converge
// while attitude, rate and depth stay within the safety monitor's limits.
static const uint32_t STEP_TIMEOUT_MS = 30000;

bool update(float meas_roll, float meas_pitch, float meas_yaw,
            float gx, float gy, float gz, float meas_depth,
            float dt, uint32_t now, bool sensors_fresh,
            float& out_roll, float& out_pitch, float& out_yaw, float& out_thr) {
    auto fail = [&](const char* reason) {
        s_failure = reason;
        s_step = PatternStep::FAILED;
        out_roll = out_pitch = out_yaw = out_thr = 0;
        return false;
    };
    if (s_step >= PatternStep::TURN_360 && s_step <= PatternStep::RETURN) {
        if (!sensors_fresh || !isfinite(meas_yaw))
            return fail("Pattern stopped: sensor data lost");
        if (now - s_step_start >= STEP_TIMEOUT_MS) {
            if (s_step == PatternStep::TURN_360) return fail("Pattern stopped: turn timeout");
            if (s_step == PatternStep::HEADROOM) return fail("Pattern stopped: depth timeout");
            return fail("Pattern stopped: return timeout");
        }
    }
    float tgt;
    switch (s_step) {
        case PatternStep::TURN_360: {
            // Spin yaw at STUNT_RATE, level roll/pitch, hold current depth.
#ifdef SROT_ICM_CONTROL
            const auto result = s_turn.update({gx,gy,gz},dt,out_roll,out_pitch,out_yaw);
            if (result == attitude::AxisTurn::Result::SENSOR_LOST)
                return fail("Pattern stopped: turn input invalid");
            const bool turned = result == attitude::AxisTurn::Result::REACHED;
#else
            float spin = g_params.stunt_rate * DEG2RAD;
            out_roll  = attitude::rateAxis(0, (0 - meas_roll)  * g_params.ang_rll_p, gx, dt);
            out_pitch = attitude::rateAxis(1, (0 - meas_pitch) * g_params.ang_pit_p, gy, dt);
            out_yaw   = attitude::rateAxis(2, spin, gz, dt);
            s_turn_done_deg += (spin < 0.0f ? -gz : gz) * dt * RAD2DEG;
            const bool turned = s_turn_done_deg >= 360.0f;
#endif
            depth::setTarget(s_entry_depth);
            out_thr = depth::update(0, meas_depth, dt, tgt);
            if (turned) {
                s_step = PatternStep::HEADROOM; s_step_start = now;
            }
            return true;
        }
        case PatternStep::HEADROOM: {
            depth::setTarget(s_entry_depth + s_headroom);
            holdAttitude(s_entry_yaw, meas_roll, meas_pitch, meas_yaw, gx, gy, gz, dt,
                         out_roll, out_pitch, out_yaw);
            out_thr = depth::update(0, meas_depth, dt, tgt);
            if (fabsf(meas_depth - (s_entry_depth + s_headroom)) < 0.1f) {
                s_step = PatternStep::TASK; s_step_start = now;
            }
            return true;
        }
        case PatternStep::TASK: {
            // Placeholder target task: hold pose+depth for 3 s.
            depth::setTarget(s_entry_depth + s_headroom);
            holdAttitude(s_entry_yaw, meas_roll, meas_pitch, meas_yaw, gx, gy, gz, dt,
                         out_roll, out_pitch, out_yaw);
            out_thr = depth::update(0, meas_depth, dt, tgt);
            if (now - s_step_start >= 3000) { s_step = PatternStep::RETURN; s_step_start = now; }
            return true;
        }
        case PatternStep::RETURN: {
            depth::setTarget(s_entry_depth);
            holdAttitude(s_entry_yaw, meas_roll, meas_pitch, meas_yaw, gx, gy, gz, dt,
                         out_roll, out_pitch, out_yaw);
            out_thr = depth::update(0, meas_depth, dt, tgt);
            bool depth_ok = fabsf(meas_depth - s_entry_depth) < 0.1f;
            bool yaw_ok = fabsf(yawError(s_entry_yaw, meas_yaw)) < 0.05f;
            if (depth_ok && yaw_ok) {
                s_step = PatternStep::DONE;
            }
            return true;
        }
        case PatternStep::DONE:
        case PatternStep::FAILED:
        default:
            out_roll = out_pitch = out_yaw = out_thr = 0;
            return false;
    }
}

}  // namespace pattern
