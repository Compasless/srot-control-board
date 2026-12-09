// =============================================================================
//  control/stunt — implementation
// =============================================================================

#include "control/stunt.h"
#include "control/attitude_control.h"
#include "comms/params.h"

namespace stunt {

static const float DEG2RAD = 0.01745329f;
static const float RAD2DEG = 57.2957795f;

static StuntAxis s_axis = StuntAxis::NONE;
static float     s_target_deg = 0;
static float     s_done_deg = 0;
static float     s_rate_dps = 0;
static uint32_t  s_start_ms = 0, s_deadline_ms = 0;
static MoveOutcome s_outcome = MoveOutcome::NONE;
static const char* s_failure = nullptr;
#ifdef SROT_ICM_CONTROL
static attitude::AxisTurn s_turn;
#endif

void start(StuntAxis axis, float target_deg, float rate_dps) {
    s_axis = axis;
    s_target_deg = target_deg;
    s_done_deg = 0;
    s_rate_dps = rate_dps;
    s_start_ms = millis();
    s_outcome = MoveOutcome::NONE;
    s_failure = nullptr;
    if ((axis != StuntAxis::ROLL && axis != StuntAxis::PITCH && axis != StuntAxis::YAW) ||
        !isfinite(target_deg) || target_deg <= 0 || !isfinite(rate_dps) || rate_dps == 0) {
        s_axis = StuntAxis::NONE;
        s_outcome = MoveOutcome::FAILED;
        s_failure = "Stunt stopped: invalid request";
        return;
    }
#ifdef SROT_ICM_CONTROL
    const auto turnAxis = axis == StuntAxis::ROLL ? attitude::AxisTurn::Axis::Roll
                        : axis == StuntAxis::PITCH ? attitude::AxisTurn::Axis::Pitch
                                                 : attitude::AxisTurn::Axis::Yaw;
    s_rate_dps = constrain(rate_dps, -attitude::MAX_ACRO_RATE*RAD2DEG, attitude::MAX_ACRO_RATE*RAD2DEG);
    s_turn.start(turnAxis, target_deg*DEG2RAD, s_rate_dps*DEG2RAD);
#endif
    // Allow twice the commanded rotation time plus settling, within the move ceiling.
    s_deadline_ms = (uint32_t)fminf(SROT_MOVE_MAX_DURATION_S * 1000.0f,
                                   5000.0f + 2000.0f * target_deg / fabsf(s_rate_dps));
    attitude::reset();
}

void abort() {
    if (s_axis != StuntAxis::NONE) s_outcome = MoveOutcome::CANCELLED;
    s_axis = StuntAxis::NONE; s_done_deg = 0; s_target_deg = 0;
    s_failure = nullptr;
#ifdef SROT_ICM_CONTROL
    s_turn = {};
#endif
}

bool update(float meas_roll, float meas_pitch,
            float gx, float gy, float gz, float dt,
            float& out_roll, float& out_pitch, float& out_yaw) {
    out_roll = out_pitch = out_yaw = 0;
    if (s_axis == StuntAxis::NONE) return false;
    if (!isfinite(meas_roll) || !isfinite(meas_pitch) || !isfinite(gx) ||
        !isfinite(gy) || !isfinite(gz) || !isfinite(dt) || dt <= 0) {
        s_axis = StuntAxis::NONE;
        s_outcome = MoveOutcome::FAILED;
        s_failure = "Stunt stopped: invalid sensor input";
        return false;
    }
    if (millis() - s_start_ms >= s_deadline_ms) {
        s_axis = StuntAxis::NONE;
        s_outcome = MoveOutcome::TIMED_OUT;
        s_failure = "Stunt stopped: rotation timeout";
        return false;
    }

#ifdef SROT_ICM_CONTROL
    const auto result = s_turn.update({gx,gy,gz},dt,out_roll,out_pitch,out_yaw);
    s_done_deg = s_turn.travelled()*RAD2DEG;
    if (result == attitude::AxisTurn::Result::RUNNING) return true;
    s_axis = StuntAxis::NONE;
    if (result == attitude::AxisTurn::Result::REACHED) {
        s_done_deg = s_target_deg;
        s_outcome = MoveOutcome::REACHED;
    } else {
        s_outcome = MoveOutcome::FAILED;
        s_failure = "Stunt stopped: gyro sample gap";
    }
    return false;
#else
    // Reverse motion must undo progress so oscillation cannot complete a spin.
    const float axis_rate = s_axis == StuntAxis::ROLL ? gx
                          : s_axis == StuntAxis::PITCH ? gy : gz;
    s_done_deg += (s_rate_dps < 0 ? -axis_rate : axis_rate) * dt * RAD2DEG;
    if (s_done_deg >= s_target_deg) {
        s_axis = StuntAxis::NONE;
        s_outcome = MoveOutcome::REACHED;
        return false;
    }

    const float spin = s_rate_dps * DEG2RAD;
    // Pitch revolutions cross the Euler roll discontinuity. Damp passive body
    // rates throughout that manoeuvre so the coordinate flip cannot command roll.
    const float roll_rate = s_axis == StuntAxis::ROLL ? spin
                          : s_axis == StuntAxis::PITCH ? 0 : -meas_roll * g_params.ang_rll_p;
    const float pitch_rate = s_axis == StuntAxis::PITCH ? spin : -meas_pitch * g_params.ang_pit_p;
    const float yaw_rate = s_axis == StuntAxis::YAW ? spin : 0;
    out_roll = attitude::rateAxis(0, roll_rate, gx, dt);
    out_pitch = attitude::rateAxis(1, pitch_rate, gy, dt);
    out_yaw = attitude::rateAxis(2, yaw_rate, gz, dt);
    return true;
#endif
}

MoveOutcome outcome() { return s_outcome; }
const char* failureReason() { return s_failure; }

float progress() {
    return (s_target_deg > 0) ? constrain(s_done_deg / s_target_deg, 0.0f, 1.0f) : 1.0f;
}

}  // namespace stunt
