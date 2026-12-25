// =============================================================================
//  control/mixer — implementation
// =============================================================================

#include "control/flight_iram.h"
#include "control/mixer.h"
#include "control/reversal_gate.h"
#include "control/thrust_curve.h"
#include "comms/params.h"
#include "control/thrust_trim.h"   // slow RPM-based thrust normalisation gain
#if SROT_ENABLE_GEOMETRIC_FRAMES
#include "control/allocator.h"     // geometric allocation (FRAME_CLASS != 0)
#include "comms/mav_stream.h"      // queueStatusText: say which frame was selected
#include "comms/mavlink_bridge.h"  // MAV_SEVERITY_*
#endif

namespace mixer {

// Columns: roll, pitch, yaw, throttle, forward, lateral.
// Rows = motors 1..8 (SUB_FRAME_VECTORED_6DOF).
static const float M[NUM_THRUSTERS][6] = {
    //  roll  pitch  yaw   thr   fwd   lat
    {  0,    0,     1,    0,   -1,    1 },  // 1 FR horiz
    {  0,    0,    -1,    0,   -1,   -1 },  // 2 FL horiz
    {  0,    0,    -1,    0,    1,    1 },  // 3 RR horiz
    {  0,    0,     1,    0,    1,   -1 },  // 4 RL horiz
    {  1,   -1,     0,   -1,    0,    0 },  // 5 FR vert
    { -1,   -1,     0,   -1,    0,    0 },  // 6 FL vert
    {  1,    1,     0,   -1,    0,    0 },  // 7 RR vert
    { -1,    1,     0,   -1,    0,    0 },  // 8 RL vert
};

// The matrix above is BLOCK-DIAGONAL, and the saturation handling has to respect that:
//   motors 1-4 (horizontal) are non-zero only in yaw / forward / lateral
//   motors 5-8 (vertical)   are non-zero only in roll / pitch / throttle
// The two groups share no axis and no thruster, so they saturate independently.
static const int N_HORIZ = 4;   // motors 0..3; the rest are the vertical group

#if SROT_ENABLE_GEOMETRIC_FRAMES
// Which allocation is live. Latched by selectFrame() at boot rather than read from g_params every cycle: the allocator has to have been
// BUILT for the class, and a param that changed between the build and the mix would
// route demands through a matrix for a different hull for one cycle.
static int s_frame_class = 0;

void selectFrame(int frame_class) {
    if (frame_class == frames::CLASS_LEGACY_VECTORED8) {
        s_frame_class = 0;
        return;
    }
    if (allocator::begin(frame_class)) {
        s_frame_class = frame_class;
        // Name the unactuated axes here, at boot, where an operator can still act on it.
        // A hull that cannot roll must not be discovered by a roll command failing in water.
        char b[64];
        const unsigned un = allocator::unactuatedMask();
        if (un) {
            int first = -1;
            for (int i = 0; i < allocator::AX_COUNT; ++i) if (un & (1u << i)) { first = i; break; }
            snprintf(b, sizeof(b), "Frame: %s, %s UNACTUATED",
                     allocator::frameName(), allocator::AXIS_NAME[first]);
        } else {
            snprintf(b, sizeof(b), "Frame: %s, 6 DOF", allocator::frameName());
        }
        mav_stream::queueStatusText(MAV_SEVERITY_INFO, b);

        // Caution: ONE MESSAGE, NOT THREE. queueStatusText holds QCAP = 4 slots and
        // nothing drains them until Task_MAVLink starts, so this runs with the
        // queue cold and params::init() may already have used one. Three lines
        // here could silently drop the third. The per-axis AUTHORITY -- the
        // number this allocation turns on -- goes out from mav_stream's repeated
        // configBanner() instead, which is also the only way a GCS that connects
        // after boot ever sees it.
        return;
    }
    // WARNING: FALL BACK LOUDLY. A geometry that will not solve is a configuration error, and
    // the safe thing is the matrix that has flown -- but silently flying a different
    // allocation than the operator asked for is how a mixer for the wrong hull survives.
    s_frame_class = 0;
    char b[64];
    snprintf(b, sizeof(b), "FRAME_CLASS %d REFUSED - using legacy matrix", frame_class);
    mav_stream::queueStatusText(MAV_SEVERITY_ERROR, b);
}

// The allocation actually in force. Distinct from the FRAME_CLASS *param*, which
// is what was ASKED for -- selectFrame() falls back to 0 on a geometry that will
// not solve, and a host that reads the param instead of this would believe the
// wrong allocation. mav_stream's CFG line reports this one.
int activeFrameClass() { return s_frame_class; }
#else
void selectFrame(int) {}
int activeFrameClass() { return 0; }
#endif

uint8_t activeOutputMask() {
#if SROT_ENABLE_GEOMETRIC_FRAMES
    if (const frames::Frame* frame = frames::get(activeFrameClass()))
        return static_cast<uint8_t>((1u << frame->n) - 1u);
#endif
    return 0xff;
}

void previewVertical(const float out[NUM_THRUSTERS], VerticalPreview& result) {
    result = {};
#if SROT_ENABLE_GEOMETRIC_FRAMES
    if (const frames::Frame* frame = frames::get(activeFrameClass())) {
        for (int i = 0; i < frame->n; ++i) {
            const float z = frame->t[i].axis[2];
            if (fabsf(z) < 1e-6f) continue;
            if (result.count == 0) result.first = out[i];
            const float up = out[i] * z;
            result.up_sum += up;
            if (up > 0.0f) ++result.sign_agree;
            ++result.count;
        }
        return;
    }
#endif
    result.first = out[4];
    for (int i = 4; i < NUM_THRUSTERS; ++i) {
        result.up_sum -= out[i];
        if (out[i] < 0.0f) ++result.sign_agree;
        ++result.count;
    }
}

// The largest thrust fraction one thruster can make on this pack. Compensation divides
// the duty by the pack fraction, so above this the duty would pass 1 and be clipped
// per thruster, which bends the wrench and tells nobody. Allocation stops here instead.
static constexpr float KEEP_TURN_MOST = 0.25f;      // of a thruster: past this a demand big enough to cross zero crosses it fast
static float packLimit() {
    return thrust_curve::reachable(g_params.mot_thst_expo, batteryScale());
}

SROT_FLIGHT_IRAM void mix(float roll, float pitch, float yaw,
         float throttle, float forward, float lateral,
         float out[NUM_THRUSTERS], Authority* delivered) {
    const float limit = packLimit();
#if SROT_ENABLE_GEOMETRIC_FRAMES
    if (s_frame_class != 0) {
        // Geometric allocation. The six demands arrive in the same -1..1 form and the
        // same order the legacy path uses; the allocator's own axis order is different
        // (it is grouped force-then-moment, which is what a wrench is), so the mapping
        // is written out rather than relying on the two enums happening to agree.
        float d[allocator::AX_COUNT];
        d[allocator::AX_SWAY]  = lateral;
        d[allocator::AX_SURGE] = forward;
        d[allocator::AX_HEAVE] = throttle;
        d[allocator::AX_PITCH] = pitch;
        d[allocator::AX_ROLL]  = roll;
        d[allocator::AX_YAW]   = yaw * frames::get(s_frame_class)->yaw_sign;
        float u[ALLOC_MAX_THRUSTERS];
        const int prio = (g_params.alloc_prio >= 0.5f) ? allocator::PRIO_ATTITUDE
                                                       : allocator::PRIO_UNIFORM;
        const allocator::Result res = allocator::allocate(d, prio, u);
        // Not with every demand at rest: an armed vehicle nobody asks anything of stays still.
        float asked = 0.0f;
        for (int i = 0; i < allocator::AX_COUNT; ++i) asked = max(asked, fabsf(d[i]));
        if (res.ok && asked > 0.005f) allocator::keepTurning(u, g_params.mot_keep_turn, KEEP_TURN_MOST);
        float peak = 0.0f;
        for (int m = 0; m < NUM_THRUSTERS; ++m) {
            out[m] = (m < allocator::thrusterCount()) ? u[m] : 0.0f;
            peak = max(peak, fabsf(out[m]));
        }
        // The allocator works to a limit of 1. On a low pack the whole wrench is
        // scaled once more, so its direction survives.
        const float pack = (peak > limit) ? limit / peak : 1.0f;
        if (pack < 1.0f)
            for (int m = 0; m < NUM_THRUSTERS; ++m) out[m] *= pack;
        if (delivered) {
            // The allocator scales attitude and translation as two groups.
            const unsigned unavailable = allocator::unactuatedMask() | res.refused_mask;
            const float att = (res.ok ? res.scale_attitude    : 0.0f) * pack;
            const float tra = (res.ok ? res.scale_translation : 0.0f) * pack;
            delivered->roll  = (unavailable & (1u << allocator::AX_ROLL))  ? 0.0f : att;
            delivered->pitch = (unavailable & (1u << allocator::AX_PITCH)) ? 0.0f : att;
            delivered->yaw   = (unavailable & (1u << allocator::AX_YAW))   ? 0.0f : att;
            delivered->heave = (unavailable & (1u << allocator::AX_HEAVE)) ? 0.0f : tra;
            delivered->level = tra;
        }
        return;
    }
#endif
    const float demand[6] = { roll, pitch, yaw, throttle, forward, lateral };
    float maxabs[2] = { limit, limit };
    for (int m = 0; m < NUM_THRUSTERS; ++m) {
        float v = 0;
        for (int c = 0; c < 6; ++c) v += M[m][c] * demand[c];
        out[m] = v;
        float a = fabsf(v);
        int g = (m < N_HORIZ) ? 0 : 1;
        if (a > maxabs[g]) maxabs[g] = a;
    }
    // Uniform scale-down WITHIN each group keeps that group's relative mix intact when it
    // saturates, without touching the other one.
    //
    // This used to compute ONE maxabs across all eight thrusters, which coupled two
    // mechanically independent groups: a saturating FORWARD command (horizontal motors)
    // scaled down ROLL and PITCH (vertical motors) even though those were nowhere near
    // their limits. Worked example: forward = 1.0 with yaw = 0.5 drives motor 2 to -1.5,
    // giving a global scale of 0.667 — so a hard forward burst silently cost a third of the
    // vehicle's roll/pitch authority, in the manoeuvre where you want it most.
    for (int m = 0; m < NUM_THRUSTERS; ++m) {
        int g = (m < N_HORIZ) ? 0 : 1;
        if (maxabs[g] > limit) out[m] *= limit / maxabs[g];
    }
    if (delivered) {
        // Group 0 carries yaw (with surge and sway); group 1 carries roll, pitch, heave.
        delivered->yaw   = delivered->level = limit / maxabs[0];
        delivered->roll  = delivered->pitch = delivered->heave = limit / maxabs[1];
    }
}

// Written by the flight loop, taken by the telemetry task. Two floats, each read and
// written whole on this CPU; a sample lost to the reset race costs one diagnostic point.
static volatile float s_worst_yaw = 1.0f, s_worst_vertical = 1.0f;

void noteFlightAuthority(const Authority& a) {
    const float v = min(a.roll, min(a.pitch, a.heave));
    if (a.yaw < s_worst_yaw)      s_worst_yaw = a.yaw;
    if (v     < s_worst_vertical) s_worst_vertical = v;
}

void takeWorstAuthority(float& yaw, float& vertical) {
    yaw = s_worst_yaw;           s_worst_yaw = 1.0f;
    vertical = s_worst_vertical; s_worst_vertical = 1.0f;
}

// --- thruster-battery voltage feedforward ------------------------------------
// Slowly-filtered normalised pack voltage (v = V/V_max), or 0 when unavailable.
// Filtered at ~0.5 Hz like ArduPilot: the raw value arrives at <=2 Hz, unfiltered and
// ~9 mV-quantised, and must not pass sag transients straight into the motor demand.
static float s_v_norm = 0.0f;

SROT_FLIGHT_IRAM void setBatteryVoltage(float volts, float dt_s, bool hold) {
    float vmax = g_params.mot_bat_v_max;
    if (!isfinite(vmax) || !isfinite(g_params.mot_bat_v_min) || vmax < 1.0f) {
        s_v_norm = 0.0f;
        return;
    }
    if (!isfinite(volts) || volts < 1.0f) {
        // No source. A pack does not change in the time a radio link drops out, so
        // while armed the last filtered value stands: letting go of it would step
        // every thruster by 1/v in one tick, mid-move. Disarmed, forget it, because
        // that is when a pack is swapped.
        if (!hold) s_v_norm = 0.0f;
        return;
    }
    float vmin = constrain(g_params.mot_bat_v_min, 1.0f, vmax);
    float v = constrain(volts, vmin, vmax) / vmax;
    // 0.5 Hz single-pole LPF.
    float a = constrain(dt_s / (dt_s + (1.0f / (2.0f * (float)M_PI * 0.5f))), 0.0f, 1.0f);
    s_v_norm = (s_v_norm <= 0.0f) ? v : s_v_norm + a * (v - s_v_norm);
}

float batteryScale() {
    return (s_v_norm > 0.05f) ? s_v_norm : 0.0f;   // 0 = no compensation
}

SROT_FLIGHT_IRAM int16_t oneToDshot(float norm, int8_t dir) {
    // 3D/bidirectional DShot bands: 1049..2047 forward, 48..1047 reverse, 1048 = the
    // neutral gap = zero thrust while the ESC stays armed. (The reverse band already
    // assumes 3D-configured ESCs.)
    const int16_t NEUTRAL_3D = 1048;

    float n = constrain(norm * (float)dir, -1.0f, 1.0f);
    float t = fabsf(n);

    // Truly-centred stick → armed idle. MOT_SPIN_ARM = 0 (default) means STOPPED
    // (neutral), not min-forward — otherwise every thruster creeps on arm.
    if (t < 0.005f) {
        float arm = constrain(g_params.mot_spin_arm, 0.0f, 1.0f);
        if (arm <= 0.0f) return NEUTRAL_3D;              // stopped
        return (int16_t)(1049.0f + arm * (2047.0f - 1049.0f));   // idle forward
    }

    // Linearize the thrust demand, then lift it into [SPIN_MIN, 1] so the smallest
    // command crosses the prop deadband instead of doing nothing then lurching.
    // Throttle commands volts, not thrust, so the duty is divided by the pack's
    // fraction of full: the motor sees the same voltage, and makes the same thrust,
    // as the pack drains (thrust_curve.h). With no usable pack voltage batteryScale()
    // is 0 and the curve alone decides.
    const float spin_min = constrain(g_params.mot_spin_min, 0.0f, 0.9f);
    const float thr = thrust_curve::dutyFor(t, g_params.mot_thst_expo, batteryScale());
    const float shaped = constrain(spin_min + (1.0f - spin_min) * thr, 0.0f, 1.0f);
    return dutyToDshot(n >= 0.0f ? shaped : -shaped);
}

SROT_FLIGHT_IRAM int16_t dutyToDshot(float duty) {
    if (!isfinite(duty) || duty == 0.0f) return 1048;
    duty = constrain(duty, -1.0f, 1.0f);
    const float shaped = fabsf(duty);

    // BOTH DShot 3D bands run low->high WITHIN themselves: forward 1049 (min) .. 2047
    // (max), reverse 48 (min) .. 1047 (max). The reverse band is NOT mirrored around the
    // 1048 neutral gap. Mapping it backwards (1047 - shaped*999) makes the smallest
    // reverse demand ~90% reverse and full demand a dead stop, which reads as a violent
    // judder that never spins up. Keep both branches in the same "band-min + magnitude"
    // shape so they can't drift apart again.
    if (duty >= 0.0f) {
        return (int16_t)(1049.0f + shaped * (2047.0f - 1049.0f));   // forward: 1049..2047
    } else {
        return (int16_t)(48.0f + shaped * (1047.0f - 48.0f));       // reverse: 48..1047
    }
}

void motorAngular(int m, float& roll, float& pitch, float& yaw) {
    if (m < 0 || m >= NUM_THRUSTERS) { roll = pitch = yaw = 0; return; }
#if SROT_ENABLE_GEOMETRIC_FRAMES
    if (s_frame_class != 0) {
        // Read the expected angular response off the GEOMETRY, not off a literal
        // column. On a frame whose moment arms differ by 5.7x this also gives
        // MOTOR_DETECT a correctly-WEIGHTED direction to project onto, instead of
        // three equal +-1s that made |roll| == |pitch| for every vertical thruster.
        float w[allocator::AX_COUNT];
        allocator::thrusterWrench(m, w);
        roll  = w[allocator::AX_ROLL];
        pitch = w[allocator::AX_PITCH];
        yaw   = w[allocator::AX_YAW] * frames::get(s_frame_class)->yaw_sign;
        return;
    }
#endif
    roll = M[m][0]; pitch = M[m][1]; yaw = M[m][2];
}

static int8_t s_rev_side[NUM_THRUSTERS] = {};

SROT_FLIGHT_IRAM void toDshot(const float norm[NUM_THRUSTERS], const int8_t dir[NUM_THRUSTERS],
             bool armed, int16_t dshot[NUM_THRUSTERS]) {
    for (int m = 0; m < NUM_THRUSTERS; ++m) {
        if (!armed || !(activeOutputMask() & (1u << m))) {
            dshot[m] = DSHOT_DISARMED;
            s_rev_side[m] = 0;
        } else {
            // Apply the slow per-thruster thrust normalisation. This is a bounded,
            // multi-second-time-constant GAIN learned from measured RPM — it makes a
            // given command produce the same thrust as the pack drains, without putting
            // RPM anywhere near the attitude loop. Returns exactly 1.0 when disabled.
            float n = norm[m] * thrust_trim::gain(m, norm[m] * (float)dir[m]);
            n = reversal_gate::apply(constrain(n, -1.0f, 1.0f), s_rev_side[m], g_params.mot_rev_hyst);
            dshot[m] = oneToDshot(n, dir[m]);
        }
    }
}

}  // namespace mixer
