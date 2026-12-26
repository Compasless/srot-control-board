#ifdef SROT_FUSED_DISTANCE
#include "control/dead_reckoning.h"
#include "control/frames.h"
#include "control/mixer.h"
#include "control/velocity_model.h"
#include "control/inertial_way.h"
#include "comms/params.h"
#include "config.h"
#include <math.h>
#include <new>
#include <freertos/FreeRTOS.h>

namespace dead_reckoning {

// Thrust grows with rpm|rpm|; this scales the input to order one at cruise.
static constexpr float RPM_REF = 3000.0f;
// ESC telemetry older than this is not a propeller speed now.
static constexpr uint32_t RPM_FRESH_MS = 50;
// A motor measured slower than this pushes nothing (a quarter of a percent of the push at cruise), whichever way it turns.
// A motor that stands has no direction, and one such on an axis left the learnt model unused: in the simulated pool it was
// trusted in 0 of 6 runs at the moment the camera went, though it had learnt the hull within a minute (2026-12-26).
static constexpr uint16_t STILL_RPM = 150;

static velocity_model::Model s_model;
static bool s_started = false;
static inertial_way::Way* s_way = nullptr;         // on the heap: the board's fixed memory has a kilobyte left
static uint32_t s_frame = 0;
static uint64_t s_last_capture_us = 0;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static Published s_published;
static bool s_have = false;

static bool rpmInputs(const Inputs& in, float& u_fwd, float& u_right) {
    u_fwd = u_right = 0.0f;
    if (!in.rpm || !in.rpm_stamp_ms || !in.direction || !in.direction_valid) return false;
    // The class the mixer flies, latched at boot: a FRAME_CLASS written since then
    // is stored for the next boot and says nothing about the thrust now.
    const frames::Frame* f = frames::get(mixer::activeFrameClass());
    if (!f || f->n > NUM_THRUSTERS) return false;
    float direction[ALLOC_MAX_THRUSTERS];
    int16_t rpm[ALLOC_MAX_THRUSTERS];
    uint32_t valid = 0;
    for (int i = 0; i < f->n; ++i) {
        // RPM carries the sign of the frame sent to the ESC, which is the output
        // times its direction; FRAME_REVERSE flips which way an output pushes.
        direction[i] = float(in.direction[i]) * (in.frame_reverse ? -1.0f : 1.0f);
        rpm[i] = in.rpm[i];
        if (in.rpm_stamp_ms[i] && in.now_ms - in.rpm_stamp_ms[i] < RPM_FRESH_MS) valid |= 1u << i;
        else if (in.rpm_magnitude && in.rpm_magnitude_ms && in.rpm_magnitude_ms[i] &&
                 in.now_ms - in.rpm_magnitude_ms[i] < RPM_FRESH_MS && in.rpm_magnitude[i] < STILL_RPM) {
            rpm[i] = 0;
            valid |= 1u << i;
        }
    }
    return velocity_model::rpmInputs(*f, direction, rpm, valid, RPM_REF, u_fwd, u_right);
}

void step(const Inputs& in, const vision_speed_bench::Receiver& camera) {
    if (!s_started) { s_model.reset(in.now_us); s_started = true; s_way = new (std::nothrow) inertial_way::Way; }
    float u_fwd = 0, u_right = 0;
    const bool rpm_ok = rpmInputs(in, u_fwd, u_right);
    s_model.tick(in.now_us, rpm_ok, u_fwd, u_right, in.demand_fwd, in.demand_lat, in.yaw_rate);
    if (camera.capture_us && camera.capture_us != s_last_capture_us && camera.fresh(in.now_us)) {
        s_last_capture_us = camera.capture_us;
        s_model.camera(camera.capture_us, camera.x, camera.y, camera.variance_x, camera.variance_y);
        if (s_way) s_way->camera(camera.capture_us, camera.x, camera.y, fmaxf(camera.variance_x, camera.variance_y));
    }
    if (s_way) {
        if (in.frame != s_frame) { s_way->reset(); s_frame = in.frame; }
        const float u[2] = {u_fwd, u_right}, w[2] = {in.demand_fwd, in.demand_lat}, v[2] = {s_way->vx(), s_way->vy()};
        float f[2] = {0, 0}, d[2] = {0, 0};
        const bool known = s_model.gains(rpm_ok, u, w, v, f, d);
        s_way->tick(in.now_us, in.accel_n, in.accel_e, in.yaw, known, f[0], f[1], d[0], d[1]);
    }
    using M = velocity_model::Model;
    Published p;
    p.t_us = in.now_us;
    p.vx = s_model.vx(); p.vy = s_model.vy();
    p.sigma_x = s_model.sigmaX(); p.sigma_y = s_model.sigmaY();
    p.source_x = s_model.source(0); p.source_y = s_model.source(1);
    p.blind_s = s_model.blindSeconds(in.now_us);
    const auto& rx = s_model.learner(0, M::INPUT_RPM);
    const auto& ry = s_model.learner(1, M::INPUT_RPM);
    if (s_model.known(0, M::INPUT_RPM, 0.0f)) p.flags |= FLAG_RPM_KNOWN_X;
    if (s_model.known(1, M::INPUT_RPM, 0.0f)) p.flags |= FLAG_RPM_KNOWN_Y;
    if (s_model.known(0, M::INPUT_DEMAND, 0.0f)) p.flags |= FLAG_DEMAND_KNOWN_X;
    if (s_model.known(1, M::INPUT_DEMAND, 0.0f)) p.flags |= FLAG_DEMAND_KNOWN_Y;
    if (rx.reversed() || ry.reversed()) p.flags |= FLAG_REVERSED;
    if (rpm_ok) p.flags |= FLAG_RPM_INPUT;
    if (s_model.carries(0, rpm_ok, u_fwd, in.demand_fwd) && s_model.carries(1, rpm_ok, u_right, in.demand_lat))
        p.flags |= FLAG_CARRIED;
    if (s_way && s_way->learnt()) {
        p.vx = s_way->vx(); p.vy = s_way->vy();
        p.sigma_x = p.sigma_y = s_way->sigma();
        p.flags |= FLAG_WAY | FLAG_CARRIED;
    }
    float bx, by, sx, sy;
    if (s_model.currentOf(0, bx, sx) && s_model.currentOf(1, by, sy)) {
        p.current_x = bx; p.current_y = by; p.current_sigma = sx > sy ? sx : sy;
    }
    portENTER_CRITICAL(&s_mux);
    s_published = p;
    s_have = true;
    portEXIT_CRITICAL(&s_mux);
}

bool latest(Published& out) {
    portENTER_CRITICAL(&s_mux);
    const bool have = s_have;
    out = s_published;
    portEXIT_CRITICAL(&s_mux);
    return have;
}

}  // namespace dead_reckoning
#endif
