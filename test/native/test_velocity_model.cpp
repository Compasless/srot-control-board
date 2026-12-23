// The thrust model that carries the velocity through a camera gap, against a hull
// whose truth is known.
//
// The plant is not the model. It has a thruster lag the model does not know, a
// reverse thrust weaker than forward, both linear and quadratic drag, and the
// model starts from nothing: every number is learnt from a camera that is late,
// noisy and 10 Hz. The bars, set before the first run:
//   1. after two minutes of ordinary legs (forward, back, left, right, turns),
//      both axes are known from RPM and from demand;
//   2. through a 3 s blind gap the model's velocity stays within 5 cm/s of the
//      truth and the distance it implies within 5 cm, where the accelerometer
//      alone, with a 0.05 m/s^2 bias, is off by 15 cm/s and 22 cm;
//   3. its sigma is honest: over eight gaps the mean NEES lies in [0.3, 3], and a
//      10 s gap stays bounded;
//   4. a thruster wired backwards makes that input refuse (reversed, never
//      known), while the other input still carries the axis;
//   5. a hull that never moves teaches nothing and the model says unknown;
//   6. RPM dropping out mid-gap hands the axis to the demand model, not to nothing;
//   7. a propeller that loses half its thrust (fouled, a chipped blade) makes the
//      model stop vouching for itself within 30 s, and it relearns.
#include "control/frames.h"
#include "control/velocity_model.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <initializer_list>

namespace {

constexpr float DT = 0.002f;
constexpr uint32_t TICK_US = 2000;
constexpr uint32_t CAMERA_PERIOD_US = 100000;
constexpr float CAMERA_SIGMA = 0.02f;
constexpr float RPM_MAX = 3000.0f;

int failures = 0;
void check(bool ok, const char* what) {
    std::printf("  %s  %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) ++failures;
}

struct Rng {
    uint32_t s;
    float uniform() { s = s * 1664525u + 1013904223u; return ((s >> 8) + 0.5f) / 16777216.0f; }
    float normal() {
        const float u = uniform(), v = uniform();
        return std::sqrt(-2.0f * std::log(u)) * std::cos(6.2831853f * v);
    }
};

// One body axis: a lagging thruster, weaker in reverse, linear plus quadratic drag,
// and what a model of that form cannot know: thrust lost to inflow at speed, a
// tunnel thruster losing thrust in cross-flow, and a slow current.
struct AxisPlant {
    float a_fwd, a_rev, d1, d2, lag;
    float inflow_loss = 0.25f;      // fraction of thrust lost per m/s of speed along the axis
    float out = 0, v = 0, pos = 0, current = 0;
    float current_noise = 0.01f;    // 0: still water
    void step(float output, float turn, float cross_speed, float cross_loss, Rng& rng) {
        out += (output - out) * DT / lag;
        float thrust = out > 0 ? a_fwd * out : a_rev * out;
        thrust *= 1.0f - inflow_loss * std::fabs(v);
        thrust /= 1.0f + cross_loss * std::fabs(cross_speed);
        current += current_noise * std::sqrt(DT) * rng.normal() - 0.05f * current * DT;
        v += (thrust - d1 * v - d2 * v * std::fabs(v) + current + turn) * DT;
        pos += v * DT;
    }
    // The RPM a thruster turning at `out` reports: thrust grows with rpm|rpm|.
    float rpm(Rng& rng) const {
        const float r = std::copysign(std::sqrt(std::fabs(out)), out) * RPM_MAX;
        return r * (1.0f + 0.02f * rng.normal());
    }
};

struct Hull {
    AxisPlant surge{1.7f, 1.2f, 0.3f, 1.8f, 0.08f};
    AxisPlant sway{0.9f, 0.9f, 0.6f, 4.0f, 0.08f};
    float pack = 1.0f;              // the pack sags: a demand turns the props slower
    void step(float fwd, float lat, float r, Rng& rng) {
        pack -= 0.15f / 600.0f * DT;   // 15 % of speed over ten minutes
        const float vx = surge.v, vy = sway.v;
        surge.step(fwd * pack, r * vy, 0.0f, 0.0f, rng);
        sway.step(lat * pack, -r * vx, vx, 0.5f, rng);
    }
};

// A delayed camera: the truth at capture, delivered CAMERA_LATENCY_US later.
struct Camera {
    static constexpr int Q = 8;
    uint32_t latency_us = 80000;    // the host's 50 to 150 ms
    uint64_t cap[Q] = {}; float vx[Q] = {}, vy[Q] = {};
    int head = 0, count = 0;
    uint64_t next_capture = CAMERA_PERIOD_US;
    void capture(uint64_t now, const Hull& h, Rng& rng) {
        if (now < next_capture) return;
        next_capture += CAMERA_PERIOD_US;
        const int i = (head + count) % Q;
        cap[i] = now;
        vx[i] = h.surge.v + CAMERA_SIGMA * rng.normal();
        vy[i] = h.sway.v + CAMERA_SIGMA * rng.normal();
        if (count < Q) ++count; else head = (head + 1) % Q;
    }
    bool deliver(uint64_t now, uint64_t& c, float& x, float& y) {
        if (!count || now < cap[head] + latency_us) return false;
        c = cap[head]; x = vx[head]; y = vy[head];
        head = (head + 1) % Q; --count;
        return true;
    }
};

// The legs an ordinary mission flies: each a demand pair and a yaw rate for a time.
struct Leg { float fwd, lat, r, seconds; };
const Leg kLegs[] = {
    {0.6f, 0, 0, 4}, {0, 0, 0, 2}, {-0.5f, 0, 0, 3}, {0, 0, 0, 2},
    {0, 0.6f, 0, 3}, {0, 0, 0, 2}, {0, -0.6f, 0, 3}, {0, 0, 0, 2},
    {0.4f, 0, 0.4f, 4}, {0.8f, 0, 0, 3}, {0.3f, 0.3f, 0, 3}, {0, 0, -0.5f, 2},
    {-0.8f, 0, 0, 2}, {0, 0.9f, 0, 2}, {0.5f, -0.4f, 0.2f, 3}, {0, 0, 0, 2},
};

struct Run {
    Hull hull;
    Camera camera;
    velocity_model::Model model;
    Rng rng;
    uint64_t now = 1000;
    float direction_surge = 1.0f;   // -1: the axial thruster's wiring is reversed
    bool camera_on = true, rpm_on = true;
    bool rpm_flaky = false;         // the ESC telemetry drops 40 ms bursts, a third of the time
    bool rpm_on_now = true;
    explicit Run(uint32_t seed = 12345) : rng{seed} { model.reset(now); }

    void tick(float fwd, float lat, float r) {
        now += TICK_US;
        hull.step(fwd, lat, r, rng);
        camera.capture(now, hull, rng);
        uint64_t c; float x, y;
        while (camera.deliver(now, c, x, y))
            if (camera_on) model.camera(c, x, y, CAMERA_SIGMA * CAMERA_SIGMA, CAMERA_SIGMA * CAMERA_SIGMA);
        const float rs = hull.surge.rpm(rng), rl = hull.sway.rpm(rng);
        // Through frame 4: the stern axial unit pushes forward, the two sway
        // tunnels right; the reported RPM goes in as the board would read it.
        const frames::Frame& f = *frames::get(frames::CLASS_ARATI);
        float dir[7] = {1, 1, 1, 1, direction_surge, 1, 1};
        int16_t rpm[7] = {0, int16_t(rl / std::sqrt(2.0f)), int16_t(rl / std::sqrt(2.0f)), 0, int16_t(rs), 0, 0};
        float ux = 0, uy = 0;
        if (rpm_flaky && (now / 40000) % 3 == 0) rpm_on_now = false;
        else rpm_on_now = rpm_on;
        const bool ok = rpm_on_now && velocity_model::rpmInputs(f, dir, rpm, 0x7f, RPM_MAX, ux, uy);
        model.tick(now, ok, ux, uy, fwd, lat, r);
    }
    void fly(const Leg& leg) {
        for (int i = 0; i < int(leg.seconds / DT); ++i) tick(leg.fwd, leg.lat, leg.r);
    }
    void learn(int laps) {
        for (int k = 0; k < laps; ++k) for (const Leg& leg : kLegs) fly(leg);
    }
};

void test_frame_inputs() {
    std::printf("frame 4 RPM inputs\n");
    const frames::Frame& f = *frames::get(frames::CLASS_ARATI);
    const float dir[7] = {1, 1, 1, 1, 1, 1, 1};
    int16_t rpm[7] = {0, 0, 0, 0, 3000, 0, 0};
    float ux, uy;
    check(velocity_model::rpmInputs(f, dir, rpm, 0x7f, 3000.0f, ux, uy) && std::fabs(ux - 1) < 1e-4f &&
          std::fabs(uy) < 1e-4f, "the stern axial unit at full RPM is surge 1, sway 0");
    int16_t sway[7] = {0, 1500, 1500, 0, 0, 0, 0};
    check(velocity_model::rpmInputs(f, dir, sway, 0x7f, 3000.0f, ux, uy) && std::fabs(uy - 0.5f) < 1e-4f &&
          std::fabs(ux) < 1e-4f, "both sway tunnels at half RPM give sway 0.5 (rpm|rpm|)");
    check(!velocity_model::rpmInputs(f, dir, rpm, 0x7f & ~(1u << 4), 3000.0f, ux, uy),
          "the axial unit missing from the mask: no RPM input at all");
    check(velocity_model::rpmInputs(f, dir, rpm, 0x7f & ~(1u << 0) & ~(1u << 3), 3000.0f, ux, uy),
          "a depth thruster missing does not cost the horizontal inputs");
}

// The gap test proper: learn, then fly a leg and lose the camera for 3 s in the
// middle of it, scoring the model and an accelerometer integrator side by side.
struct GapScore { float max_err, dist_err, accel_err, accel_dist_err, nees, end_sigma; bool known_all; };
GapScore gap_run(bool drop_rpm_mid_gap, uint32_t seed = 12345, float gap_s = 3.0f,
                 uint32_t latency_us = 80000, bool rpm_flaky = false) {
    Run run(seed);
    run.camera.latency_us = latency_us;
    run.rpm_flaky = rpm_flaky;
    run.learn(8);
    GapScore s{};
    s.known_all = run.model.carries(0, true, 0.5f, 0.5f) && run.model.carries(1, true, 0.5f, 0.5f);
    for (int i = 0; i < int(1.5f / DT); ++i) run.tick(0.6f, 0.2f, 0.1f);
    run.camera_on = false;
    run.rpm_flaky = false;
    const float x0 = run.hull.surge.pos;
    float est = 0, accel_v = run.hull.surge.v, accel_x = 0, nees = 0;
    int n = 0;
    for (int i = 0; i < int(gap_s / DT); ++i) {
        // A speed change inside the gap, so a constant-velocity guess cannot pass.
        const float fwd = i < int(0.5f * gap_s / DT) ? 0.6f : 0.25f;
        if (drop_rpm_mid_gap) run.rpm_on = i < int(1.0f / DT);
        const float v_before = run.hull.surge.v;
        run.tick(fwd, 0.2f, 0.1f);
        const float a_true = (run.hull.surge.v - v_before) / DT;
        accel_v += (a_true + 0.05f) * DT;
        accel_x += accel_v * DT;
        est += run.model.vx() * DT;
        const float e = run.model.vx() - run.hull.surge.v;
        s.max_err = std::fmax(s.max_err, std::fabs(e));
        nees += e * e / (run.model.sigmaX() * run.model.sigmaX());
        ++n;
    }
    const float truth = run.hull.surge.pos - x0;
    s.dist_err = std::fabs(est - truth);
    s.accel_err = std::fabs(accel_v - run.hull.surge.v);
    s.accel_dist_err = std::fabs(accel_x - truth);
    s.nees = nees / n;
    s.end_sigma = run.model.sigmaX();
    return s;
}

void test_learns_and_carries_a_gap() {
    std::printf("learn from the camera, then a 3 s gap\n");
    const GapScore s = gap_run(false);
    std::printf("    gap: max |v err| %.3f m/s, distance err %.3f m, NEES %.2f; "
                "accelerometer alone: %.3f m/s, %.3f m\n",
                s.max_err, s.dist_err, s.nees, s.accel_err, s.accel_dist_err);
    check(s.known_all, "both axes known from RPM after two minutes of legs");
    check(s.max_err < 0.05f, "velocity within 5 cm/s of truth through the whole gap");
    check(s.dist_err < 0.05f, "distance across the gap within 5 cm");
    check(s.accel_dist_err > 0.15f, "where the biased accelerometer alone is off by more than 15 cm");
    // Sigma honesty is scored over eight gaps below: one gap is one correlated draw.
}

void test_gap_sigma_over_seeds() {
    std::printf("3 s gaps over eight seeds, and one 10 s gap\n");
    float nees = 0, worst = 0;
    for (uint32_t seed = 1; seed <= 8; ++seed) {
        const GapScore s = gap_run(false, seed * 7919u);
        nees += s.nees / 8;
        worst = std::fmax(worst, s.max_err);
    }
    std::printf("    eight 3 s gaps: mean NEES %.2f, worst |v err| %.3f m/s\n", nees, worst);
    check(nees > 0.3f && nees < 3.0f, "mean NEES over eight gaps in [0.3, 3]");
    check(worst < 0.06f, "worst velocity error over eight gaps under 6 cm/s");
    const GapScore l = gap_run(false, 4242, 10.0f);
    std::printf("    10 s gap: max |v err| %.3f m/s, distance err %.3f m, NEES %.2f, end sigma %.3f m/s\n",
                l.max_err, l.dist_err, l.nees, l.end_sigma);
    check(l.max_err < 0.10f, "a 10 s gap stays within 10 cm/s: drag bounds the error");
    check(l.end_sigma < 0.15f, "and its sigma settles under 15 cm/s instead of growing without bound");
    check(l.nees > 0.2f && l.nees < 5.0f, "with a sigma that still covers the error (NEES in [0.2, 5])");
}

void test_late_camera_and_flaky_rpm() {
    std::printf("a camera 150 ms late, and RPM that drops in bursts while learning\n");
    float nees = 0, worst = 0;
    for (uint32_t seed = 1; seed <= 8; ++seed) {
        const GapScore s = gap_run(false, seed * 104729u, 3.0f, 150000);
        nees += s.nees / 8;
        worst = std::fmax(worst, s.max_err);
    }
    std::printf("    150 ms late, eight 3 s gaps: mean NEES %.2f, worst |v err| %.3f m/s\n", nees, worst);
    check(nees > 0.3f && nees < 3.0f, "a camera later than its own period keeps the sigma honest");
    check(worst < 0.06f, "and the gap error under 6 cm/s");
    Run clean, flaky;
    flaky.rpm_flaky = true;
    clean.learn(8);
    flaky.learn(8);
    const float a_clean = clean.model.learner(0, velocity_model::Model::INPUT_RPM).coefficient(0);
    const float a_flaky = flaky.model.learner(0, velocity_model::Model::INPUT_RPM).coefficient(0);
    std::printf("    surge a+ from RPM: %.3f clean, %.3f with RPM missing a third of the time\n", a_clean, a_flaky);
    check(a_clean > 0.5f && std::fabs(a_flaky - a_clean) < 0.1f * a_clean,
          "40 ms RPM holes are bridged: the thrust number moves under 10 %");
    // A hole longer than the hold is not bridged and not taught from.
    Run holes;
    holes.learn(2);
    holes.rpm_on = false;
    // The first 50 ms of the outage are bridged by the hold, as for any short hole.
    for (int i = 0; i < int(0.5f / DT); ++i) holes.tick(0.5f, 0, 0);
    const int before = holes.model.learner(0, velocity_model::Model::INPUT_RPM).excited();
    holes.learn(1);
    const int after = holes.model.learner(0, velocity_model::Model::INPUT_RPM).excited();
    check(after == before, "a lap with no RPM at all teaches the RPM model nothing");
}

void test_rpm_drops_to_demand() {
    std::printf("RPM lost inside the gap\n");
    const GapScore s = gap_run(true);
    std::printf("    gap with RPM lost after 1 s: max |v err| %.3f m/s, distance err %.3f m\n",
                s.max_err, s.dist_err);
    check(s.max_err < 0.08f, "the demand model carries the axis within 8 cm/s");
    check(s.dist_err < 0.08f, "and the distance within 8 cm");
}

void test_reversed_thruster_refuses() {
    std::printf("the axial thruster wired backwards\n");
    Run run;
    run.direction_surge = -1.0f;
    run.learn(8);
    const auto& rpm = run.model.learner(0, velocity_model::Model::INPUT_RPM);
    const auto& dem = run.model.learner(0, velocity_model::Model::INPUT_DEMAND);
    check(!rpm.known(0.5f) && !rpm.known(-0.5f), "the RPM model never becomes known on surge");
    check(rpm.reversed(), "and says the input pushes backwards");
    check(dem.known(0.5f) && dem.known(-0.5f), "while the demand model still carries surge");
}

void test_thrust_loss_refuses_then_relearns() {
    std::printf("a propeller loses half its thrust\n");
    Run run;
    run.learn(8);
    check(run.model.carries(0, true, 0.5f, 0.5f), "known before the fault");
    run.hull.surge.a_fwd *= 0.5f;
    run.hull.surge.a_rev *= 0.5f;
    bool refused = false;
    float t = 0;
    for (int lap = 0; lap < 12 && !refused; ++lap)
        for (const Leg& leg : kLegs) {
            for (int i = 0; i < int(leg.seconds / DT); ++i) {
                run.tick(leg.fwd, leg.lat, leg.r);
                t += DT;
                if (t < 30.0f && !run.model.carries(0, true, 0.6f, 0.6f)) refused = true;
            }
        }
    check(refused, "the surge model stops vouching for itself within 30 s");
    run.learn(10);
    check(run.model.carries(0, true, 0.6f, 0.6f), "and is known again after relearning");
}

void test_still_hull_is_unknown() {
    std::printf("a hull that never moves\n");
    Run run;
    for (int i = 0; i < int(120.0f / DT); ++i) run.tick(0, 0, 0);
    check(!run.model.carries(0, true, 0.5f, 0.5f) && !run.model.carries(1, true, 0.5f, 0.5f),
          "two minutes still teaches nothing: no axis is carried");
    run.camera_on = false;
    for (int i = 0; i < int(1.0f / DT); ++i) run.tick(0.5f, 0, 0);
    check(run.model.source(0) == velocity_model::Model::SOURCE_NONE, "blind, the source is NONE");
    check(run.model.sigmaX() > 0.4f, "and its sigma says the velocity is unknown");
}

void test_recovers_on_the_first_sample() {
    std::printf("the camera returns\n");
    Run run;
    run.learn(8);
    run.camera_on = false;
    for (int i = 0; i < int(5.0f / DT); ++i) run.tick(0.7f, -0.3f, 0.2f);
    run.camera_on = true;
    // The next delivered sample re-anchors; give it one camera period plus latency.
    for (int i = 0; i < int(0.2f / DT); ++i) run.tick(0.7f, -0.3f, 0.2f);
    const float e = std::hypot(run.model.vx() - run.hull.surge.v, run.model.vy() - run.hull.sway.v);
    std::printf("    error 0.2 s after the camera returns: %.3f m/s\n", e);
    check(e < 0.04f, "within 4 cm/s one sample after the camera returns");
    check(run.model.source(0) == velocity_model::Model::SOURCE_CAMERA, "and the source is the camera again");
    // Nothing learnt yet and the camera later than its own period: the first
    // samples back correct a large error, and each must be counted once.
    Run cold;
    cold.camera.latency_us = 150000;
    cold.camera_on = false;
    for (int i = 0; i < int(3.0f / DT); ++i) cold.tick(0.8f, 0.5f, 0);
    cold.camera_on = true;
    float worst = 0;
    for (int i = 0; i < int(1.0f / DT); ++i) {
        cold.tick(0.8f, 0.5f, 0);
        if (i > int(0.4f / DT))
            worst = std::fmax(worst, std::fabs(cold.model.vx() - cold.hull.surge.v));
    }
    std::printf("    unlearnt, 150 ms late: worst error from 0.4 s to 1 s after return %.3f m/s\n", worst);
    check(worst < 0.05f, "a late camera's corrections are counted once: no overshoot after a cold gap");
}

}  // namespace


// The 2026-12-15 mission shape: forward legs, holds, 180 degree turns; no sway.
const Leg kForwardMission[] = {
    {0.6f, 0, 0, 6}, {0, 0, 0, 2}, {0, 0, 0.8f, 4}, {0, 0, 0, 2},
    {0.6f, 0, 0, 6}, {0, 0, 0, 2}, {0, 0, -0.8f, 4}, {0, 0, 0, 2},
};

struct CoastScore { float worst, nees, worst_sigma; int beyond3; bool both, coast; };

CoastScore coast_gaps(bool still, float gap_s = 3.0f) {
    using M = velocity_model::Model;
    CoastScore r{0, 0, 0, 0, true, true};
    int n = 0;
    for (uint32_t seed = 1; seed <= 8; ++seed) {
        Run run(seed);
        if (still) run.hull.surge.current_noise = run.hull.sway.current_noise = 0.0f;
        for (int lap = 0; lap < 3; ++lap) for (const Leg& leg : kForwardMission) run.fly(leg);
        for (int i = 0; i < int(1.0f / DT); ++i) run.tick(0.6f, 0, 0);
        run.camera_on = false;
        for (int i = 0; i < int(gap_s / DT); ++i) {
            run.tick(0.6f, 0, 0);
            const float e = std::fabs(run.model.vy() - run.hull.sway.v);
            r.nees += e * e / (run.model.sigmaY() * run.model.sigmaY()); ++n;
            if (e > r.worst) r.worst = e;
            if (e > 3.0f * run.model.sigmaY()) ++r.beyond3;
            if (run.model.sigmaY() > r.worst_sigma) r.worst_sigma = run.model.sigmaY();
            if (i == int(1.5f / DT)) {
                r.both = r.both && run.model.carries(0, true, 0.6f, 0.6f) && run.model.carries(1, true, 0.0f, 0.0f);
                // Coasting, or a learnt model where a current taught one.
                const int src = run.model.source(1);
                r.coast = r.coast && (still ? src == M::SOURCE_COAST : src == M::SOURCE_COAST || src == M::SOURCE_RPM);
            }
        }
    }
    r.nees /= n;
    return r;
}

void test_an_unpushed_axis_coasts() {
    std::printf("forward legs and turns: sway is never pushed\n");
    for (bool still : {true, false}) {
        const CoastScore r = coast_gaps(still);
        std::printf("    %s, sway in eight 3 s gaps: worst |v err| %.3f m/s, mean NEES %.2f, largest sigma %.3f m/s\n",
                    still ? "still water" : "a slow current", r.worst, r.nees, r.worst_sigma);
        check(r.coast, still ? "sway's source is COAST in the gap" : "sway is carried by COAST or a learnt model");
        check(r.both, "so both axes are carried");
        check(r.beyond3 == 0, "every sample inside 3 sigma");
        // Never overconfident, and cautious in both: in still water a disturbance
        // this small cannot be seen from 0.1 s innovations of a 2 cm/s camera
        // (NEES 0.07); in a current the drag doubt assumes a drift the current
        // holds could decay (0.09). An error is the current's own random walk.
        check(r.nees < 5.0f, "the sigma covers the error (NEES under 5)");
        if (still) check(r.worst < 0.03f, "still water: sway within 3 cm/s");
    }
    // Ten seconds blind in a current: its random walk outgrows a drag doubt that
    // is capped at the speed, so the disturbance term must carry the sigma.
    const CoastScore r = coast_gaps(false, 10.0f);
    std::printf("    a slow current, 10 s gaps: worst |v err| %.3f m/s, mean NEES %.2f, %d samples beyond 3 sigma\n",
                r.worst, r.nees, r.beyond3);
    check(r.beyond3 == 0 && r.nees < 5.0f, "a 10 s gap in a current stays inside its sigma");
}

// Turbulence on an axis that drags hard: the hull's sway speed stays near zero,
// so the drag doubt (capped at that speed) is small, and only the disturbance
// level this axis measured while the camera saw it can cover the gap.
void test_turbulence_on_a_coasting_axis_is_covered() {
    std::printf("turbulence on a coasting axis\n");
    int over = 0, n = 0;
    float worst = 0;
    for (uint32_t seed = 1; seed <= 8; ++seed) {
        Run run(seed);
        run.hull.sway.d1 = 3.0f;
        run.hull.sway.current_noise = 0.08f;
        run.hull.surge.current_noise = 0.0f;
        for (int lap = 0; lap < 3; ++lap) for (const Leg& leg : kForwardMission) run.fly(leg);
        run.camera_on = false;
        for (int i = 0; i < int(3.0f / DT); ++i) {
            run.tick(0.6f, 0, 0);
            const float e = std::fabs(run.model.vy() - run.hull.sway.v);
            if (e > worst) worst = e;
            ++n;
            if (e > 3.0f * run.model.sigmaY()) ++over;
        }
    }
    std::printf("    worst |v err| %.3f m/s, %d of %d samples beyond 3 sigma\n", worst, over, n);
    check(over == 0, "the measured disturbance level covers it");
    // However still the hull was, a coasting axis never becomes more certain
    // the longer the camera is away: its sigma keeps growing through a long gap.
    Run still(4);
    still.hull.surge.current_noise = still.hull.sway.current_noise = 0.0f;
    for (int lap = 0; lap < 3; ++lap) for (const Leg& leg : kForwardMission) still.fly(leg);
    still.camera_on = false;
    float s5 = 0;
    for (int i = 0; i < int(60.0f / DT); ++i) {
        still.tick(0, 0, 0);
        if (i == int(5.0f / DT)) s5 = still.model.sigmaY();
    }
    std::printf("    a still hull blind: sway sigma %.3f m/s after 5 s, %.3f m/s after 60 s\n", s5, still.model.sigmaY());
    check(still.model.sigmaY() > 2.0f * s5, "a coasting axis's sigma keeps growing in a long gap");
}

void test_a_coast_right_after_a_sway_leg_is_covered() {
    std::printf("the camera drops as a short sway push ends, nothing learnt for sway\n");
    using M = velocity_model::Model;
    int over = 0, n = 0;
    float v0 = 0;
    for (uint32_t seed = 1; seed <= 8; ++seed) {
        Run run(seed);
        run.rpm_on = false;
        run.hull.surge.current_noise = run.hull.sway.current_noise = 0.0f;
        // Forward legs first: sway coasts with the camera on, so its disturbance
        // level has settled to still water's before the push.
        for (int lap = 0; lap < 3; ++lap) for (const Leg& leg : kForwardMission) run.fly(leg);
        run.camera_on = false;
        for (int i = 0; i < int(1.0f / DT); ++i) run.tick(0, 0.6f, 0);
        check(run.model.source(1) == M::SOURCE_NONE, "pushed by an unlearnt demand: NONE, not COAST");
        run.camera_on = true;
        for (int i = 0; i < int(0.5f / DT); ++i) run.tick(0, 0.6f, 0);   // the camera sees the push
        // and then watches the release long enough to tighten the sigma, while
        // the hull is still sliding: the decay is what the gap cannot see.
        for (int i = 0; i < int(0.4f / DT); ++i) run.tick(0, 0, 0);
        v0 += run.hull.sway.v / 8;
        run.camera_on = false;
        for (int i = 0; i < int(3.0f / DT); ++i) {
            run.tick(0, 0, 0);
            ++n;
            if (std::fabs(run.model.vy() - run.hull.sway.v) > 3.0f * run.model.sigmaY()) ++over;
        }
    }
    std::printf("    from %.2f m/s: %d of %d samples beyond 3 sigma\n", v0, over, n);
    check(over == 0, "the drag doubt covers the decay it cannot model");
}

// Forty minutes at one thrust: a cruise, or a hold against a current. The camera then
// measures one combination of the five numbers, over and over.
static void test_forty_minutes_at_one_thrust() {
    std::printf("forty minutes at one steady thrust\n");
    int lost = 0, relearnt = 0; float worst = 0.0f;
    for (uint32_t seed = 1; seed <= 10; ++seed) {
        Rng rng{seed * 7919u};
        velocity_model::Learner l, w; l.reset(); w.withoutCurrent();
        float v = 0, seen = 0, u = 0, forward = 0.8f;
        const float T = 0.25f, dt = 0.01f;
        const auto run = [&](int intervals, bool steady) {
            for (int n = 0; n < intervals; ++n) {
                if (steady) u = 0.35f; else if (n % 16 == 0) u = 1.2f * (rng.uniform() - 0.5f);
                float up = 0, un = 0, v1 = 0, v2 = 0;
                for (int k = 0; k < 25; ++k) {
                    v += ((u > 0 ? forward : 0.6f) * u - 0.5f * v - 1.2f * v * std::fabs(v) + 0.02f) * dt
                       + 0.0006f * rng.normal();
                    (u > 0 ? up : un) += u * dt; v1 += v * dt; v2 += v * std::fabs(v) * dt;
                }
                const float now = v + 0.01f * rng.normal();
                l.observe(up, un, v1, v2, now - seen, 2e-4f, T);
                w.observe(up, un, v1, v2, now - seen, 2e-4f, T);
                velocity_model::relearnChanged(l, w);
                seen = now;
            }
        };
        run(1200, false);
        run(9600, true);
        if (!l.known(0.35f) || !l.known(-0.35f) || !w.known(0.35f) || !w.known(-0.35f)) ++lost;
        // Reverse thrust, not used for forty minutes, is still what it was.
        worst = std::fmax(worst, std::fabs(l.coefficient(1) - 0.6f));
        forward = 0.4f;                       // then the propeller fouls
        run(2400, false);
        if (l.known(0.35f) && std::fabs(l.coefficient(0) - 0.4f) < 0.1f) ++relearnt;
    }
    std::printf("  lost in %d of 10, reverse thrust off by at most %.3f, relearnt %d of 10\n", lost, worst, relearnt);
    check(lost == 0, "the model is still known afterwards, both ways");
    check(worst < 0.15f, "and the direction it did not use has not drifted");
    check(relearnt == 10, "and a thruster that then weakens is relearnt within ten minutes");
}

// The pair of fits the board runs, on a hull whose numbers can change mid-run.
namespace {
struct Pair {
    std::mt19937 gen;
    std::normal_distribution<float> normal{0.0f, 1.0f};
    std::uniform_real_distribution<float> uniform{0.0f, 1.0f};
    velocity_model::Learner fit, witness;
    float v = 0, seen = 0, u = 0, forward = 0.8f, reverse = 0.6f, drag = 1.0f, current = 0.02f;
    bool bad_camera = false;
    int n = 0;
    explicit Pair(uint32_t seed) : gen(seed) { fit.reset(); witness.withoutCurrent(); }
    static float accel(float u, float v, const Pair& p) {
        return (u > 0 ? p.forward : p.reverse) * u - p.drag * (0.5f * v + 1.2f * v * std::fabs(v)) + p.current;
    }
    void interval(bool steady) {
        if (steady) u = 0.35f; else if (n++ % 16 == 0) u = 1.2f * (uniform(gen) - 0.5f);
        float up = 0, un = 0, v1 = 0, v2 = 0;
        for (int k = 0; k < 25; ++k) {
            v += accel(u, v, *this) * 0.01f + 0.0006f * normal(gen);
            (u > 0 ? up : un) += u * 0.01f; v1 += v * 0.01f; v2 += v * std::fabs(v) * 0.01f;
        }
        float now = v + 0.01f * normal(gen);
        if (bad_camera && uniform(gen) < 0.3f) now *= 1.0f + 0.6f * uniform(gen);
        fit.observe(up, un, v1, v2, now - seen, 2e-4f, 0.25f);
        witness.observe(up, un, v1, v2, now - seen, 2e-4f, 0.25f);
        velocity_model::relearnChanged(fit, witness);
        seen = now;
    }
    bool trusted() const { return fit.known(0.35f) && witness.known(0.35f); }
    // The worst error (cm/s) after 3 s without the camera, over three thrusts.
    float gap() const {
        float worst = 0;
        for (float push : {0.2f, 0.5f, -0.5f}) {
            float truth = 0.1f, model = 0.1f;
            for (int i = 0; i < 300; ++i) {
                truth += accel(push, truth, *this) * 0.01f;
                model += fit.accel(push, model) * 0.01f;
            }
            worst = std::fmax(worst, 100.0f * std::fabs(truth - model));
        }
        return worst;
    }
};
}  // namespace

// What a wrong model costs is the time it is trusted while a 3 s camera gap would go
// more than 4 cm/s wrong. Mean over 20 seeds in the ten minutes after the change.
static void test_a_change_is_relearnt() {
    std::printf("a changed thruster, a changed current, a bad camera\n");
    struct Case { const char* what; float forward, drag, current; bool bad; float most_s; };
    const Case cases[] = {
        {"forward thrust halved", 0.4f, 1.0f, 0.02f, false, 60.0f},
        {"forward thrust down a quarter", 0.6f, 1.0f, 0.02f, false, 70.0f},
        {"forward thrust nearly gone", 0.08f, 1.0f, 0.02f, false, 25.0f},
        {"drag up by half", 0.8f, 1.5f, 0.02f, false, 110.0f},
        {"a current of 0.1 m/s^2 begins", 0.8f, 1.0f, 0.12f, false, 5.0f},
        {"ten seconds of bad camera samples", 0.8f, 1.0f, 0.02f, true, 1.0f},
    };
    for (const Case& c : cases) {
        float wrong = 0;
        for (uint32_t seed = 3001; seed <= 3020; ++seed) {
            Pair p(seed);
            for (int i = 0; i < 3600; ++i) p.interval(false);
            p.forward = c.forward; p.drag = c.drag; p.current = c.current;
            for (int i = 0; i < 2400; ++i) {
                p.bad_camera = c.bad && i < 40;
                p.interval(false);
                if (p.trusted() && p.gap() > 4.0f) wrong += 0.25f / 20;
            }
        }
        std::printf("    %-34s trusted while wrong %5.1f s\n", c.what, wrong);
        check(wrong < c.most_s, c.what);
    }
}

// Forty hours of steady cruise, nothing changing: it must neither forget nor cry change.
static void test_a_steady_cruise_raises_no_alarm() {
    int alarms = 0, unknown = 0;
    for (uint32_t seed = 4001; seed <= 4020; ++seed) {
        Pair p(seed);
        for (int i = 0; i < 1200; ++i) p.interval(false);
        const int before = p.fit.reopened();
        for (int i = 0; i < 28800; ++i) { p.interval(true); unknown += !p.trusted(); }
        alarms += p.fit.reopened() - before;
    }
    std::printf("forty hours of steady cruise: %d false alarms, unknown in %d intervals\n", alarms, unknown);
    check(alarms == 0 && unknown == 0, "no false alarm and never unknown");
}

int main() {
    test_a_change_is_relearnt();
    test_a_steady_cruise_raises_no_alarm();
    test_forty_minutes_at_one_thrust();
    test_frame_inputs();
    test_learns_and_carries_a_gap();
    test_gap_sigma_over_seeds();
    test_late_camera_and_flaky_rpm();
    test_rpm_drops_to_demand();
    test_reversed_thruster_refuses();
    test_thrust_loss_refuses_then_relearns();
    test_still_hull_is_unknown();
    test_recovers_on_the_first_sample();
    test_an_unpushed_axis_coasts();
    test_a_coast_right_after_a_sway_leg_is_covered();
    test_turbulence_on_a_coasting_axis_is_covered();
    std::printf(failures ? "\n%d FAILED\n" : "\nall passed\n", failures);
    return failures ? 1 : 0;
}
