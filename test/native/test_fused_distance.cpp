#include "control/fused_distance.h"
#include <cassert>
#include <cstdio>

static fused_distance::Pose pose(uint64_t time, float yaw = 0) {
    return {time, time, 0, 0, yaw, 0, 0, 0};
}

static void warmup(fused_distance::Leg& leg) {
    for (uint64_t now=200000; now <= 500000; now+=10000)
        leg.observePose(pose(now));
}

int main() {
    using Status = fused_distance::Leg::Status;
    fused_distance::Leg leg;
    vision_speed_bench::Receiver flow;
    float fwd = 0, right = 0;
    assert(!leg.start(1, .2f, false, 500000, flow));
    assert(flow.observe(true, 500000, 400000, 0, 0, .0025f, .0036f));
    assert(flow.variance_x == .0025f && flow.variance_y == .0036f);
    assert(!leg.start(1, .2f, false, 500000, flow)); // no compatible attitude history
    warmup(leg);
    assert(leg.start(1, .2f, false, 500000, flow));
    leg.observePose(pose(502000));
    assert(leg.update(502000, flow, .002f, .2f, fwd, right) == Status::RUNNING);
    assert(fwd > 0 && std::fabs(right) < 1e-5f);
    leg.observePose(pose(504000, .3f));
    assert(leg.update(504000, flow, .002f, .2f, fwd, right) == Status::LOST_VELOCITY);
    assert(fwd == 0 && right == 0);

    fused_distance::Leg gap;
    warmup(gap);
    assert(gap.start(.5f, .2f, true, 500000, flow));
    for (uint64_t now=502000; now < 800000; now+=2000) {
        gap.observePose(pose(now));
        assert(gap.update(now, flow, .002f, .2f, fwd, right) == Status::RUNNING);
        assert(right > 0);
    }
    gap.observePose(pose(800000));
    assert(gap.update(800000, flow, .002f, .2f, fwd, right) == Status::LOST_VELOCITY);
    assert(fwd == 0 && right == 0);

    velocity_estimator::Estimator estimate;
    estimate.reset(500000, 0, 0.25f);
    assert(estimate.correct(500000, 0, .25f, .0001f, .0001f));
    estimated_leg::Limits limits;
    limits.cross_tolerance_m = 0.05f;
    limits.combined_output_cap = true;
    estimated_leg::Controller control;
    control.configure(limits);
    assert(control.start(.005f, .2f, false, estimate));
    for (uint64_t now = 502000; now <= 950000; now += 2000) {
        estimate.predict(now, false, 0, 0, 0, 0, 0);
        if (now % 20000 == 0) assert(estimate.correct(now, 0, .25f, .0001f, .0001f));
        assert(control.update(estimate, .002f, .2f, fwd, right) == Status::RUNNING);
        assert(std::hypot(fwd, right) <= .20001f);
    }
    puts("Fused DIST admission, heading departure, sway, cross settling and capture age PASS");
}
