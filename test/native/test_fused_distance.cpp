#include "control/fused_distance.h"
#include <cassert>
#include <cstdio>

static fused_distance::Pose pose(uint64_t time, float yaw = 0, uint32_t generation = 0) {
    return {time, time, 0, 0, yaw, 0, 0, 0, generation};
}

static void warmup(fused_distance::Leg& leg, uint32_t generation = 0) {
    for (uint64_t now=200000; now <= 500000; now+=10000)
        leg.observePose(pose(now,0,generation));
}

int main() {
    setvbuf(stdout, nullptr, _IONBF, 0);   // a failed bar still shows its number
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
    assert(leg.update(504000, flow, .002f, .2f, fwd, right) == Status::RUNNING);    // 17 degrees off: it still knows its place
    // Past 20 degrees it stops pushing and lets the bow come back; back in time it goes on, and only a bow that stays off ends it.
    uint64_t at = 506000;
    vision_speed_bench::Receiver seen = flow;
    auto turned = [&](float yaw, float seconds) {
        Status st = Status::RUNNING;
        for (const uint64_t end = at + uint64_t(1e6f * seconds); at < end && st == Status::RUNNING; at += 2000) {
            if (at % 70000 == 0) assert(seen.observe(true, at, at - 100000, 0, 0, .0025f, .0036f));
            leg.observePose(pose(at, yaw));
            st = leg.update(at, seen, .002f, .2f, fwd, right);
        }
        return st;
    };
    assert(turned(.4f, 1.0f) == Status::RUNNING && fwd == 0 && right == 0);
    assert(turned(.1f, 0.2f) == Status::RUNNING && fwd > 0);
    assert(turned(.4f, 1.9f) == Status::RUNNING && fwd == 0 && right == 0);
    assert(turned(.4f, 0.3f) == Status::LOST_VELOCITY);
    assert(fwd == 0 && right == 0 && leg.loss() == fused_distance::Leg::Loss::HEADING);
    {   // A roll of 25 degrees as it starts is ridden out; past 30 the leg ends, and says that it tipped.
        fused_distance::Leg rolled;
        warmup(rolled);
        assert(rolled.start(1, .2f, false, 500000, flow));
        auto over = pose(502000); over.roll = .44f;
        rolled.observePose(over);
        assert(rolled.update(502000, flow, .002f, .2f, fwd, right) == Status::RUNNING);
        over = pose(504000); over.roll = .55f;
        rolled.observePose(over);
        assert(rolled.update(504000, flow, .002f, .2f, fwd, right) == Status::LOST_VELOCITY);
        assert(rolled.loss() == fused_distance::Leg::Loss::TILT);
    }

    {   // The newest speed is 330 ms old because one was missed: the leg starts. At 400 ms it does not.
        for (uint64_t age : {330000, 400000}) {
            fused_distance::Leg late;
            vision_speed_bench::Receiver old;
            for (uint64_t now = 200000; now <= 490000 + age; now += 10000) late.observePose(pose(now));
            assert(old.observe(true, 500000, 500000 - 10000, .1f, 0, .0004f, .0004f));
            assert(late.start(1, .2f, false, 490000 + age, old) == (age < 400000));
        }
    }
    {   // A sway leg's along integral is the leg frame's y: east at heading 0.
        fused_distance::Leg sway;
        warmup(sway);
        assert(sway.start(.5f, .2f, true, 500000, flow));
        sway.setIntegralsEarth(0.f, .3f);
        float north = 9, east = 9;
        sway.integralsEarth(north, east);
        assert(std::fabs(north) < 1e-6f && std::fabs(east - .3f) < 1e-6f);
        // and a hold at heading 0 receives it on the same earth axis
        fused_distance::Leg hold;
        warmup(hold);
        assert(hold.startHold(.2f, 500000, flow));
        hold.setIntegralsEarth(north, east);
        float hn = 9, he = 9;
        hold.integralsEarth(hn, he);
        assert(std::fabs(hn) < 1e-6f && std::fabs(he - .3f) < 1e-6f);
        // A sway leg pushed right (+y) must read its along integral as east.
        fused_distance::Leg push;
        warmup(push);
        assert(push.start(.5f, .2f, true, 500000, flow));
        float pf = 0, pr = 0;
        push.observePose(pose(502000));
        assert(push.update(502000, flow, .002f, 1.f, pf, pr) == Status::RUNNING);   // unsaturated, so the integral moves
        push.integralsEarth(north, east);
        assert(east > 0 && std::fabs(north) < 1e-6f);
    }

    // Arrival with a slow camera: a hull at rest on its goal, an observation every
    // B ms stamped at its interval's midpoint and delivered 20 ms after it. The
    // capture age at the controller climbs to about 1.5 B + 20 ms between
    // observations; above 250 ms that reset the dwell on every interval, so from
    // B = 160 ms the leg reported RUNNING for ever (measured: 6 s). Bar, written
    // before the fix: REACHED within 2 s for B = 120..240 ms, after at least
    // three distinct observations, and not before the 0.4 s dwell.
    for (uint64_t B = 120000; B <= 240000; B += 20000) {
        fused_distance::Leg leg;
        vision_speed_bench::Receiver cam;
        warmup(leg);
        uint64_t now = 500000;
        assert(cam.observe(true, now, now - 20000 - B / 2, 0, 0, .0004f, .0004f));
        assert(leg.start(0.0f, .2f, false, now, cam));
        uint64_t next_capture_end = now + B;
        Status st = Status::RUNNING;
        uint64_t reached_at = 0;
        int observations = 0;
        for (; now < 6500000; now += 2000) {
            leg.observePose(pose(now));
            if (now >= next_capture_end + 20000) {             // delivered 20 ms after
                assert(cam.observe(true, now, next_capture_end - B / 2, 0, 0, .0004f, .0004f));
                next_capture_end += B;
                ++observations;
            }
            float f = 0, r = 0;
            st = leg.update(now, cam, .002f, .2f, f, r);
            if (st != Status::RUNNING) { reached_at = now; break; }
        }
        printf("camera every %3u ms: %s after %.3f s, %d observations\n", (unsigned)(B / 1000),
               st == Status::REACHED ? "REACHED" : st == Status::RUNNING ? "RUNNING" : "LOST",
               (double)((reached_at ? reached_at : now) - 500000) * 1e-6, observations);
        assert(st == Status::REACHED);
        assert(reached_at - 500000 <= 2000000 && reached_at - 500000 >= 390000);
        assert(observations >= 3);
    }

    {   // The camera stops at the goal: a named failure in bounded time, not RUNNING.
        fused_distance::Leg leg;
        vision_speed_bench::Receiver cam;
        warmup(leg);
        uint64_t now = 500000;
        assert(cam.observe(true, now, now - 80000, 0, 0, .0004f, .0004f));
        assert(leg.start(0.0f, .2f, false, now, cam));
        Status st = Status::RUNNING;
        for (; now < 6500000 && st == Status::RUNNING; now += 2000) {
            leg.observePose(pose(now));
            float f = 0, r = 0;
            st = leg.update(now, cam, .002f, .2f, f, r);
        }
        printf("camera stopped at the goal: %s after %.3f s\n",
               st == Status::LOST_VELOCITY ? "LOST_VELOCITY" : "other", (double)(now - 500000) * 1e-6);
        assert(st == Status::LOST_VELOCITY && now - 500000 < 3500000);
    }

    fused_distance::Leg gap;
    warmup(gap);
    assert(gap.start(.5f, .2f, true, 500000, flow));
    // One picture and then none: its accelerometer's bias is not known yet, so how unsure the place is ends it.
    uint64_t gap_end = 502000;
    for (; gap_end < 1500000; gap_end+=2000) {
        gap.observePose(pose(gap_end));
        if (gap.update(gap_end, flow, .002f, .2f, fwd, right) != Status::RUNNING) break;
        assert(right > 0);
    }
    assert(gap_end > 700000 && gap_end < 1500000);
    assert(gap.loss() == fused_distance::Leg::Loss::UNCERTAINTY);
    assert(fwd == 0 && right == 0);

    fused_distance::Leg holdover;
    warmup(holdover);
    assert(holdover.start(1, .2f, false, 500000, flow));
    // The picture is from 400000: the leg goes on until two are missing.
    const uint64_t missing = flow.capture_us + fused_distance::Leg::settle_age_us;
    uint64_t now_h = 502000;
    for (uint64_t now=502000; now <= missing; now = now_h += 2000) {
        // ICM attitude remains live while acceleration aiding is withdrawn.
        holdover.observePose({now, 0, 0, 0, 0, 0, 0, 0});
        assert(holdover.update(now, flow, .002f, .2f, fwd, right) == Status::RUNNING);
    }
    holdover.observePose({now_h, 0, 0, 0, 0, 0, 0, 0});
    assert(holdover.update(now_h, flow, .002f, .2f, fwd, right) == Status::LOST_VELOCITY);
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
    fused_distance::Leg reset;
    warmup(reset,UINT32_MAX);
    assert(reset.start(1,.2f,false,500000,flow));
    reset.observePose(pose(502000,0,1));
    assert(reset.update(502000,flow,.002f,.2f,fwd,right) == Status::LOST_VELOCITY);
    assert(fwd == 0 && right == 0);
    assert(!reset.start(1,.2f,false,502000,flow)); // pre-reset camera heading was discarded
    for (uint64_t now=512000;now<=750000;now+=2000) reset.observePose(pose(now,0,1));
    assert(flow.observe(true,750000,650000,0,0,.0025f,.0036f));
    assert(reset.start(1,.2f,false,750000,flow));
    reset.observePose(pose(752000,0,1));
    assert(reset.update(752000,flow,.002f,.2f,fwd,right) == Status::RUNNING);
    // A reset pulse can be missed while the sensor mutex is busy. The generation
    // still changes when fresh reports resume, even with an unchanged yaw value.
    reset.observePose(pose(754000,0,2));
    assert(reset.update(754000,flow,.002f,.2f,fwd,right) == Status::LOST_VELOCITY);
    assert(fwd == 0 && right == 0);
    assert(!reset.start(1,.2f,false,754000,flow));
    fused_distance::Leg baseline, trial;
    vision_speed_bench::Receiver camera;
    assert(camera.observe(true,500000,450000,.1f,0,.0025f,.0025f));
    for (uint64_t now=400000;now<=500000;now+=10000) {
        baseline.observePose(pose(now)); trial.observePose(pose(now));
    }
    assert(baseline.start(1,.2f,false,500000,camera));
    assert(trial.start(1,.2f,false,500000,camera));
    baseline.observePose(pose(502000,.05f)); trial.observePose(pose(502000,.05f));
    auto bad_camera = camera;
    bad_camera.capture_us=300000; // fresh capture predates the available heading history
    assert(!trial.start(2,.1f,true,502000,bad_camera));
    assert(!trial.start(NAN,.2f,false,502000,camera));
    assert(!trial.start(2,-1,true,502000,camera));
    assert(!trial.start(2,INFINITY,true,502000,camera));
    bad_camera=camera; bad_camera.x=NAN;
    assert(!trial.start(2,.1f,true,502000,bad_camera));
    bad_camera=camera; bad_camera.variance_x=NAN;
    assert(!trial.start(2,.1f,true,502000,bad_camera));
    for (uint64_t now=504000;now<=510000;now+=2000) {
        baseline.observePose(pose(now,.05f)); trial.observePose(pose(now,.05f));
        float base_fwd=0, base_right=0;
        const auto expected=baseline.update(now,camera,.002f,.2f,base_fwd,base_right);
        assert(trial.update(now,camera,.002f,.2f,fwd,right)==expected);
        assert(expected==Status::RUNNING);
        assert(fwd==base_fwd && right==base_right && trial.remaining()==baseline.remaining());
    }
    puts("Fused DIST atomic admission, reset/history, heading, sway and capture-age checks PASS");

    // A camera gap with a learnt model carrying the velocity. Two seconds of camera
    // first (every 100 ms, 100 ms late), so the accelerometer bias is known, then the
    // camera stops at 2.5 s: the leg keeps going where it used to end 400 ms after
    // the last capture, the returning camera is taken again, and a model that is not
    // carried changes nothing.
    auto gap_leg = [](bool carried, uint64_t returns_at, uint64_t until, Status& last) {
        fused_distance::Leg leg;
        vision_speed_bench::Receiver cam;
        float f = 0, r = 0;
        for (uint64_t now = 200000; now <= 500000; now += 10000) leg.observePose(pose(now));
        assert(cam.observe(true, 500000, 400000, .2f, 0, .0004f, .0004f));
        assert(leg.start(20, .2f, false, 500000, cam));
        last = Status::RUNNING;
        for (uint64_t now = 502000; now <= until && last == Status::RUNNING; now += 2000) {
            leg.observePose(pose(now));
            fused_distance::Leg::ModelSample m;
            m.t_us = now; m.vx = .2f; m.vy = 0; m.sigma = .01f; m.carried = carried;
            leg.observeModel(m);
            const bool camera_on = now < 2500000 || (returns_at && now >= returns_at);
            if (camera_on && now % 100000 == 0)
                assert(cam.observe(true, now, now - 100000, .2f, 0, .0004f, .0004f));
            last = leg.update(now, cam, .002f, .2f, f, r);
        }
    };
    Status s;
    gap_leg(false, 3200000, 5000000, s);
    assert(s == Status::RUNNING);           // no model: the accelerometer carries 0.7 s, and the camera is taken again
    gap_leg(false, 0, 3500000, s);
    assert(s == Status::LOST_VELOCITY);     // but not more than 1 s
    gap_leg(true, 0, 3500000, s);
    assert(s == Status::RUNNING);           // a carried model holds it through a 1 s gap
    gap_leg(true, 0, 6000000, s);
    assert(s == Status::LOST_VELOCITY);     // but not 3 s without a camera
    gap_leg(true, 3600000, 7000000, s);
    assert(s == Status::RUNNING);           // the camera's return is accepted: blind never reaches 3 s
    puts("Fused DIST model-carried gap, its 3 s limit and the camera's return PASS");

    // Station-keeping. A hold in a current that pushes it right at 0.1 m/s^2: it
    // never ends on settling, pushes back left, and stays within 5 cm of its start
    // on both axes for 10 s. A plain 0 m leg in the same water ends REACHED.
    auto hold_in_current = [](bool hold, Status& last, float& worst, float& push) {
        fused_distance::Leg leg;
        vision_speed_bench::Receiver cam;
        float f = 0, r = 0, vx = 0, vy = 0, x = 0, y = 0;
        for (uint64_t now = 200000; now <= 500000; now += 10000) leg.observePose(pose(now));
        assert(cam.observe(true, 500000, 480000, 0, 0, .0004f, .0004f));
        assert(hold ? leg.startHold(.2f, 500000, cam) : leg.start(0, .2f, false, 500000, cam));
        assert(leg.holding() == hold);
        last = Status::RUNNING; worst = 0; push = 0;
        for (uint64_t now = 502000; now <= 10500000 && last == Status::RUNNING; now += 2000) {
            const float dt = .002f;
            vx += (f * 1.0f - .5f * vx) * dt;               // a full demand gives 1 m/s^2
            vy += (r * 1.0f + .1f - .5f * vy) * dt;
            x += vx * dt; y += vy * dt;
            leg.observePose(pose(now));
            if (now % 20000 == 0) assert(cam.observe(true, now, now - 20000, vx, vy, .0004f, .0004f));
            last = leg.update(now, cam, dt, .2f, f, r);
            if (now > 3000000) { worst = std::fmax(worst, std::hypot(x, y)); push += r * dt; }
        }
    };
    float worst = 0, push = 0;
    hold_in_current(true, s, worst, push);
    assert(s == Status::RUNNING);           // a hold runs for as long as the verb does
    assert(worst < .05f);                   // and keeps its point against the current
    assert(push < 0);                       // by pushing back against it
    hold_in_current(false, s, worst, push);
    assert(s == Status::REACHED);           // a 0 m leg is not a hold: it ends when settled
    puts("Fused HOLD keeps its point in a current and never ends on settling PASS");
}
