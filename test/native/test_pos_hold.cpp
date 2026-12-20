// POS_HOLD's horizontal half on a simulated hull: a body with linear drag in an
// earth-fixed current, a camera reporting body-frame velocity every 20 ms with
// 20 ms of latency, and a full demand giving 1 m/s^2. The bars were written
// before the first run:
//   - entry refused without flow;
//   - a hold in a 0.1 m/s^2 current stays within 5 cm once braked;
//   - after a 2 s stick push it holds where it stopped, not where it started;
//   - after a 90 degree heading change in that current, the carried integral
//     holds the new point within 5 cm from the start (no rebuild drift);
//   - a 5 s camera loss gives the sticks back, then holds again on its own.
#include "control/pos_hold.h"
#include <cassert>
#include <cmath>
#include <cstdio>

using pos_hold::Hold;
using pos_hold::State;

struct Hull {
    float n = 0, e = 0, vn = 0, ve = 0, yaw = 0;
    float cn = 0, ce = 0;          // current, as an acceleration, earth frame
    void step(float fwd, float lat, float dt) {
        const float c = std::cos(yaw), s = std::sin(yaw);
        const float an = c * fwd - s * lat, ae = s * fwd + c * lat;
        vn += (an + cn - .5f * vn) * dt;
        ve += (ae + ce - .5f * ve) * dt;
        n += vn * dt; e += ve * dt;
    }
    void body(float& vx, float& vy) const {
        const float c = std::cos(yaw), s = std::sin(yaw);
        vx = c * vn + s * ve; vy = -s * vn + c * ve;
    }
};

struct Rig {
    fused_distance::Leg leg;
    vision_speed_bench::Receiver cam;
    Hold hold;
    Hull hull;
    uint64_t now = 500000;
    bool camera = true;
    fused_distance::Pose pose() const { return {now, now, 0, 0, hull.yaw, 0, 0, 0, 0}; }
    void warm() {
        for (uint64_t t = 200000; t <= now; t += 10000) leg.observePose({t, t, 0, 0, hull.yaw, 0, 0, 0, 0});
        float vx, vy; hull.body(vx, vy);
        assert(cam.observe(true, now, now - 20000, vx, vy, .0004f, .0004f));
    }
    // One 2 ms tick with the given sticks (raw, and as demand).
    pos_hold::Event tick(float sf = 0, float sl = 0, float sy = 0) {
        now += 2000;
        leg.observePose(pose());
        if (camera && now % 20000 == 0) {
            float vx, vy; hull.body(vx, vy);
            assert(cam.observe(true, now, now - 20000, vx, vy, .0004f, .0004f));
        }
        float fwd = 0, lat = 0;
        const auto ev = hold.step(leg, now, cam, .002f, .5f, sf, sl, sy, sf * .5f, sl * .5f, fwd, lat);
        hull.step(fwd, lat, .002f);
        return ev;
    }
    void run(float seconds, float sf = 0, float sl = 0, float sy = 0) {
        for (int i = 0; i < int(seconds / .002f); ++i) tick(sf, sl, sy);
    }
    float worst(float seconds, float n0, float e0) {
        float w = 0;
        for (int i = 0; i < int(seconds / .002f); ++i) {
            tick();
            w = std::fmax(w, std::hypot(hull.n - n0, hull.e - e0));
        }
        return w;
    }
};

int main() {
    {   // no flow, no entry
        Rig r;
        for (uint64_t t = 200000; t <= r.now; t += 10000) r.leg.observePose(r.pose());
        assert(!r.hold.enter(r.leg, r.now, r.cam));
    }
    {   // a hold in a current
        Rig r; r.hull.cn = .1f; r.warm();
        assert(r.hold.enter(r.leg, r.now, r.cam));
        r.run(5);
        assert(r.hold.state() == State::HOLDING);
        const float w = r.worst(20, 0, 0);
        printf("hold in a 0.1 m/s^2 current: worst %.3f m from entry over 20 s\n", (double)w);
        assert(w < .05f);
    }
    {   // a stick push, then hold where it stopped
        Rig r; r.warm();
        assert(r.hold.enter(r.leg, r.now, r.cam));
        r.run(1);
        r.run(2, .6f);
        assert(r.hold.state() == State::PILOT);
        const float released = r.hull.n;
        float back = 0;                         // the most it moves back toward the release point
        float far = released;
        for (int i = 0; i < 1500; ++i) {
            r.tick();
            far = std::fmax(far, r.hull.n);
            back = std::fmax(back, far - r.hull.n);
        }
        assert(r.hold.state() == State::HOLDING);
        const float n0 = r.hull.n, e0 = r.hull.e;
        assert(n0 > .3f);                       // it moved, and was not pulled back
        const float w = r.worst(10, n0, e0);
        printf("after a push: released at %.2f m, stopped at %.2f m, moved back %.3f m; held at %.2f m, worst %.3f m over 10 s\n",
               (double)released, (double)far, (double)back, (double)n0, (double)w);
        assert(back < .03f);                    // it brakes and holds where it stopped, no spring back
        assert(w < .05f);
    }
    {   // a heading change in a current: the integral comes along, rotated
        Rig r; r.hull.cn = .1f; r.warm();
        assert(r.hold.enter(r.leg, r.now, r.cam));
        r.run(15);                              // the integral has built up against the current
        for (int i = 0; i < 1000; ++i) {        // the pilot yaws 90 degrees right over 2 s
            r.hull.yaw += 1.5708f / 1000;
            r.tick(0, 0, .5f);
        }
        assert(r.hold.state() == State::PILOT);
        r.tick();
        const float n0 = r.hull.n, e0 = r.hull.e;
        const float w = r.worst(10, n0, e0);
        printf("after a 90 degree yaw in a current: worst %.3f m over 10 s\n", (double)w);
        assert(w < .05f);
    }
    {   // a camera loss longer than the model may carry, then its return
        Rig r; r.warm();
        assert(r.hold.enter(r.leg, r.now, r.cam));
        r.run(2);
        r.camera = false;
        bool lost = false, regained = false;
        for (int i = 0; i < 2500; ++i) lost |= r.tick().lost;
        assert(lost && r.hold.state() == State::NO_FLOW);
        r.camera = true;
        for (int i = 0; i < 1500; ++i) regained |= r.tick().regained;
        assert(regained && r.hold.state() == State::HOLDING);
        // Sticks while it has no flow are the pilot's, unfiltered.
        r.camera = false;
        r.run(1.5f);
        assert(r.hold.state() == State::NO_FLOW);
        float fwd = 0, lat = 0;
        r.hold.step(r.leg, r.now + 2000, r.cam, .002f, .5f, .6f, 0, 0, .3f, 0, fwd, lat);
        assert(fwd == .3f && lat == 0);
    }
    puts("POS_HOLD: entry, current, push-and-hold, yaw with carried integral, flow loss and return PASS");
}
