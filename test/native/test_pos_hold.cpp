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
// Added with the hold-through-yaw change, bars written before the code:
//   - a 90 degree pilot yaw in a current keeps the point: within 2 cm of where
//     the turn began, during the turn and for 10 s after;
//   - re-entering (a move handing back to POS_HOLD) keeps the current's effort:
//     within 1 cm over 10 s, where a cold entry is worse;
//   - an attitude reset mid-hold re-takes the point within 0.1 s, within 2 cm;
//   - a demand under the stick deadband moves the held point at a proportional
//     speed (0.15 m for 0.03 over 5 s, within 20 %) and stays HOLDING;
//   - a 400 s hold re-takes its point silently when the distance budget is
//     spent: no "lost" event, within 5 cm of entry.
#include "control/pos_hold.h"
#include "control/hold_record.h"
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
    uint64_t period_us = 20000, age_us = 20000;   // the camera: how often, how late
    float variance = .0004f;                      // what each observation reports
    uint32_t generation = 0;
    fused_distance::Pose pose() const { return {now, now, 0, 0, hull.yaw, 0, 0, 0, generation}; }
    void warm() {
        for (uint64_t t = 200000; t <= now; t += 10000) leg.observePose({t, t, 0, 0, hull.yaw, 0, 0, 0, 0});
        float vx, vy; hull.body(vx, vy);
        assert(cam.observe(true, now, now - 20000, vx, vy, .0004f, .0004f));
    }
    // One 2 ms tick with the given sticks (raw, and as demand).
    pos_hold::Event tick(float sf = 0, float sl = 0, float sy = 0) {
        now += 2000;
        leg.observePose(pose());
        if (camera && now % period_us == 0) {
            float vx, vy; hull.body(vx, vy);
            assert(cam.observe(true, now, now - age_us, vx, vy, variance, variance));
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
    setvbuf(stdout, nullptr, _IONBF, 0);   // a failed bar still shows its number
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
        assert(back < .01f);                    // it brakes and holds where it stopped, no spring back
        assert(w < .05f);
    }
    {   // a pilot yaw in a current: the point is held through the turn
        Rig r; r.hull.cn = .1f; r.warm();
        assert(r.hold.enter(r.leg, r.now, r.cam));
        r.run(15);                              // the integral has built up against the current
        const float n0 = r.hull.n, e0 = r.hull.e;
        float w = 0;
        for (int i = 0; i < 1000; ++i) {        // the pilot yaws 90 degrees right over 2 s
            r.hull.yaw += 1.5708f / 1000;
            r.tick(0, 0, .5f);
            w = std::fmax(w, std::hypot(r.hull.n - n0, r.hull.e - e0));
            assert(r.hold.state() == State::HOLDING);
        }
        w = std::fmax(w, r.worst(10, n0, e0));
        printf("90 degree yaw in a current: worst %.3f m from where the turn began, turn and 10 s after\n",
               (double)w);
        assert(w < .02f);
    }
    {   // re-entry keeps the current's effort; a cold entry has to rebuild it
        Rig cold; cold.hull.cn = .1f; cold.warm();
        assert(cold.hold.enter(cold.leg, cold.now, cold.cam));
        const float w_cold = cold.worst(10, 0, 0);
        Rig r; r.hull.cn = .1f; r.warm();
        assert(r.hold.enter(r.leg, r.now, r.cam));
        r.run(15);
        assert(r.hold.enter(r.leg, r.now, r.cam));
        const float n0 = r.hull.n, e0 = r.hull.e;
        const float w = r.worst(10, n0, e0);
        printf("re-entry in a current: worst %.3f m over 10 s (cold entry %.3f m)\n", (double)w, (double)w_cold);
        assert(w < .01f && w < w_cold);
    }
    {   // an attitude reset: old headings are void, so the point is re-taken on
        // the first camera frame captured after it, and the hull barely moves
        Rig r; r.hull.cn = .1f; r.warm();
        assert(r.hold.enter(r.leg, r.now, r.cam));
        r.run(10);
        const float n0 = r.hull.n, e0 = r.hull.e;
        r.generation++;
        int lost_ticks = 0;
        float w = 0;
        for (int i = 0; i < 5000; ++i) {
            r.tick();
            lost_ticks += r.hold.state() == State::NO_FLOW;
            w = std::fmax(w, std::hypot(r.hull.n - n0, r.hull.e - e0));
        }
        printf("attitude reset mid-hold: %.3f s without the point, worst %.3f m over 10 s\n",
               lost_ticks * .002, (double)w);
        assert(lost_ticks * .002f < .1f && w < .02f && r.hold.state() == State::HOLDING);
    }
    {   // a long hold spends the distance budget and re-takes the point silently
        Rig r; r.hull.cn = .1f; r.warm();
        assert(r.hold.enter(r.leg, r.now, r.cam));
        r.run(5);
        bool lost = false;
        float w = 0;
        for (int i = 0; i < 200000; ++i) {     // 400 s
            lost |= r.tick().lost;
            w = std::fmax(w, std::hypot(r.hull.n, r.hull.e));
        }
        printf("400 s hold in a current: lost=%d, worst %.3f m from entry\n", (int)lost, (double)w);
        assert(!lost && w < .05f);
    }
    {   // a demand under the stick deadband moves the held point, not nothing:
        // a vision verb's last centimetres. 0.03 for 5 s moves the anchor
        // 0.03/0.05 * NUDGE_SPEED * 5 s = 0.15 m; the hull follows within 20 %,
        // stays HOLDING, and stays put when the demand ends.
        Rig r; r.hull.cn = .1f; r.warm();
        assert(r.hold.enter(r.leg, r.now, r.cam));
        r.run(10);
        const float n0 = r.hull.n;
        for (int i = 0; i < 2500; ++i) {
            r.tick(.03f);
            assert(r.hold.state() == State::HOLDING);
        }
        r.run(3);
        const float moved = r.hull.n - n0;
        const float w = r.worst(5, r.hull.n, r.hull.e);
        printf("nudge under the deadband: moved %.3f m (expected 0.150), then worst %.3f m over 5 s\n",
               (double)moved, (double)w);
        assert(std::fabs(moved - .15f) < .03f && w < .01f);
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
        // The return is a new origin, and says so: a mission must not take it
        // for the point it had, or for a camera-gap loss it did not have.
        assert(r.hold.reacquisitions() == 1 && r.hold.anchor() == 2);
        assert(r.hold.lastLoss() == fused_distance::Leg::Loss::CAMERA_GAP);
        // Sticks while it has no flow are the pilot's, unfiltered.
        r.camera = false;
        r.run(1.5f);
        assert(r.hold.state() == State::NO_FLOW);
        float fwd = 0, lat = 0;
        r.hold.step(r.leg, r.now + 2000, r.cam, .002f, .5f, .6f, 0, 0, .3f, 0, fwd, lat);
        assert(fwd == .3f && lat == 0);
    }
    {   // Wet timing, the owner's sensitivity sweep (2026-12-20): an observation
        // every 120 ms at 80 ms age, hull at rest, only the reported uncertainty
        // varied, 120 s. The displacement budget (5 cm) is spent sooner the
        // noisier the camera says it is; each time the point is re-taken. What
        // is checked is that the hold SAYS so: the anchor ID moves once per
        // re-take, the reacquisitions count them, the cause is the budget, and a
        // quiet camera keeps one anchor for the whole two minutes.
        const float sds[] = {.005f, .010f, .020f, .030f, .050f};
        for (float sd : sds) {
            Rig r; r.period_us = 120000; r.age_us = 80000; r.variance = sd * sd;
            r.now = 480000;                       // on the camera's grid
            r.warm();
            assert(r.hold.enter(r.leg, r.now, r.cam));
            const uint32_t a0 = r.hold.anchor();
            uint32_t changes = 0, last = a0;
            float first_loss = -1;
            for (int i = 0; i < 60000; ++i) {     // 120 s
                r.tick();
                if (r.hold.anchor() != last) {
                    ++changes;
                    last = r.hold.anchor();
                    if (first_loss < 0) first_loss = i * .002f;
                }
            }
            printf("wet timing, camera sd %.3f m/s: first re-take %s%.1f s, %u re-takes, cause %d, sigma now %.3f m\n",
                   (double)sd, first_loss < 0 ? "none " : "", first_loss < 0 ? 0.0 : (double)first_loss,
                   (unsigned)r.hold.reacquisitions(), (int)r.hold.lastLoss(), (double)r.leg.displacementSigma());
            assert(r.hold.reacquisitions() == changes);
            assert(r.hold.anchor() - a0 == changes);
            if (changes)
                assert(r.hold.lastLoss() == fused_distance::Leg::Loss::UNCERTAINTY);
            if (sd <= .005f) assert(changes == 0);
        }
    }
    {   // A path's endpoint: entered at 0.05 m/s without braking, the hold pulls
        // back to where it was entered; with braking, it holds where it stopped.
        float back[2];
        for (int b = 0; b < 2; ++b) {
            Rig r; r.hull.vn = .05f;
            r.warm();
            assert(r.hold.enter(r.leg, r.now, r.cam, b == 1));
            const float n0 = r.hull.n, e0 = r.hull.e;
            r.run(10.0f);
            back[b] = std::hypot(r.hull.n - n0, r.hull.e - e0);
        }
        printf("path endpoint at 0.05 m/s: %.3f m off without braking, %.3f m with\n",
               (double)back[0], (double)back[1]);
        assert(back[0] < .01f && back[1] > back[0]);
    }
    {   // The hold's record says when the point is only predicted (srot #227):
        // camera every 133 ms (7.5 Hz) staggered against 10 Hz reports, then
        // frozen for 1 s, then back. Every invocation is counted.
        Rig r; r.period_us = 132000; r.age_us = 40000;
        r.now = 528000;                        // on the camera's grid
        r.warm();
        assert(r.hold.enter(r.leg, r.now, r.cam, false));
        const uint32_t inv = r.hold.invocation();
        auto snap = [&] {
            hold_record::Snapshot s;
            s.kind = 2; s.invocation = r.hold.invocation(); s.anchor = r.hold.anchor();
            s.state = uint8_t(r.hold.state());
            s.holding = r.hold.state() == State::BRAKING || r.hold.state() == State::HOLDING;
            s.capture_us = r.leg.lastCaptureUs();
            return hold_record::evidence(s, r.now);
        };
        int observed = 0, predicted = 0;
        for (int i = 0; i < 1500; ++i) {       // 3 s with the camera
            r.tick();
            if (i % 50 == 0) (snap() == hold_record::Evidence::OBSERVED ? observed : predicted)++;
        }
        assert(observed == 30 && predicted == 0);
        r.camera = false;
        // Frozen: observed until the newest capture passes the settle age,
        // predicted while the leg runs on, unavailable once the hold is lost;
        // never observed again, and in that order.
        int phase = 0;                         // 0 observed, 1 predicted, 2 unavailable
        double predicted_s = 0;
        bool ordered = true;
        for (int i = 0; i < 500; ++i) {        // 1 s frozen
            r.tick();
            const auto e = snap();
            const int p = e == hold_record::Evidence::OBSERVED ? 0
                        : e == hold_record::Evidence::PREDICTED ? 1 : 2;
            if (p < phase) ordered = false;
            phase = p;
            if (p == 1) predicted_s += .002;
        }
        r.camera = true;
        for (int i = 0; i < 1500; ++i) r.tick();
        printf("record evidence: %d observed with the camera; frozen: predicted for %.3f s, then %s; %s after it returns\n",
               observed, predicted_s, phase == 2 ? "unavailable" : "NOT unavailable",
               snap() == hold_record::Evidence::OBSERVED ? "observed" : "NOT observed");
        assert(ordered && phase == 2 && predicted_s > .05);
        assert(snap() == hold_record::Evidence::OBSERVED);
        assert(r.hold.invocation() == inv);
        assert(r.hold.enter(r.leg, r.now, r.cam) && r.hold.invocation() == inv + 1);
    }
    puts("POS_HOLD: entry, current, push-and-hold, hold through yaw, re-entry carry, silent re-anchor, flow loss and return PASS");
}
