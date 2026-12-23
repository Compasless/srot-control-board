#pragma once
// =============================================================================
//  control/pos_hold — POS_HOLD's horizontal half: hold a point on the camera.
//
//  What a DVL gives ArduSub's POSHOLD, from the downward camera instead. Depth
//  and heading are the depth and attitude loops' (as in DEPTH_HOLD); this holds
//  the point over the floor, along and across, with fused_distance's station-
//  keeping leg. The shape follows ArduSub's mode_poshold.cpp and ArduCopter's
//  FlowHold, and goes past both where the chain allows:
//
//  - Entry is refused without fresh flow and a pose (ArduSub: position_ok()).
//  - The point is held through a pilot's turn: the leg's frame is fixed to the
//    earth, so the yaw stick turns the hull about the point. ArduSub does the
//    same; the earlier version of this dropped the hold while the stick yawed.
//  - A demand under the stick deadband moves the held point at a proportional
//    speed (NUDGE_SPEED at the deadband's edge), as other autopilots treat
//    every stick as a velocity on the point: a vision verb's last centimetres
//    are flown by the hold's loop, current and all, not dropped.
//  - Sticks drive the hull, on top of the effort that holds the current off: a
//    push goes where it points, and a vision verb closing on a target does not
//    settle to one side of it. On release it brakes: the anchor follows the hull
//    until it is slower than SETTLE_SPEED (or BRAKE_MAX_S), then holds that
//    point, so it does not spring back to where the sticks were let go
//    (ArduSub's stopping point).
//  - The integrals, which carry the effort that cancels a current, are kept as
//    an earth-frame pair across stick nudges, heading changes, flow gaps and
//    re-entries (a move handing back, a pause), for CARRY_S. A measured move
//    hands over its own. ArduSub re-initialises its controller, so the hull
//    drifts until they rebuild.
//  - A leg that ends with flow still fresh (an attitude reset, the distance
//    budget spent on a long hold) is re-taken in the same tick, with no gap in
//    the demand. It is a new point all the same: anchor() counts every origin,
//    reacquisitions() every one taken after a loss, lastLoss() why the last leg
//    ended, so a mission can tell a held point from a re-taken one (mav_stream
//    PH_V, PH_STAT).
//  - In a camera gap the board's learnt model carries the hold (up to 3 s, the
//    leg's own limit). Past that, the sticks are given back as in DEPTH_HOLD,
//    as FlowHold does below its quality floor, and the hold is taken again by
//    itself when flow returns. ArduSub hands the sticks over at once.
// =============================================================================
#include "control/fused_distance.h"
#include <cmath>
#include <cstdint>

namespace pos_hold {

enum class State : uint8_t { BRAKING = 0, HOLDING, PILOT, NO_FLOW };

struct Event {
    bool lost = false;      // flow went: the sticks are the pilot's, depth and heading held
    bool regained = false;  // flow came back: holding again
};

class Hold {
public:
    static constexpr float STICK_DEADBAND = 0.05f;
    static constexpr float SETTLE_SPEED = 0.02f;   // m/s: below this a brake becomes a hold (0.05 sprang back 1.4 cm)
    static constexpr float BRAKE_MAX_S = 2.0f;
    static constexpr float SPEED_CAP = 0.2f;       // m/s: how fast it may return to its point
    static constexpr uint64_t CARRY_US = 60000000; // the current's effort is kept this long
    static constexpr float NUDGE_FLOOR = 0.01f;    // below this a demand is noise
    static constexpr float NUDGE_SPEED = 0.05f;    // m/s the point moves at the deadband's edge

    // `brake` false: hold the point the hull is at now, as a path's endpoint,
    // instead of letting it ride the braking (the pilot's release, the default).
    bool enter(fused_distance::Leg& leg, uint64_t now, const vision_speed_bench::Receiver& flow,
               bool brake = true) {
        brake_ = brake;
        ++invocation_;
        reacquisitions_ = 0;
        last_loss_ = fused_distance::Leg::Loss::NONE;
        if (!restart(leg, now, flow)) {
            state_ = State::NO_FLOW;
            return false;
        }
        return true;
    }

    // A measured move's integrals, as the effort a hold after it starts with.
    void remember(const fused_distance::Leg& leg, uint64_t now) {
        leg.integralsEarth(north_, east_);
        carried_us_ = now;
    }

    // The effort that holds the current off, as the hull's demand at its heading now:
    // for a timed leg, which has no point to hold. False, and nothing, when none is known.
    bool carried(const fused_distance::Leg& leg, uint64_t now, float& fwd, float& lat) const {
        if (!carrying(now)) return false;
        leg.toBody(north_, east_, fwd, lat);
        return true;
    }

    State state() const { return state_; }
    uint32_t anchor() const { return anchor_; }
    // One per enter(): a timed HOLD and the pilot's POS_HOLD entered later are
    // different invocations even when their anchor numbers line up.
    uint32_t invocation() const { return invocation_; }
    uint32_t reacquisitions() const { return reacquisitions_; }
    fused_distance::Leg::Loss lastLoss() const { return last_loss_; }

    // `pilot_fwd`/`pilot_lat` are the sticks as demand (expo and PILOT_SPEED applied);
    // `stick_*` the raw sticks, to tell held from centred. `fwd`/`lat` come back as
    // the demand to fly: the pilot's, or the hold's.
    Event step(fused_distance::Leg& leg, uint64_t now, const vision_speed_bench::Receiver& flow,
               float dt, float cap, float stick_fwd, float stick_lat, float stick_yaw,
               float pilot_fwd, float pilot_lat, float& fwd, float& lat) {
        Event ev;
        fwd = pilot_fwd;
        lat = pilot_lat;
        (void)stick_yaw;   // a turn keeps the point: the leg's frame is the earth's
        const bool sticks = std::fabs(stick_fwd) > STICK_DEADBAND ||
                            std::fabs(stick_lat) > STICK_DEADBAND;
        if (state_ == State::NO_FLOW) {
            if (sticks || !restart(leg, now, flow)) return ev;
            ++reacquisitions_;
            ev.regained = true;
        } else if (sticks) {
            state_ = State::PILOT;
            brake_ = true;                     // a pilot's release rides the braking
            float f, r;
            if (carried(leg, now, f, r)) {
                fwd = std::fmax(-1.0f, std::fmin(1.0f, fwd + f));
                lat = std::fmax(-1.0f, std::fmin(1.0f, lat + r));
            }
            return ev;
        } else if (state_ == State::PILOT) {
            if (!restart(leg, now, flow)) {
                state_ = State::NO_FLOW;
                ev.lost = true;
                return ev;
            }
        }

        if (state_ == State::BRAKING) {
            leg.reanchor();
            brake_s_ += dt;
        } else {
            const float k = NUDGE_SPEED / STICK_DEADBAND * dt;
            const float nf = std::fabs(stick_fwd) > NUDGE_FLOOR ? stick_fwd : 0.0f;
            const float nl = std::fabs(stick_lat) > NUDGE_FLOOR ? stick_lat : 0.0f;
            if (nf != 0.0f || nl != 0.0f) leg.nudge(nf * k, nl * k);
        }
        float f = 0, r = 0;
        if (leg.update(now, flow, dt, cap, f, r) != fused_distance::Leg::Status::RUNNING &&
            !(note_loss(leg) && restart(leg, now, flow) && ++reacquisitions_ &&
              leg.update(now, flow, dt, cap, f, r) == fused_distance::Leg::Status::RUNNING)) {
            state_ = State::NO_FLOW;
            ev.lost = true;
            ev.regained = false;
            return ev;
        }
        remember(leg, now);
        fwd = f;
        lat = r;
        if (state_ == State::BRAKING && (leg.speed() < SETTLE_SPEED || brake_s_ >= BRAKE_MAX_S))
            state_ = State::HOLDING;
        return ev;
    }

private:
    State state_ = State::NO_FLOW;
    float north_ = 0, east_ = 0, brake_s_ = 0;
    uint64_t carried_us_ = 0;
    bool brake_ = true;
    uint32_t anchor_ = 0, reacquisitions_ = 0, invocation_ = 0;
    fused_distance::Leg::Loss last_loss_ = fused_distance::Leg::Loss::NONE;

    bool carrying(uint64_t now) const {
        return carried_us_ && now >= carried_us_ && now - carried_us_ <= CARRY_US;
    }

    bool note_loss(const fused_distance::Leg& leg) {
        last_loss_ = leg.loss();
        return true;
    }

    bool restart(fused_distance::Leg& leg, uint64_t now, const vision_speed_bench::Receiver& flow) {
        if (!leg.startHold(SPEED_CAP, now, flow)) return false;
        ++anchor_;
        if (carrying(now))
            leg.setIntegralsEarth(north_, east_);
        state_ = brake_ ? State::BRAKING : State::HOLDING;
        brake_s_ = 0;
        return true;
    }
};

}  // namespace pos_hold
