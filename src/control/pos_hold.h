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
//  - Sticks drive the hull. On release it brakes: the anchor follows the hull
//    until it is slower than SETTLE_SPEED (or BRAKE_MAX_S), then holds that
//    point, so it does not spring back to where the sticks were let go
//    (ArduSub's stopping point).
//  - The integrals, which carry the effort that cancels a current, are kept as
//    an earth-frame pair across stick nudges, heading changes and flow gaps.
//    ArduSub re-initialises its controller, so the hull drifts until they rebuild.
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
    static constexpr float SETTLE_SPEED = 0.05f;   // m/s: below this a brake becomes a hold
    static constexpr float BRAKE_MAX_S = 2.0f;
    static constexpr float SPEED_CAP = 0.2f;       // m/s: how fast it may return to its point

    bool enter(fused_distance::Leg& leg, uint64_t now, const vision_speed_bench::Receiver& flow) {
        north_ = east_ = 0;
        brake_s_ = 0;
        if (!leg.startHold(SPEED_CAP, now, flow)) return false;
        state_ = State::BRAKING;
        return true;
    }

    State state() const { return state_; }

    // `pilot_fwd`/`pilot_lat` are the sticks as demand (expo and PILOT_SPEED applied);
    // `stick_*` the raw sticks, to tell held from centred. `fwd`/`lat` come back as
    // the demand to fly: the pilot's, or the hold's.
    Event step(fused_distance::Leg& leg, uint64_t now, const vision_speed_bench::Receiver& flow,
               float dt, float cap, float stick_fwd, float stick_lat, float stick_yaw,
               float pilot_fwd, float pilot_lat, float& fwd, float& lat) {
        Event ev;
        fwd = pilot_fwd;
        lat = pilot_lat;
        const bool sticks = std::fabs(stick_fwd) > STICK_DEADBAND ||
                            std::fabs(stick_lat) > STICK_DEADBAND ||
                            std::fabs(stick_yaw) > STICK_DEADBAND;
        if (state_ == State::NO_FLOW) {
            if (sticks || !restart(leg, now, flow)) return ev;
            ev.regained = true;
        } else if (sticks) {
            if (state_ != State::PILOT) {
                leg.integralsEarth(north_, east_);
                state_ = State::PILOT;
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
        }
        float f = 0, r = 0;
        if (leg.update(now, flow, dt, cap, f, r) != fused_distance::Leg::Status::RUNNING) {
            leg.integralsEarth(north_, east_);
            state_ = State::NO_FLOW;
            ev.lost = true;
            ev.regained = false;
            return ev;
        }
        fwd = f;
        lat = r;
        if (state_ == State::BRAKING && (leg.speed() < SETTLE_SPEED || brake_s_ >= BRAKE_MAX_S))
            state_ = State::HOLDING;
        return ev;
    }

private:
    State state_ = State::NO_FLOW;
    float north_ = 0, east_ = 0, brake_s_ = 0;

    bool restart(fused_distance::Leg& leg, uint64_t now, const vision_speed_bench::Receiver& flow) {
        if (!leg.startHold(SPEED_CAP, now, flow)) return false;
        leg.setIntegralsEarth(north_, east_);
        state_ = State::BRAKING;
        brake_s_ = 0;
        return true;
    }
};

}  // namespace pos_hold
