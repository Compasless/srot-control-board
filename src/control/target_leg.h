#pragma once
// =============================================================================
//  control/target_leg — fly to where a seen thing stands (SROT_MOVE type 11).
//
//  The place comes from target_track.h; the hull is flown to it by the same leg that
//  holds a point (fused_distance.h), so a current does not carry it, a wave does not
//  start it hunting, and a picture missed changes nothing. Three things may be asked:
//
//    TURN     the bow points at it;
//    ASIDE    the hull moves sideways, its heading held, until the thing is straight ahead;
//    AHEAD    the hull goes on until `standoff` metres are left.
//
//  TURN or ASIDE, alone or with AHEAD. TURN alone needs no floor speed. It is done when the
//  hull is there, slow, and the place is known well enough to say so.
// =============================================================================
#include "control/fused_distance.h"
#include "control/target_track.h"

namespace target_leg {

enum : uint8_t { TURN = 1, ASIDE = 2, AHEAD = 4 };
inline bool allowed(int axes) {
    return axes == TURN || axes == ASIDE || axes == AHEAD || axes == (TURN | AHEAD) || axes == (ASIDE | AHEAD);
}

enum class Status : uint8_t { RUNNING, REACHED, NOT_SEEN, NO_SPEED };

class Controller {
public:
    static constexpr float FACING = 0.03f;          // rad: the bow is on it (a turn's own bar)
    static constexpr float ASIDE_M = 0.05f;         // the leg's own cross-track bar
    static constexpr float AHEAD_M = 0.10f;
    static constexpr float SLOW = 0.05f;            // m/s
    static constexpr float SETTLE_S = 0.4f;
    static constexpr float ROCKING_S = 1.0f;
    static constexpr float FIRST_S = 3.0f;          // to be seen at all
    static constexpr float LOST_S = 5.0f;           // unseen for this long: say so
    static constexpr float SURE_M = 0.06f;          // 1 sigma across the line of sight
    static constexpr float SURE_RANGE = 0.25f;      // of the range, before going AHEAD or ASIDE on it
    static constexpr float TOO_NEAR = 0.4f;         // m: a direction means nothing any more
    static constexpr float SLEW = 0.35f;            // rad/s: the heading asked for moves no faster

    bool start(uint8_t axes, float standoff, float speed, uint8_t name, float heading,
               fused_distance::Leg& leg, uint64_t now, const vision_speed_bench::Receiver& flow) {
        axes_ = axes; standoff_ = standoff; name_ = name;
        want_ = heading; course_ = heading;
        time_ = settled_ = left_ = 0;
        facing_ = 1.0f;
        flies_ = (axes & (ASIDE | AHEAD)) != 0;
        return !flies_ || leg.startAim(speed, now, flow, heading);
    }

    // One tick. `heading` comes back as the heading to hold, `forward` and `right` as the hull's demand.
    Status step(const target_track::Track* seen, fused_distance::Leg& leg, uint64_t now,
                const vision_speed_bench::Receiver& flow, float yaw, float dt, float cap,
                float& heading, float& forward, float& right) {
        time_ += dt;
        heading = want_;
        forward = right = 0;
        const bool here = seen != nullptr;
        float off = 0, ahead = 0;
        bool sure = false;
        if (here) {
            const target_track::Track& t = *seen;
            const float n = t.north(), e = t.east(), r = t.range();
            const bool ranged = t.along() < SURE_RANGE * r;
            if ((axes_ & TURN) && r > TOO_NEAR)
                want_ += clamp(angle(t.heading() - want_), SLEW * dt);
            // In the leg's frame, which is the heading it started on.
            const float c = std::cos(course_), s = std::sin(course_);
            const float x = c * n + s * e, y = c * e - s * n;
            if (ranged && (axes_ & AHEAD) && (axes_ & TURN)) {
                // Along the line of sight, wherever that points.
                const float left = r > TOO_NEAR ? 1.0f - standoff_ / r : 0.0f;
                leg.aim(true, x * left, true, y * left);
                ahead = left * r;
            } else if (ranged && flies_) {
                leg.aim((axes_ & AHEAD) != 0, x - standoff_, (axes_ & ASIDE) != 0, y);
                if (axes_ & AHEAD) ahead = x - standoff_;
                if (axes_ & ASIDE) off = y;
            }
            sure = t.across() < std::fmax(SURE_M, FACING * r) && (!flies_ || ranged);
            left_ = std::fmax(std::fabs(ahead), std::fabs(off));
        }
        heading = want_;
        if (flies_ && leg.update(now, flow, dt, cap, forward, right) != fused_distance::Leg::Status::RUNNING) {
            forward = right = 0;
            return Status::NO_SPEED;
        }
        if (!here ? time_ > FIRST_S : seen->age() > LOST_S) return Status::NOT_SEEN;
        // Where the bow points on the whole: a wave that rocks it is not a turn left undone.
        facing_ += (angle(want_ - yaw) - facing_) * dt / (ROCKING_S + dt);
        const bool there = sure && std::fabs(off) < ASIDE_M && std::fabs(ahead) < AHEAD_M &&
            (!(axes_ & TURN) || (std::fabs(facing_) < FACING && std::fabs(angle(seen->heading() - want_)) < FACING)) &&
            (!flies_ || leg.speed() < SLOW);
        settled_ = there ? settled_ + dt : 0.0f;
        return settled_ >= SETTLE_S ? Status::REACHED : Status::RUNNING;
    }
    uint8_t name() const { return name_; }
    float left() const { return left_; }            // m still to go on the axis furthest out
    bool flies() const { return flies_; }

private:
    static float angle(float a) { return std::remainder(a, 6.28318530718f); }
    static float clamp(float v, float l) { return std::fmax(-l, std::fmin(l, v)); }
    uint8_t axes_ = 0, name_ = 0;
    bool flies_ = false;
    float standoff_ = 0, want_ = 0, course_ = 0, time_ = 0, settled_ = 0, left_ = 0, facing_ = 0;
};

}  // namespace target_leg
