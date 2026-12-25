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
//    AHEAD    the hull goes on until `standoff` metres are left. Below zero it goes that far
//             past the thing: into a flare, through a gate, in one move that never slows for it.
//
//  A thing numbered KEEP_CLEAR_FROM or higher is never touched: a flight ahead curves round it.
//
//  TURN or ASIDE, alone or with AHEAD. TURN alone needs no floor speed. It is done when the
//  hull is there, slow, and the place is known well enough to say so; past a thing, when it is past.
// =============================================================================
#include "control/fused_distance.h"
#include "control/target_track.h"
#include "control/touch.h"

namespace target_leg {

enum : uint8_t { TURN = 1, ASIDE = 2, AHEAD = 4 };
inline bool allowed(int axes) {
    return axes == TURN || axes == ASIDE || axes == AHEAD || axes == (TURN | AHEAD) || axes == (ASIDE | AHEAD);
}
static constexpr uint8_t KEEP_CLEAR_FROM = 200;     // target_num from here on: what the hull must never touch
static constexpr float PAST_MAX = 3.0f;             // m: further on than this is another leg
inline bool allowed(int axes, float standoff) {     // past a thing only on a line that is kept to it
    return allowed(axes) && standoff >= -PAST_MAX && (standoff >= 0.0f || axes == (TURN | AHEAD) || axes == (ASIDE | AHEAD));
}

enum class Status : uint8_t { RUNNING, REACHED, NOT_SEEN, NO_SPEED };

// The nearest thing that must not be touched, from the hull; NaN for none. Never one that stands where the target does: Arati gives a
// thing another number when it stops being one to keep clear of, the old entry stays here, and the hull swam round the flare it was
// sent into for two minutes (simulated, 2026-12-26). Five sightings: a mark on a wall read as it once must not bend the way.
static constexpr float SAME_PLACE = 0.8f;           // m: how far apart two readings of one thing's place may be
inline void inTheWay(const target_track::Things& things, uint8_t target, float& north, float& east) {
    const target_track::Track* to = things.find(target);
    north = east = NAN;
    float nearest = INFINITY;
    for (unsigned i = 0; i < target_track::Things::KEPT; ++i) {
        const target_track::Track& t = things[i];
        if (!t.known() || t.name() < KEEP_CLEAR_FROM || t.name() == target || t.sightings() < 5 || t.range() >= nearest) continue;
        if (to && std::hypot(t.north() - to->north(), t.east() - to->east()) < SAME_PLACE) continue;
        north = t.north(); east = t.east(); nearest = t.range();
    }
}

class Controller {
public:
    static constexpr float FACING = 0.03f;          // rad: the bow is on it (a turn's own bar)
    static constexpr float ASIDE_M = 0.05f;         // the leg's own cross-track bar
    static constexpr float AHEAD_M = 0.10f;
    static constexpr float SLOW = 0.05f;            // m/s
    static constexpr float SETTLE_S = 0.4f;
    // Once it has been there, each second allows this much more, as at the end of a measured leg (fused_distance.h) and to the same
    // most: in a swell it stands over a drum all the time and is slow for 0.4 s only by luck. A ball was held 4 cm off the middle of
    // one after 5 s of it (simulated, 2026-12-26).
    static constexpr float EASE_M = fused_distance::Leg::EASE_MPS, EASE_M_MOST = 0.10f;
    static constexpr float EASE_SLOW = fused_distance::Leg::EASE_MPS2, EASE_SLOW_MOST = 0.15f;
    static constexpr float ROCKING_S = 1.0f;
    static constexpr float FIRST_S = 3.0f;          // to be seen, or seen again
    static constexpr float LOST_S = 5.0f;           // unseen for this long...
    static constexpr float IN_SIGHT = 2.5f;         // ...from as near as this, where it ought to be seen, or
    static constexpr float UNDER = 1.0f;            // m: stopping nearer than this the hull is over it, and the camera ahead past it
    static constexpr float LOST_OVER = 0.25f;       // m, over a thing: nearly the half of a drum
    // m, going past: a gate leaves the hull 0.59 m either side, and is no longer whole in the picture for its last 2.7 m, so its
    // place is as good there as the way since. Stopping short of it scores nothing.
    static constexpr float LOST_PAST = 0.4f;
    // Its direction known to no better than this: say so. Twice this is the half view of the camera ahead (29 degrees in water), so
    // from there on it may be passed unseen. A thing seen from the gate is flown to across the pool on what is remembered of it. At
    // 0.2 a blue flare 18 m back was given up 4.7 m short, and the camera finds one from 5.5 (simulated, 2026-12-26).
    static constexpr float LOST_SHARE = 0.27f;
    static constexpr float SURE_M = 0.06f;          // 1 sigma across the line of sight
    static constexpr float SURE_RANGE = 0.25f;      // of the range, before going AHEAD or ASIDE on it
    // m, stopping over a thing: from there the camera below looks, and it finds a drum 0.7 m off its middle at 1 m of height. The
    // camera ahead loses a drum 3.7 m before the hull is over it, 11 s of way: at half this it was given up 0.9 m short.
    static constexpr float SURE_OVER = 0.40f;
    // m: and given up only past this. Nothing better comes on the way there, and Arati looks a metre round about below.
    static constexpr float LOST_ABOVE = 1.0f;
    static constexpr float TOO_NEAR = 0.4f;         // m: a direction means nothing any more
    static constexpr float SLEW = 0.35f;            // rad/s: the heading asked for moves no faster
    // Going past: from here on the line is kept as it is. The bow is 0.35 m ahead of the middle, a
    // direction from half a metre swings with every box, and the camera soon sees only a part of the thing.
    static constexpr float LINE_AHEAD = 0.8f;       // m: steered at this far ahead on that line, so what is aside falls to a third each 0.8 m
    static constexpr float LINE_KEPT = 0.9f;        // m from the hull's middle
    // Round what must not be touched: its middle stays this far from the hull's. SAUVC's is 0.15 m wide and the hull 0.32 over
    // its roll pods, which leaves 0.4 m of water: a hull swings and a place errs.
    static constexpr float CLEAR_M = 0.65f, CLEAR_MORE = 0.10f, CLEAR_ENDS = 0.45f;     // aside; to spare; and beyond bow and stern
    // Bow first, for a flight that turns: it stands until the thing is this near to ahead, and swims freely from there. Flown
    // off sideways at 0.5 m/s with the bow still coming round at 30 degrees a second, no picture of the floor gave a speed
    // for a second, and the move was lost (simulated, 2026-12-25). The camera ahead then looks where the hull goes, too.
    static constexpr float BOW_STANDS = 1.0f, BOW_FREE = 0.35f;     // rad off the bow
    static constexpr float BOW_WAY = 0.35f;         // m ahead of the hull its goal may be until then: 0.4 m/s by the leg's own braking
    static constexpr float CLEAR_STOP = 0.9f;       // m before it: no nearer until the hull is aside of it
    static constexpr float RUN_ON = 0.6f;           // m: aimed so far beyond its end, the hull crosses it at speed
    static constexpr float STOPPED = 0.3f, STOPPED_S = 0.8f;      // of the speed asked for, this long at the thing: it stands in the way
    static constexpr float TOUCHING = 0.55f;        // m to the thing: from here the bow, 0.35 m ahead, may be at it

    bool start(uint8_t axes, float standoff, float speed, uint8_t name, float heading,
               fused_distance::Leg& leg, uint64_t now, const vision_speed_bench::Receiver& flow) {
        axes_ = axes; standoff_ = standoff; name_ = name; speed_ = speed; slow_ = 0;
        want_ = heading; course_ = heading;
        time_ = settled_ = left_ = been_ = 0;
        facing_ = 1.0f;
        on_ = touching_ = false;
        round_ = 0;
        jolt_.clear();
        flies_ = (axes & (ASIDE | AHEAD)) != 0;
        return !flies_ || leg.startAim(speed, now, flow, heading);
    }

    // Every tick, before `step`: the nearest thing that must not be touched, from the hull, north and east; NaN for none.
    void keepClear(float north, float east) { away_n_ = north; away_e_ = east; }
    // Every tick, before `step`: the hull's acceleration ahead, m/s^2.
    void feel(float ahead, float dt) { jolt_.add(ahead, dt); }
    // m/s lost at once while the bow was at the thing; 0 when it never was.
    float jolt() const { return touching_ ? jolt_.most() : 0.0f; }
    bool hit() const { return touching_ && (jolt_.felt() || slow_ > STOPPED_S); }

    // One tick. `heading` comes back as the heading to hold, `forward` and `right` as the hull's demand.
    Status step(const target_track::Track* seen, fused_distance::Leg& leg, uint64_t now,
                const vision_speed_bench::Receiver& flow, float yaw, float dt, float cap,
                float& heading, float& forward, float& right) {
        time_ += dt;
        heading = want_;
        forward = right = 0;
        if (standoff_ < 0.0f) return past(seen, leg, now, flow, yaw, dt, cap, heading, forward, right);
        const bool here = seen != nullptr;
        float off = 0, ahead = 0;
        bool sure = false, above = false;
        if (here) {
            const target_track::Track& t = *seen;
            const float n = t.north(), e = t.east(), r = t.range();
            const bool ranged = t.along() < std::fmax(SURE_RANGE * r, SURE_OVER);
            // From above it a thing lies in no direction: the bow stays as it was, and is not asked where it points.
            above = stopsOver() && r < UNDER;
            if ((axes_ & TURN) && r > TOO_NEAR && !above)
                want_ += clamp(angle(t.heading() - want_), SLEW * dt);
            // In the leg's frame, which is the heading it started on.
            const float c = std::cos(course_), s = std::sin(course_);
            const float x = c * n + s * e, y = c * e - s * n;
            if (ranged && (axes_ & AHEAD) && (axes_ & TURN)) {
                // Along the line of sight, wherever that points.
                const float left = r > TOO_NEAR ? 1.0f - standoff_ / r : 0.0f, on = left * (above ? 1.0f : bowFirst(t.heading() - yaw, std::fabs(left) * r));
                goTo(leg, x * on, y * on);
                ahead = left * r;
            } else if (ranged && flies_) {
                if (axes_ == (ASIDE | AHEAD)) goTo(leg, x - standoff_, y);
                else leg.aim((axes_ & AHEAD) != 0, x - standoff_, (axes_ & ASIDE) != 0, y);
                if (axes_ & AHEAD) ahead = x - standoff_;
                if (axes_ & ASIDE) off = y;
            }
            sure = above || (t.across() < std::fmax(stopsOver() ? SURE_OVER : SURE_M, FACING * r) && (!flies_ || ranged));
            left_ = std::fmax(std::fabs(ahead), std::fabs(off));
        }
        heading = want_;
        if (flies_ && leg.update(now, flow, dt, cap, forward, right) != fused_distance::Leg::Status::RUNNING) {
            forward = right = 0;
            return Status::NO_SPEED;
        }
        // Right above it nothing more is asked of its place: "across" the line of sight is no direction there, and the camera below looks.
        if (time_ > FIRST_S && (!here || (!above && lost(*seen, !(axes_ & AHEAD) || standoff_ >= UNDER, stopsOver() ? LOST_ABOVE : LOST_OVER)))) return Status::NOT_SEEN;
        // Where the bow points on the whole: a wave that rocks it is not a turn left undone.
        facing_ += (angle(want_ - yaw) - facing_) * dt / (ROCKING_S + dt);
        if (been_ > 0.0f || (here && sure && std::fabs(off) < ASIDE_M && std::fabs(ahead) < AHEAD_M)) been_ += dt;
        const float more = std::fmin(EASE_M * been_, EASE_M_MOST);
        const bool there = sure && std::fabs(off) < ASIDE_M + more && std::fabs(ahead) < AHEAD_M + more &&
            (!(axes_ & TURN) || stopsOver() || (std::fabs(facing_) < FACING && std::fabs(angle(seen->heading() - want_)) < FACING)) &&
            (!flies_ || leg.speed() < SLOW + std::fmin(EASE_SLOW * been_, EASE_SLOW_MOST));
        settled_ = there ? settled_ + dt : 0.0f;
        return settled_ >= SETTLE_S ? Status::REACHED : Status::RUNNING;
    }
    uint8_t name() const { return name_; }
    float left() const { return left_; }            // m still to go on the axis furthest out
    bool flies() const { return flies_; }

private:
    bool stopsOver() const { return (axes_ & AHEAD) && standoff_ < UNDER; }
    static bool lost(const target_track::Track& t, bool in_view, float over = LOST_OVER) {
        return t.age() > LOST_S && ((in_view && t.range() < IN_SIGHT) || t.across() > std::fmax(LOST_SHARE * t.range(), over));
    }
    // The share of a way of `far` metres that may be asked for while the thing is `off` radians from the bow.
    static float bowFirst(float off, float far) {
        const float free = (BOW_STANDS - std::fabs(angle(off))) / (BOW_STANDS - BOW_FREE);
        return free >= 1.0f ? 1.0f : std::fmin(1.0f, std::fmax(free, 0.0f) * BOW_WAY / std::fmax(far, 0.05f));
    }
    // To a point of the leg's frame, round what must not be touched when that stands on the way. The side is chosen once: the
    // one that is nearer to clear.
    void goTo(fused_distance::Leg& leg, float x, float y) {
        const float far = std::hypot(x, y);
        if (!std::isfinite(away_n_) || !std::isfinite(away_e_) || far < 0.05f) { round_ = 0; leg.aim(true, x, true, y); return; }
        const float c = std::cos(course_), s = std::sin(course_), ux = x / far, uy = y / far;
        const float ox = c * away_n_ + s * away_e_, oy = c * away_e_ - s * away_n_;
        const float along = ox * ux + oy * uy, side = ux * oy - uy * ox;          // of it, from the hull, on the way to the point
        if (along < -CLEAR_ENDS || along > far + CLEAR_ENDS || (!round_ && std::fabs(side) > CLEAR_M)) {
            round_ = 0;
            leg.aim(true, x, true, y);
            return;
        }
        if (!round_) round_ = side > 0 ? -1 : 1;
        const float aside = side + round_ * (CLEAR_M + CLEAR_MORE);               // to the line that passes it
        const float still = round_ * aside;                                      // how much of that is left to swim
        float on = std::fmax(along + CLEAR_ENDS, 0.0f) + RUN_ON;
        if (still > CLEAR_MORE) on = std::fmin(on, std::fmax(along - CLEAR_STOP, 0.0f));
        leg.aim(true, on * ux - aside * uy, true, on * uy + aside * ux);
    }
    // Into it or through it. The goal lies beyond the thing, so nothing on the way asks the hull to slow.
    Status past(const target_track::Track* seen, fused_distance::Leg& leg, uint64_t now,
                const vision_speed_bench::Receiver& flow, float yaw, float dt, float cap, float& heading, float& forward, float& right) {
        if (seen) {
            const float n = seen->north(), e = seen->east(), r = seen->range();
            const float c = std::cos(course_), s = std::sin(course_);
            const float x = c * n + s * e, y = c * e - s * n;
            const bool turns = (axes_ & TURN) != 0;
            const float ahead = turns ? r : x;               // to the thing, along the way it is gone to
            if (!on_ && ahead < LINE_KEPT && seen->along() < SURE_RANGE * std::fmax(r, 1.0f)) {
                on_ = true;
                way_n_ = turns ? n / r : c;
                way_e_ = turns ? e / r : s;
                const float run = ahead - standoff_ + RUN_ON;        // from here the goal stands still, beyond the end
                if (turns) leg.aim(true, x * run / r, true, y * run / r);
                else leg.aim(true, run, true, y);
            }
            if (!on_) {
                if (turns) want_ += clamp(angle(seen->heading() - want_), SLEW * dt);
                const float way = ahead - standoff_ + RUN_ON;
                const float on = way / std::fmax(ahead, 0.1f) * (turns ? bowFirst(seen->heading() - yaw, way) : 1.0f);
                if (turns) goTo(leg, x * on, y * on);
                else goTo(leg, std::fmin(way, LINE_AHEAD), y);      // onto its middle line first, then along it
                left_ = ahead - standoff_;
            } else {
                const float to = n * way_n_ + e * way_e_;
                left_ = to - standoff_;
                if (!touching_ && to < TOUCHING) { touching_ = true; jolt_.watch(); }
            }
        }
        heading = want_;
        if (leg.update(now, flow, dt, cap, forward, right) != fused_distance::Leg::Status::RUNNING) {
            forward = right = 0;
            return Status::NO_SPEED;
        }
        slow_ = touching_ && leg.speed() < STOPPED * speed_ ? slow_ + dt : 0.0f;
        if (on_ && (left_ <= 0.0f || slow_ > STOPPED_S)) return Status::REACHED;
        if (time_ > FIRST_S && (!seen || (!on_ && lost(*seen, false, LOST_PAST)))) return Status::NOT_SEEN;
        return Status::RUNNING;
    }
    static float angle(float a) { return std::remainder(a, 6.28318530718f); }
    static float clamp(float v, float l) { return std::fmax(-l, std::fmin(l, v)); }
    uint8_t axes_ = 0, name_ = 0;
    bool flies_ = false, on_ = false, touching_ = false;
    touch::Jolt jolt_;
    float speed_ = 0, slow_ = 0;
    float away_n_ = NAN, away_e_ = NAN;             // what is kept clear of, and the side it is passed on: 1 right, -1 left
    int round_ = 0;
    float way_n_ = 1, way_e_ = 0;                    // the line kept, once it is kept
    float standoff_ = 0, want_ = 0, course_ = 0, time_ = 0, settled_ = 0, been_ = 0, left_ = 0, facing_ = 0;
};

}  // namespace target_leg
