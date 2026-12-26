#pragma once
// =============================================================================
//  control/path_leg — swim a drawn line (SROT_MOVE type 12), in the plane or in depth too.
//
//  The points come over the standard mission protocol (comms/mission.h), metres ahead and to the right of where the
//  hull is when it begins, on the heading it is held at then. One smooth curve goes through every one of them:
//  centripetal Catmull-Rom, which has no loops or cusps between points (Yuksel et al. 2011). A point runs along it
//  and the leg that holds a point holds the hull on that one (fused_distance.h), with the point's own speed fed
//  forward, so a current does not bend the line and a bend is not cut.
//
//  How fast is settled before it starts, for the whole line: slow enough in a bend for the hull's sideways push and
//  its turn, on a slope for its depth loop, and braked in time for each and for the end. It is a line and not a
//  timetable: when the hull falls behind, the point waits for it.
//
//  It is swum as it was drawn, whatever stands on it, unless it was asked to keep clear: then it bows round what must not be
//  touched (target_leg.h, KEEP_CLEAR_FROM) and comes back to itself.
// =============================================================================
#include "control/fused_distance.h"

namespace path_leg {

static constexpr unsigned MOST = 32;                // points
static constexpr unsigned STEPS = 8;                // the pieces a stretch between two points is measured in
static constexpr float LONGEST = 100.0f;            // m

enum class Heading : uint8_t { HELD = 0, ALONG = 1, GIVEN = 2 };

struct Points {
    uint8_t n = 0;
    float ahead[MOST]{}, right[MOST]{};             // m from the start, on its heading
    float depth[MOST]{};                            // m under the surface; NaN: as deep as the point before
    float heading[MOST]{};                          // rad from the start's, clockwise (Heading::GIVEN); NaN: as the point before
    float speed[MOST]{};                            // m/s at most on the way to it; 0: the line's own
};

// What the hull can follow. Chosen from the leg's own limits, not from the line.
struct Limits {
    float accel = 0.15f;            // m/s^2 along the line: the camera reads a hull that pulls away gently (estimated_leg.h)
    float across = 0.10f;           // m/s^2 to the side in a bend
    float turn = 0.50f;             // rad/s of the bow, when it follows the line
    float sink = 0.15f;             // m/s
    float stop = 0.05f;             // m/s^2 into the end, over its last LAST metres
};

class Line {
public:
    static constexpr float LAST = 1.5f;         // m
    struct At { float ahead, right, depth, course, heading, v_ahead, v_right; };

    // The points, to be filled before `make`: they are kept here and nowhere else, the board has 2 kB of memory to spare.
    Points& points() { n_ = 0; return p_; }
    // False for a line nobody can swim: no points, one on another, a number that is none, too long.
    bool make(float depth0, float speed, Heading how, const Limits& lim) {
        n_ = 0; s_ = v_ = 0; how_ = how; lim_ = lim; speed_ = speed; depth0_ = depth0; at_stretch_ = -1;
        if (!p_.n || p_.n > MOST || !(speed > 0.0f) || !std::isfinite(depth0)) return false;
        for (int i = 0; i < p_.n; ++i) {
            if (!std::isfinite(p_.depth[i])) p_.depth[i] = c(2, i);
            if (!std::isfinite(p_.heading[i])) p_.heading[i] = bow(i);
            if (!std::isfinite(p_.ahead[i]) || !std::isfinite(p_.right[i]) || !std::isfinite(p_.heading[i])) return false;
            if (std::hypot(std::hypot(c(0, i + 1) - c(0, i), c(1, i + 1) - c(1, i)), c(2, i + 1) - c(2, i)) < 0.05f) return false;
        }
        n_ = p_.n;
        // Every piece of every stretch: how far along it is, and how fast the hull may be there. Twice over the line: first how long it is.
        float whole = 0;
        for (int pass = 0; pass < 2; ++pass) {
            float a[3], b[3], far = 0;
            point(0, 0, a);
            for (unsigned k = 1; k <= pieces(); ++k) {
                point((k - 1) / STEPS, float((k - 1) % STEPS + 1) / STEPS, b);
                far += std::sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1]) + (b[2] - a[2]) * (b[2] - a[2]));
                for (int q = 0; q < 3; ++q) a[q] = b[q];
                if (pass) far_[k] = uint16_t(std::fmin(65535.0f, far / unit_ + 0.5f));
            }
            if (!pass) { whole = far; unit_ = whole / 65535.0f; }
        }
        far_[0] = 0; far_[pieces()] = 65535;
        if (!(whole <= LONGEST)) { n_ = 0; return false; }
        float next = 0;
        for (unsigned k = pieces() + 1; k-- > 0;) {             // braked in time for what comes
            const float brakes = k == pieces() ? 0 : std::sqrt(next * next + 2 * (length() - far(k) < LAST ? lim_.stop : lim_.accel) * (far(k + 1) - far(k)));
            next = k == pieces() ? 0 : std::fmin(fastest(k), brakes);
            top_[k] = uint16_t(1e4f * std::fmin(next, 6.0f));
        }
        return true;
    }
    float length() const { return n_ ? 65535.0f * unit_ : 0.0f; }
    float gone() const { return s_; }
    float left() const { return length() - s_; }
    bool done() const { return s_ >= length() - 1e-4f; }
    // The first place from `from` on that is nearer than `within` to a thing, and nearest to it there. False: it passes nowhere near.
    bool meets(float x, float y, float within, float from, float& where) const {
        float best = within;
        bool met = false;
        for (unsigned k = piece(from > 0 ? from : 0); k <= pieces(); ++k) {
            float p[3];
            point(k == pieces() ? n_ - 1 : k / STEPS, k == pieces() ? 1.0f : float(k % STEPS) / STEPS, p);
            const float d = std::hypot(p[0] - x, p[1] - y);
            if (d < best) { best = d; where = far(k); met = true; }
            else if (met && d > within) break;
        }
        return met;
    }
    // One tick. `ease` 1 runs on, 0 stands and waits.
    void run(float dt, float ease) {
        const unsigned k = piece(s_);
        const float in = far(k + 1) - far(k), part = in > 0 ? (s_ - far(k)) / in : 0;
        // Between two pieces as the brakes have it: the square of the speed goes with the way.
        const float a = 1e-4f * top_[k], b = 1e-4f * top_[k + 1];
        const float most = std::sqrt(a * a + (b * b - a * a) * part) * ease;
        v_ = most > v_ ? std::fmin(most, v_ + lim_.accel * dt) : std::fmax(most, v_ - 3 * lim_.accel * dt);
        s_ = std::fmin(length(), s_ + std::fmax(v_, ease > 0.5f ? 0.01f : 0.0f) * dt);
    }
    At at() const { return at(s_); }
    // Where the point will be in so many seconds: the speed it has there is asked for now, for the thrust comes late.
    At soon(float seconds) const { return at(std::fmin(length(), s_ + v_ * seconds)); }
    At at(float s) const {
        const unsigned k = piece(s);
        const float in = far(k + 1) - far(k), part = in > 0 ? (s - far(k)) / in : 0;
        const unsigned i = k / STEPS;
        const float u = (k % STEPS + part) / STEPS;
        float p[3], d[3], dd[3];
        point(i, u, p); slope(i, u, d, dd);
        const float flat = std::hypot(d[0], d[1]), all = std::hypot(flat, d[2]);
        At a;
        a.ahead = p[0]; a.right = p[1]; a.depth = p[2];
        a.course = flat > 1e-3f ? std::atan2(d[1], d[0]) : NAN;             // straight down there is none
        a.heading = bow(i) + std::remainder(bow(i + 1) - bow(i), 6.28318530718f) * u;
        const float v = s >= length() - 1e-4f ? 0.0f : v_;
        a.v_ahead = all > 0 ? v * d[0] / all : 0; a.v_right = all > 0 ? v * d[1] / all : 0;
        return a;
    }

private:
    unsigned pieces() const { return n_ * STEPS; }
    float far(unsigned k) const { return unit_ * far_[k]; }
    unsigned piece(float s) const {
        unsigned lo = 0, hi = pieces();
        while (hi - lo > 1) { const unsigned m = (lo + hi) / 2; (far(m) <= s ? lo : hi) = m; }
        return lo;
    }
    float bow(int i) const { return how_ != Heading::GIVEN || i <= 0 ? 0.0f : p_.heading[i - 1]; }
    // Point i, the hull's own place 0; beyond the ends the line goes on straight.
    float c(int axis, int i) const {
        if (i < 0) return 2 * c(axis, 0) - c(axis, 1);
        if (n_ && i > int(n_)) return 2 * c(axis, n_) - c(axis, n_ - 1);
        if (!i) return axis == 2 ? depth0_ : 0.0f;
        return axis == 0 ? p_.ahead[i - 1] : axis == 1 ? p_.right[i - 1] : p_.depth[i - 1];
    }
    float apart(int i) const {                       // centripetal: the root of the way between two points
        const float a = c(0, i + 1) - c(0, i), b = c(1, i + 1) - c(1, i), d = c(2, i + 1) - c(2, i);
        return std::fmax(std::sqrt(std::sqrt(a * a + b * b + d * d)), 1e-3f);
    }
    // The ends of stretch i and the slopes there, worked out once while the point is on it.
    void stretch(int i) const {
        if (i == at_stretch_) return;
        at_stretch_ = i;
        const float t0 = apart(i - 1), t1 = apart(i), t2 = apart(i + 1);
        for (int k = 0; k < 3; ++k) {
            const float a = c(k, i - 1), p1 = c(k, i), p2 = c(k, i + 1), b = c(k, i + 2);
            p1_[k] = p1; p2_[k] = p2;
            m1_[k] = t1 * ((p1 - a) / t0 - (p2 - a) / (t0 + t1) + (p2 - p1) / t1);
            m2_[k] = t1 * ((p2 - p1) / t1 - (b - p1) / (t1 + t2) + (b - p2) / t2);
        }
    }
    void point(unsigned i, float u, float out[3]) const {
        stretch(int(i));
        const float u2 = u * u, u3 = u2 * u;
        for (int k = 0; k < 3; ++k)
            out[k] = (2 * u3 - 3 * u2 + 1) * p1_[k] + (u3 - 2 * u2 + u) * m1_[k] + (3 * u2 - 2 * u3) * p2_[k] + (u3 - u2) * m2_[k];
    }
    void slope(unsigned i, float u, float d[3], float dd[3]) const {
        stretch(int(i));
        for (int k = 0; k < 3; ++k) {
            d[k] = (6 * u * u - 6 * u) * (p1_[k] - p2_[k]) + (3 * u * u - 4 * u + 1) * m1_[k] + (3 * u * u - 2 * u) * m2_[k];
            dd[k] = (12 * u - 6) * (p1_[k] - p2_[k]) + (6 * u - 4) * m1_[k] + (6 * u - 2) * m2_[k];
        }
    }
    float slow(unsigned i) const { return p_.speed[i] > 0 ? p_.speed[i] : INFINITY; }
    float fastest(unsigned k) const {
        const unsigned i = k / STEPS;
        const float u = float(k % STEPS) / STEPS;
        float d[3], dd[3];
        slope(i, u, d, dd);
        const float flat = std::hypot(d[0], d[1]), all = std::hypot(flat, d[2]);
        float v = std::fmin(speed_, slow(i));
        if (i && k == i * STEPS) v = std::fmin(v, slow(i - 1));         // a point belongs to both its stretches
        if (!(all > 1e-4f)) return v;
        if (std::fabs(d[2]) > 1e-4f) v = std::fmin(v, lim_.sink * all / std::fabs(d[2]));
        if (flat > 0.05f * all) {
            const float bend = std::fabs(d[0] * dd[1] - d[1] * dd[0]) / (flat * flat * flat);       // 1/m
            if (bend > 1e-3f) {
                v = std::fmin(v, std::sqrt(lim_.across / bend));
                if (how_ == Heading::ALONG) v = std::fmin(v, lim_.turn / bend);
            }
        }
        if (how_ == Heading::GIVEN) {
            const float turns = std::fabs(std::remainder(bow(i + 1) - bow(i), 6.28318530718f));
            const float way = far((i + 1) * STEPS) - far(i * STEPS);
            if (turns > 1e-3f && way > 0) v = std::fmin(v, lim_.turn * way / turns);
        }
        return std::fmax(v, 0.03f);
    }
    unsigned n_ = 0;
    Heading how_ = Heading::HELD;
    Limits lim_;
    Points p_;
    float speed_ = 0, s_ = 0, v_ = 0, depth0_ = 0;
    float unit_ = 0;                                // m: a step of far_
    uint16_t far_[MOST * STEPS + 1]{}, top_[MOST * STEPS + 1]{};        // steps of the line's length; 1e-4 m/s
    mutable int at_stretch_ = -1;
    mutable float p1_[3]{}, m1_[3]{}, p2_[3]{}, m2_[3]{};
};

enum class Status : uint8_t { RUNNING, REACHED, NO_SPEED };

class Controller {
public:
    static constexpr float NEAR = 0.03f, SLOW = 0.05f, SETTLE_S = 0.4f;         // it is there
    static constexpr float EASE_M = fused_distance::Leg::EASE_MPS, EASE_SLOW = fused_distance::Leg::EASE_MPS2;     // and in a swell, by and by
    static constexpr float WAITS = 0.15f, STANDS = 0.45f;                       // m behind: the point begins to wait, and stands
    static constexpr float SLEW = 0.6f;                                         // rad/s: the heading asked for

    // How it goes round a thing: middle to middle, over so much of the line before and after, moved aside no faster than this.
    static constexpr float CLEAR_M = 0.80f, ROUND_M = 2.0f, ASIDE_MPS = 0.30f;
    static constexpr float ROUND_EASE = 0.75f, PLACE_S = 0.7f;      // of its speed on the way round; s, over which its place is averaged

    Points& points() { return line_.points(); }
    // The points are in `points()` already.
    bool start(Heading how, float speed, float heading, float depth, fused_distance::Leg& leg, uint64_t now,
               const vision_speed_bench::Receiver& flow, bool clear = false, const Limits& lim = Limits{}) {
        if (!line_.make(depth, speed, how, lim)) return false;
        how_ = how; course_ = want_ = heading; settled_ = been_ = 0;
        last_ahead_ = last_right_ = off_x_ = off_y_ = 0;
        away_n_ = away_e_ = NAN;
        clear_ = clear; met_ = known_ = false; side_ = 0;
        worst_ = 0;
        if (!leg.startAim(speed + CATCH_UP, now, flow, heading)) return false;
        leg.goBlindFor(BLIND_US);
        return true;
    }
    // Every tick, before `step`: the nearest thing that must not be touched, from the hull, north and east; NaN for none.
    void keepClear(float north, float east) { away_n_ = north; away_e_ = east; }
    // One tick: the heading and the depth to hold, and the hull's demand.
    Status step(fused_distance::Leg& leg, uint64_t now, const vision_speed_bench::Receiver& flow, float dt, float cap,
                float& heading, float& depth, float& forward, float& right) {
        const float off = leg.shortOf();
        if (off > worst_) worst_ = off;
        const float ease = off <= WAITS ? 1.0f : off >= STANDS ? 0.0f : (STANDS - off) / (STANDS - WAITS);
        line_.run(dt, met_ && std::fabs(line_.gone() - at_) < ROUND_M ? ease * ROUND_EASE : ease);
        const Line::At a = line_.at();
        const Line::At next = line_.soon(LEAD_S);
        const float was_x = off_x_, was_y = off_y_;
        if (clear_) goRound(leg, a, dt);
        const float per_s = dt > 0 ? 1 / dt : 0;
        const float x = a.ahead + off_x_, y = a.right + off_y_;
        leg.chase(x - last_ahead_, y - last_right_, next.v_ahead + per_s * (off_x_ - was_x), next.v_right + per_s * (off_y_ - was_y));
        last_ahead_ = x; last_right_ = y;
        depth = a.depth;
        const float to = how_ == Heading::HELD ? course_ : how_ == Heading::GIVEN ? course_ + next.heading
                       : std::isfinite(next.course) ? course_ + next.course : want_;
        const float turn = std::remainder(to - want_, 6.28318530718f);
        want_ += std::fmax(-SLEW * dt, std::fmin(SLEW * dt, turn));
        heading = want_;
        if (leg.update(now, flow, dt, cap, forward, right) != fused_distance::Leg::Status::RUNNING) {
            forward = right = 0;
            return Status::NO_SPEED;
        }
        if (line_.done() && (been_ > 0 || leg.shortOf() < NEAR)) been_ += dt;
        const bool there = line_.done() && leg.shortOf() < NEAR + std::fmin(EASE_M * been_, 0.10f) &&
                           leg.speed() < SLOW + std::fmin(EASE_SLOW * been_, 0.15f);
        settled_ = there ? settled_ + dt : 0.0f;
        return settled_ >= SETTLE_S ? Status::REACHED : Status::RUNNING;
    }
    float length() const { return line_.length(); }
    float left() const { return line_.left(); }
    float worst() const { return worst_; }          // m: the furthest the hull was from the running point

private:
    // s: thrust 0.15 late, a floor speed 0.18 old and the speed loop's own quarter. Swept over 60 lines from 0 to 0.9 s: 8.5 cm off
    // the line at 95 % without it, 5.1 at 0.6, 5.8 at 0.75 (test_path_leg.cpp).
    static constexpr float LEAD_S = 0.55f;
    // Without the floor's speed it goes on by the learnt model: 15 s of it are 0.28 m off in the median, 0.65 in 95 of 100 (arati_sim
    // tools/fly_blind.py). Longer, and the line is given up where the hull thinks it is. With no model learnt it is a second, as ever.
    static constexpr uint64_t BLIND_US = 15000000;
    static constexpr float CATCH_UP = 0.10f;        // m/s it may be faster than the point
    void goRound(const fused_distance::Leg& leg, const Line::At& a, float dt) {
        if (std::isfinite(away_n_) && std::isfinite(away_e_)) {
            float x, y;
            leg.fromPoint(x, y);
            const float c = std::cos(course_), s = std::sin(course_);
            x += last_ahead_ + c * away_n_ + s * away_e_; y += last_right_ + c * away_e_ - s * away_n_;
            const bool another = !known_ || std::hypot(x - it_x_, y - it_y_) > 0.8f, passed = met_ && line_.gone() > at_ + ROUND_M;
            const float take = another ? 1.0f : std::fmin(1.0f, dt / PLACE_S);
            it_x_ += take * (x - it_x_); it_y_ += take * (y - it_y_);
            if (another || passed || std::hypot(it_x_ - for_x_, it_y_ - for_y_) > 0.03f) {
                if (another || passed) side_ = 0;               // passed: the line may come by it again further on
                for_x_ = it_x_; for_y_ = it_y_; known_ = true;
                met_ = line_.meets(it_x_, it_y_, CLEAR_M, line_.gone() - (side_ ? ROUND_M : 0), at_);
                if (met_) {
                    const Line::At l = line_.at(at_);
                    if (!std::isfinite(l.course)) met_ = false;
                    else by_ = std::cos(l.course) * (it_y_ - l.right) - std::sin(l.course) * (it_x_ - l.ahead);      // it stands so far to the right of the line
                    if (met_ && !side_) side_ = by_ > 0 ? -1 : 1;
                }
            }
        }
        float want_x = 0, want_y = 0;
        const float far = line_.gone() - at_;
        if (met_ && std::fabs(far) < ROUND_M && std::isfinite(a.course)) {
            const float aside = side_ * std::fmax(0.0f, side_ * (by_ + side_ * CLEAR_M)) * 0.5f * (1 + std::cos(3.14159265f * far / ROUND_M));
            want_x = -std::sin(a.course) * aside; want_y = std::cos(a.course) * aside;
        }
        const float dx = want_x - off_x_, dy = want_y - off_y_, d = std::hypot(dx, dy), most = ASIDE_MPS * dt;
        const float share = d > most ? most / d : 1.0f;
        off_x_ += share * dx; off_y_ += share * dy;
    }

    Line line_;
    bool clear_ = false, met_ = false, known_ = false;
    int side_ = 0;                                  // it is passed on this side: 1 right, -1 left
    float away_n_ = NAN, away_e_ = NAN, it_x_ = 0, it_y_ = 0, for_x_ = 0, for_y_ = 0, at_ = 0, by_ = 0, off_x_ = 0, off_y_ = 0;
    Heading how_ = Heading::HELD;
    float course_ = 0, want_ = 0, last_ahead_ = 0, last_right_ = 0, settled_ = 0, been_ = 0, worst_ = 0;
};

}  // namespace path_leg
