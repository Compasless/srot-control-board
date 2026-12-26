#pragma once
// =============================================================================
//  control/target_track — where the thing the camera sees stands.
//
//  Arati sends what its cameras see, stamped on the board's clock with the instant the
//  picture was taken, each with how sure it is:
//    - the camera ahead: a bearing, and a range from the thing's size when that is known;
//    - the stereo head (Durbin): the same, with a range that is measured;
//    - the colour camera below: the place itself, metres ahead and to the right.
//  The camera that watches the floor says how the hull moves between them.
//
//  A gate, a flare or a drum does not move, so the board does not steer on a sighting:
//  it keeps the thing's PLACE, and every picture makes that place better known. The
//  place is laid out with the heading and the way swum at the picture's own instant,
//  so neither the camera's delay nor a swinging bow moves it, and a picture missed is
//  only a place not made better. Several things are kept at once, each by its number.
//
//  Axes: north and east from where the board began to count its way (odometer, m),
//  in the frame of the board's own heading. A bearing is positive to the right.
//  VISION_API.md is the wire's side of this.
// =============================================================================
#include <cmath>
#include <cstdint>

namespace target_track {

struct Sighting {
    uint64_t capture_us = 0;    // board clock
    float bearing = 0;          // rad in the water, + right of the bow
    float range = 0;            // m over the ground, 0 unknown
    float bearing_sd = 0, range_sd = 0;      // 1 sigma, rad and m; 0: this file's own
    float ahead = 0, right = 0; // the camera, from the hull's middle; with `placed`, the thing itself
    float ahead_sd = 0, right_sd = 0;
    bool placed = false;        // the thing's place is given, not a bearing to it
    uint8_t name = 0;           // which thing (LANDING_TARGET.target_num)
};

// The way swum, and the heading, over the last 0.6 s and since the start.
class Way {
public:
    struct At { uint64_t us; float yaw, north, east; };
    // Every control tick: the heading, and the speed over the floor in the hull's axes with its
    // sigma (NaN when nothing measures it). Returns how much a place's variance grew, m^2.
    float moved(uint64_t now, float yaw, float forward, float right, float sigma) {
        if (!std::isfinite(yaw)) return 0.0f;
        const float dt = now_.us && now > now_.us ? 1e-6f * float(now - now_.us) : 0.0f;
        now_.us = now;
        now_.yaw = yaw;
        float grew = 0.0f;
        const bool known = std::isfinite(forward) && std::isfinite(right) && std::isfinite(sigma);
        if (dt > 0.0f && dt < 0.5f) {
            if (known) {
                const float c = std::cos(yaw), s = std::sin(yaw);
                now_.north += (c * forward - s * right) * dt;
                now_.east += (s * forward + c * right) * dt;
            }
            // A speed's error lasts about a second, so the way's variance grows by sigma^2 a second.
            grew = (known ? sigma * sigma : UNKNOWN_SPEED * UNKNOWN_SPEED) * dt;
        }
        if (!held_ || now - at_[(next_ + KEPT - 1) % KEPT].us >= 10000) {
            at_[next_] = now_;
            next_ = (next_ + 1) % KEPT;
            if (held_ < KEPT) ++held_;
        }
        return grew;
    }
    const At& now() const { return now_; }
    // Where the hull was and which way it pointed, between the two ticks around `us`.
    bool when(uint64_t us, At& out) const {
        if (us > now_.us) return false;
        const At* later = &now_;
        for (unsigned i = 0; i < held_; ++i) {
            const At& p = at_[(next_ + KEPT - 1 - i) % KEPT];
            if (p.us <= us) {
                const float f = later->us > p.us ? float(us - p.us) / float(later->us - p.us) : 0.0f;
                out = {us, p.yaw + f * std::remainder(later->yaw - p.yaw, 6.28318530718f),
                       p.north + f * (later->north - p.north), p.east + f * (later->east - p.east)};
                return true;
            }
            later = &p;
        }
        return false;
    }
private:
    static constexpr float UNKNOWN_SPEED = 0.15f;    // m/s: a hull nobody measures may drift like this
    static constexpr unsigned KEPT = 64;             // 10 ms apart
    At now_{}, at_[KEPT]{};
    unsigned next_ = 0, held_ = 0;
};

// One thing, and where it stands.
class Track {
public:
    static constexpr float BEARING_SD = 0.02f;       // rad: a box's middle, and the port's correction
    static constexpr float RANGE_SHARE = 0.15f;      // a range from a box's size, 1 sigma as a share of it
    static constexpr float GUESS_M = 4.0f, GUESS_SD = 3.0f;   // the range before anything says it
    // A box reads one thing wrong the same way in every look, so a hundred ranges are no hundred opinions. How much too far they read is learnt with the
    // place: swim 5 m, and if the range fell by 6 it reads a fifth too much. A misreading that changes steadily with the range looks
    // the same as one that does not, and costs up to 0.25 m close by: that is the picture's to put right, not the board's. 1 sigma of it before anything is known, and how it may change per metre swum.
    static constexpr float MEASURED_SHARE = 0.05f;   // a range said to be surer than this was measured, not read off a size (the box's is a tenth)
    static constexpr float READS_SD = 0.15f, READS_WALK = 0.02f, READS_MOST = 0.375f;
    static constexpr float LEVER_SD = 0.02f;         // m: where in the hull the camera is
    static constexpr float GATE = 13.8f;             // chi-square, two axes, 1 in 1000
    // It is somewhere else when as many in a row do not fit as the place is made of, between these two. Things do not move:
    // a wrong box of half a second must not outweigh a hundred pictures. The camera below gives the place itself, not a bearing to it,
    // and the errors of a hundred looks from ahead are one error: against it the first number is enough.
    static constexpr unsigned REFUSED_MIN = 6, REFUSED_MAX = 90;

    static bool sane(const Sighting& s) {
        return std::isfinite(s.bearing) && std::fabs(s.bearing) < 1.4f && std::isfinite(s.range) && s.range >= 0.0f &&
               s.range < 50.0f && std::isfinite(s.ahead) && std::isfinite(s.right) && std::fabs(s.ahead) < 50.0f &&
               std::fabs(s.right) < 50.0f && std::isfinite(s.bearing_sd) && std::isfinite(s.range_sd) &&
               std::isfinite(s.ahead_sd) && std::isfinite(s.right_sd);
    }

    void forget() { seen_ = false; count_ = 0; refused_ = 0; last_us_ = 0; }
    void moved(const Way& way, float grew, bool measured) {
        hull_ = way.now();
        learns_ = measured;
        pnn_ += grew;
        pee_ += grew;
    }

    // One sighting. False when it was not used: too old, not newer, or it does not fit.
    bool saw(const Sighting& s, const Way& way) {
        Way::At at;
        if (!sane(s) || s.capture_us <= last_us_ || !way.when(s.capture_us, at)) return false;
        if (seen_ && s.name != name_) forget();
        hull_ = way.now();
        last_us_ = s.capture_us;
        const float c = std::cos(at.yaw), d = std::sin(at.yaw);
        const float on = at.north + c * s.ahead - d * s.right, oe = at.east + d * s.ahead + c * s.right;
        // Two readings at right angles: along (cn, ce), and across it.
        float cn = c, ce = d, along = 0, across = 0, along_var, across_var, reads = 1, by_scale = 0;
        bool ranged = true;
        if (s.placed) {
            along_var = squared(s.ahead_sd > 0 ? s.ahead_sd : 0.05f);
            across_var = squared(s.right_sd > 0 ? s.right_sd : 0.05f);
            if (!seen_) { begin(s, on, oe, cn, ce, along_var, across_var); return true; }
            along = c * (on - tn_) + d * (oe - te_);
            across = c * (oe - te_) - d * (on - tn_);
        } else {
            const float line = at.yaw + s.bearing;
            const float bearing_sd = s.bearing_sd > 0 ? s.bearing_sd : BEARING_SD;
            ranged = s.range > 0.0f;
            const float dn = tn_ - on, de = te_ - oe;
            const float r = seen_ ? std::fmax(0.3f, std::hypot(dn, de)) : ranged ? s.range : GUESS_M;
            // Two eyes measure a range; only one read off a size shares the size's error.
            const bool by_size = ranged && !(s.range_sd > 0 && s.range_sd < MEASURED_SHARE * r);
            if (seen_ && by_size) {
                pww_ += squared(READS_WALK) * std::hypot(on - from_n_, oe - from_e_);
                from_n_ = on; from_e_ = oe;
                reads = 1 / r;                   // in logarithms place and scale add up: multiplied, every noisy look invents some knowledge of both
                by_scale = 1;
                along = std::log(s.range / r) - w_;
                along_var = squared((s.range_sd > 0 ? s.range_sd / s.range : RANGE_SHARE));
            }
            if (!by_scale) along_var = ranged ? squared(s.range_sd > 0 ? s.range_sd : RANGE_SHARE * r) + squared(LEVER_SD) : squared(GUESS_SD);
            across_var = squared(bearing_sd * r) + squared(LEVER_SD);
            if (!seen_) {
                cn = std::cos(line); ce = std::sin(line);
                begin(s, on + r * cn, oe + r * ce, cn, ce, along_var, across_var);
                from_n_ = on; from_e_ = oe;
                if (by_size) {                   // where it stands and how its size reads are one doubt
                    const float shared = pww_ * r;
                    pnn_ += shared * r * cn * cn; pne_ += shared * r * cn * ce; pee_ += shared * r * ce * ce;
                    pnw_ = -shared * cn; pew_ = -shared * ce;
                }
                return true;
            }
            cn = dn / r; ce = de / r;
            const float off = std::remainder(line - std::atan2(de, dn), 6.28318530718f);
            // Off the line by more than a radian it is another thing, whatever the arithmetic says.
            across = std::fabs(off) > 1.0f ? 1e3f : off * r;
            if (!by_scale) along = ranged ? s.range - r : 0.0f;
        }
        const float va = pnn_ * ce * ce - 2 * pne_ * cn * ce + pee_ * cn * cn;
        const float vl = doubt(cn * reads, ce * reads, by_scale);
        if (squared(across) / (va + across_var) + (ranged ? squared(along) / (vl + along_var) : 0.0f) > GATE) {
            const unsigned enough = s.placed || count_ < REFUSED_MIN ? REFUSED_MIN : count_ > REFUSED_MAX ? REFUSED_MAX : unsigned(count_);
            if (++refused_ < enough) return false;
            forget();
            return saw(s, way);
        }
        refused_ = 0;
        const float n = tn_, e = te_, w = w_;
        correct(-ce, cn, 0, across, across_var);
        // What the first correction already moved along this one is not counted twice.
        if (ranged) correct(cn * reads, ce * reads, by_scale, along - reads * (cn * (tn_ - n) + ce * (te_ - e)) - by_scale * (w_ - w), along_var);
        // No box misreads a size without end: past that the place would run away on it.
        if (std::fabs(w_) > READS_MOST) correct(0, 0, 1, std::copysign(READS_MOST, w_) - w_, 1e-6f);
        if (count_ < UINT32_MAX) ++count_;
        return true;
    }

    bool known() const { return seen_; }
    uint8_t name() const { return name_; }
    float reads() const { return w_; }          // how much too far its ranges read, a share of them
    uint32_t sightings() const { return seen_ ? count_ : 0; }
    // Seconds since the newest picture it stands on.
    float age() const { return last_us_ && hull_.us >= last_us_ ? 1e-6f * float(hull_.us - last_us_) : 1e3f; }
    // From the hull now: north, east (m), the direction, the range.
    float north() const { return tn_ - hull_.north; }
    float east() const { return te_ - hull_.east; }
    float range() const { return std::hypot(north(), east()); }
    float heading() const { return std::atan2(east(), north()); }
    // 1 sigma across the line of sight and along it, metres.
    float across() const { float n, e; line(n, e); return root(pnn_ * e * e - 2 * pne_ * n * e + pee_ * n * n); }
    float along() const { float n, e; line(n, e); return root(pnn_ * n * n + 2 * pne_ * n * e + pee_ * e * e); }

private:
    static float squared(float x) { return x * x; }
    static float root(float x) { return x > 0.0f ? std::sqrt(x) : 0.0f; }
    void line(float& n, float& e) const {
        const float r = std::fmax(0.05f, range());
        n = north() / r; e = east() / r;
    }
    void begin(const Sighting& s, float n, float e, float cn, float ce, float l, float a) {
        tn_ = n;
        te_ = e;
        pnn_ = l * cn * cn + a * ce * ce;
        pee_ = l * ce * ce + a * cn * cn;
        pne_ = (l - a) * cn * ce;
        w_ = pnw_ = pew_ = 0;
        pww_ = squared(READS_SD);
        seen_ = true;
        name_ = s.name;
        count_ = 1;
        refused_ = 0;
    }

    float doubt(float hn, float he, float hw) const {
        return pnn_ * hn * hn + pee_ * he * he + pww_ * hw * hw + 2 * (pne_ * hn * he + pnw_ * hn * hw + pew_ * he * hw);
    }
    // One reading: (hn, he) the direction measured, hw what the scale of the ranges does to it, `by` how far it is from what was expected.
    void correct(float hn, float he, float hw, float by, float variance) {
        const float gn = pnn_ * hn + pne_ * he + pnw_ * hw, ge = pne_ * hn + pee_ * he + pew_ * hw, gw = pnw_ * hn + pew_ * he + pww_ * hw;
        const float s = hn * gn + he * ge + hw * gw + variance;
        const float kn = gn / s, ke = ge / s, kw = gw / s;
        tn_ += kn * by;
        te_ += ke * by;
        pnn_ -= kn * gn; pee_ -= ke * ge;
        pne_ -= kn * ge; pnw_ -= kn * gw; pew_ -= ke * gw;
        if (!learns_) return;            // who does not know how far it swam learns nothing of a scale by it, but keeps what it knew
        w_ += kw * by;
        pww_ -= kw * gw;
    }

    Way::At hull_{};
    bool learns_ = false;
    unsigned refused_ = 0;
    uint64_t last_us_ = 0;
    bool seen_ = false;
    uint8_t name_ = 0;
    uint32_t count_ = 0;
    float tn_ = 0, te_ = 0, pnn_ = 0, pee_ = 0, pne_ = 0;
    float w_ = 0, pww_ = 0, pnw_ = 0, pew_ = 0, from_n_ = 0, from_e_ = 0;      // a range reads e^w_ times what it is
};

// Everything seen, by its number. A new thing takes the place of the one unseen the longest.
class Things {
public:
    static constexpr unsigned KEPT = 6;
    static constexpr float SWUM_SD = 0.06f;          // m/s: a way better known than this shows how a size reads; the camera's is 0.02 to 0.03
    void forget() { for (Track& t : track_) t.forget(); }
    void moved(uint64_t now, float yaw, float forward, float right, float sigma) {
        const float grew = way_.moved(now, yaw, forward, right, sigma);
        for (Track& t : track_) t.moved(way_, grew, std::isfinite(forward) && std::isfinite(right) && sigma < SWUM_SD);
    }
    bool saw(const Sighting& s) {
        Track* into = &track_[0];
        for (Track& t : track_) {
            if (t.known() && t.name() == s.name) { into = &t; break; }
            if (!t.known() ? into->known() : into->known() && t.age() > into->age()) into = &t;
        }
        return into->saw(s, way_);
    }
    // Null until it has been seen.
    const Track* find(uint8_t name) const {
        for (const Track& t : track_) if (t.known() && t.name() == name) return &t;
        return nullptr;
    }
    const Track& operator[](unsigned i) const { return track_[i]; }
private:
    Way way_;
    Track track_[KEPT];
};

}  // namespace target_track
