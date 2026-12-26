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
    // What the looks of one camera have in common, as a share of the range. With a range error of 25 % (1 sigma) 8 of 40 flares were stopped short of when
    // 120 far looks were taken for 120 opinions, and none with this (arati_sim tools/fly_fast.py, 2026-12-26).
    static constexpr float SHARED_RANGE = 0.10f, SHARED_NEAR_M = 2.0f;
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
    void moved(const Way& way, float grew) {
        hull_ = way.now();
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
        float cn = c, ce = d, along = 0, across = 0, along_var, across_var;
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
            along_var = ranged ? squared(s.range_sd > 0 ? s.range_sd : RANGE_SHARE * r) + squared(LEVER_SD) : squared(GUESS_SD);
            across_var = squared(bearing_sd * r) + squared(LEVER_SD);
            if (!seen_) {
                cn = std::cos(line); ce = std::sin(line);
                begin(s, on + r * cn, oe + r * ce, cn, ce, along_var, across_var);
                return true;
            }
            cn = dn / r; ce = de / r;
            const float off = std::remainder(line - std::atan2(de, dn), 6.28318530718f);
            // Off the line by more than a radian it is another thing, whatever the arithmetic says.
            across = std::fabs(off) > 1.0f ? 1e3f : off * r;
            along = ranged ? s.range - r : 0.0f;
        }
        // The looks of one camera share their error: a hundred ranges read off a box a tenth too small are a tenth too far together. So its word
        // never makes the place surer than that shared error, which shrinks as the hull comes near, and the last looks from close by count.
        // Only near by: from far the place is worth what many looks from many sides made of it, and a leg that loses sight of it swims on that.
        const float near = std::hypot(tn_ - on, te_ - oe);
        if (!s.placed && near < SHARED_NEAR_M) never_surer(cn, ce, SHARED_RANGE * std::fmax(0.3f, near));
        const float va = pnn_ * ce * ce - 2 * pne_ * cn * ce + pee_ * cn * cn;
        const float vl = pnn_ * cn * cn + 2 * pne_ * cn * ce + pee_ * ce * ce;
        if (squared(across) / (va + across_var) + (ranged ? squared(along) / (vl + along_var) : 0.0f) > GATE) {
            const unsigned enough = s.placed || count_ < REFUSED_MIN ? REFUSED_MIN : count_ > REFUSED_MAX ? REFUSED_MAX : unsigned(count_);
            if (++refused_ < enough) return false;
            forget();
            return saw(s, way);
        }
        refused_ = 0;
        const float n = tn_, e = te_;
        correct(-ce, cn, across, across_var);
        // What the first correction already moved along this one is not counted twice.
        if (ranged) correct(cn, ce, along - (cn * (tn_ - n) + ce * (te_ - e)), along_var);
        if (count_ < UINT32_MAX) ++count_;
        return true;
    }

    bool known() const { return seen_; }
    uint8_t name() const { return name_; }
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
        seen_ = true;
        name_ = s.name;
        count_ = 1;
        refused_ = 0;
    }

    // Along (hn, he) the place is at least `sd` unsure.
    void never_surer(float hn, float he, float sd) {
        const float is = pnn_ * hn * hn + 2 * pne_ * hn * he + pee_ * he * he, more = sd * sd - is;
        if (more <= 0.0f) return;
        pnn_ += more * hn * hn; pne_ += more * hn * he; pee_ += more * he * he;
    }

    // One axis: (hn, he) the direction measured, `by` how far the reading is from what was expected.
    void correct(float hn, float he, float by, float variance) {
        const float gn = pnn_ * hn + pne_ * he, ge = pne_ * hn + pee_ * he;
        const float s = hn * gn + he * ge + variance;
        const float kn = gn / s, ke = ge / s;
        tn_ += kn * by;
        te_ += ke * by;
        pnn_ -= kn * gn;
        pee_ -= ke * ge;
        pne_ -= kn * ge;
    }

    Way::At hull_{};
    unsigned refused_ = 0;
    uint64_t last_us_ = 0;
    bool seen_ = false;
    uint8_t name_ = 0;
    uint32_t count_ = 0;
    float tn_ = 0, te_ = 0, pnn_ = 0, pee_ = 0, pne_ = 0;
};

// Everything seen, by its number. A new thing takes the place of the one unseen the longest.
class Things {
public:
    static constexpr unsigned KEPT = 6;
    void forget() { for (Track& t : track_) t.forget(); }
    void moved(uint64_t now, float yaw, float forward, float right, float sigma) {
        const float grew = way_.moved(now, yaw, forward, right, sigma);
        for (Track& t : track_) t.moved(way_, grew);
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
