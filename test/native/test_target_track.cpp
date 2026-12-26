// A thing that stands still, seen from a hull that does not: control/target_track.h.
// The bars, written before the first run. The picture is taken 100 ms before it arrives, 15 a second,
// its bearing 1 degree out (1 sigma), its range 15 % out; the hull's own speed is known to 2 cm/s.
//   - a bow that swings 10 degrees at 0.5 Hz: the direction kept to the thing moves under 1 degree
//     after 2 s, where the bearing itself, laid on the heading at arrival, moves over 4;
//   - swum 3 m past at 0.3 m/s: its place is known to 10 cm across the line of sight;
//   - no range ever said: swimming sideways 1.5 m finds the range within 20 %;
//   - a sighting that does not fit is not believed, and as many in a row as the place was made of are;
//   - unseen for 5 s while swimming 1 m, the direction still holds within 2 degrees;
//   - with no speed at all the place grows unsure and says so;
//   - an old, a repeated and a NaN sighting are refused.
#include "control/target_track.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using target_track::Sighting;
using target_track::Track;
using target_track::Things;
static constexpr float DEG = 0.01745329252f;

struct Noise {
    uint32_t s = 7;
    float operator()() {
        auto u = [&] { s = s * 1664525u + 1013904223u; return ((s >> 8) + 1) * (1.0f / 16777218.0f); };
        const float a = u(), b = u();
        return std::sqrt(-2.0f * std::log(a)) * std::cos(6.2831853f * b);
    }
};

struct Water {
    Things all;
    const Track& t = all[0];
    Noise noise;
    uint64_t now = 1000000;
    float n = 0, e = 0, yaw = 0, tn = 4, te = 0.5f;
    bool sees = true, ranged = true, measured = true;
    float swing = 0, phase = 0;                      // rad, of the bow
    float loose_lo = 9, loose_hi = -9;               // the bearing laid on the heading at arrival
    Sighting late[4];
    int waiting = 0;
    void run(float seconds, float vf, float vr, float& lo, float& hi, float after = 0) {
        lo = 9; hi = -9; loose_lo = 9; loose_hi = -9;
        const int ticks = int(seconds / .002f);
        for (int i = 0; i < ticks; ++i) {
            now += 2000;
            phase += .002f * 6.2831853f * .5f;
            const float h = yaw + swing * std::sin(phase);
            const float c = std::cos(h), s = std::sin(h);
            n += (c * vf - s * vr) * .002f; e += (s * vf + c * vr) * .002f;
            if (measured) all.moved(now, h, vf + .02f * noise() * .3f, vr + .02f * noise() * .3f, .02f);
            else all.moved(now, h, NAN, NAN, NAN);
            if (sees && (now / 2000) % 33 == 0) {
                Sighting g;
                g.capture_us = now;
                g.bearing = std::remainder(std::atan2(te - e, tn - n) - h, 6.2831853f) + DEG * noise();
                g.range = ranged ? std::hypot(te - e, tn - n) * (1 + .15f * noise()) : 0;
                if (waiting < 4) late[waiting++] = g;
            }
            if (waiting && now - late[0].capture_us >= 100000) {
                all.saw(late[0]);
                const float loose = h + late[0].bearing;
                if (i * .002f >= after) { loose_lo = std::fmin(loose_lo, loose); loose_hi = std::fmax(loose_hi, loose); }
                for (int k = 1; k < waiting; ++k) late[k - 1] = late[k];
                --waiting;
            }
            if (i * .002f >= after && t.known()) { lo = std::fmin(lo, t.heading()); hi = std::fmax(hi, t.heading()); }
        }
    }
    float off_n() const { return t.north() - (tn - n); }
    float off_e() const { return t.east() - (te - e); }
};

int main() {
    float lo, hi;
    { Water w; w.swing = 10 * DEG;
      w.run(12, 0, 0, lo, hi, 2);
      std::printf("swinging bow: kept direction moves %.2f deg, the bearing itself %.2f\n", (hi - lo) / DEG, (w.loose_hi - w.loose_lo) / DEG);
      assert(hi - lo < 1 * DEG && w.loose_hi - w.loose_lo > 4 * DEG); }
    { Water w; w.tn = 5; w.te = 1;
      w.run(10, .3f, 0, lo, hi);
      const float r = std::hypot(w.tn - w.n, w.te - w.e), across = std::fabs(-w.off_n() * (w.te - w.e) + w.off_e() * (w.tn - w.n)) / r;
      std::printf("swum 3 m: %.3f m across, says %.3f\n", across, w.t.across());
      assert(across < .10f && w.t.across() < .10f); }
    { Water w; w.ranged = false;
      w.run(5, 0, .3f, lo, hi);
      const float r = std::hypot(w.tn - w.n, w.te - w.e);
      std::printf("range by swimming sideways: %.2f of %.2f m, says +/- %.2f\n", w.t.range(), r, w.t.along());
      assert(std::fabs(w.t.range() / r - 1) < .20f); }
    // What does not fit is not believed until as much says so as the place was made of. A flare seen 150 times, a metre ahead, gave way to
    // 16 sightings of a box round a piece of it, read as 20 m away, and the hull passed 46 cm beside the flare (arati_sim, 2026-12-26).
    for (const float seconds : {0.2f, 1.5f, 30.0f}) {
      Water w; w.run(seconds, 0, 0, lo, hi);
      const float was = w.t.heading();
      const unsigned made_of = w.t.sightings();
      Sighting g; g.range = 20; g.bearing = was + 14 * DEG;
      unsigned n = 0;
      for (bool taken = false; !taken && n < 500;) {
          w.now += 33000; w.all.moved(w.now, 0, 0, 0, .02f); g.capture_us = w.now;
          taken = w.all.saw(g);
          ++n;
          if (!taken) assert(std::fabs(w.t.heading() - was) < .5f * DEG);
      }
      std::printf("a place made of %u sightings gave way to the %u. that did not fit\n", made_of, n);
      assert(n >= made_of || n >= 90);
      assert(n >= 6 && n <= 90);
      assert(std::fabs(w.t.heading() - was - 14 * DEG) < 1 * DEG); }
    // The camera below gives the thing's own place. Over a drum the hull stands on hundreds of looks from ahead that are all 30 cm out together, and three
    // balls of four fell beside it while those outvoted the camera that saw it (arati_sim, 2026-12-26): its word counts after the few that rule out a stray box.
    { Water w; w.tn = .6f; w.te = 0; w.run(20, 0, 0, lo, hi);
      assert(w.t.sightings() > 200);
      Sighting g; g.placed = true; g.ahead_sd = g.right_sd = .05f;
      const float c = std::cos(w.t.heading()), d = std::sin(w.t.heading()), r = w.t.range() + .35f;
      g.ahead = r * c; g.right = r * d;                       // the bow is north here
      unsigned n = 0;
      for (bool taken = false; !taken && n < 200; ++n) { w.now += 33000; w.all.moved(w.now, 0, 0, 0, .02f); g.capture_us = w.now; taken = w.all.saw(g) && std::fabs(w.t.range() - r) < .1f; }
      std::printf("the camera below is believed after %u looks\n", n);
      assert(n <= Track::REFUSED_MIN && std::fabs(w.t.range() - r) < .1f); }
    // A range read off a box is wrong the same way in every look from far, and comes right only close by. A flare 5 m away was read 35 % too near a hundred
    // times; the hull swam to it, and the good looks from 1.5 m were refused: it stopped half a metre short (a simulated final, 2026-12-26).
    { Water w; w.ranged = false; w.run(.1f, 0, 0, lo, hi); w.all.forget();
      Sighting g; g.name = 1; float north = 5.0f, worst = 0;
      for (unsigned i = 0; i < 330; ++i) {                      // 11 s ahead at 0.35 m/s, 30 looks a second
          w.now += 33333; w.all.moved(w.now, 0, .35f, 0, .02f); north -= .35f * .033333f;
          g.capture_us = w.now; g.bearing = 0; g.range = north * (1 - .35f * std::fmin(1.f, (north - .8f) / 2.f)); g.range_sd = .1f * g.range;
          w.all.saw(g);
          if (north < 1.4f) worst = std::fmax(worst, std::fabs(w.all.find(1)->range() - north));
      }
      std::printf("a range that comes right only close by: %.2f m out from 1.4 m on, %.2f at the end\n", worst, std::fabs(w.all.find(1)->range() - north));
      assert(worst < .30f && std::fabs(w.all.find(1)->range() - north) < .25f); }
    { Water w; w.run(6, 0, 0, lo, hi);
      w.sees = false; w.run(5, 0, .2f, lo, hi);
      const float truth = std::atan2(w.te - w.e, w.tn - w.n);
      std::printf("unseen 5 s: %.2f deg out, %.1f s old\n", (w.t.heading() - truth) / DEG, w.t.age());
      assert(std::fabs(w.t.heading() - truth) < 2 * DEG && w.t.age() > 4.5f); }
    { Water w; w.run(3, 0, 0, lo, hi);
      const float sure = w.t.across();
      w.measured = w.sees = false; w.run(5, 0, 0, lo, hi);
      assert(w.t.across() > .25f && sure < .06f); }
    { Water w; w.run(1, 0, 0, lo, hi);
      Sighting g; g.capture_us = w.now - 700000; assert(!w.all.saw(g));
      g.capture_us = w.now; g.bearing = NAN; assert(!w.all.saw(g));
      g.bearing = std::atan2(w.te - w.e, w.tn - w.n) ; assert(w.all.saw(g)); assert(!w.all.saw(g));
      g.capture_us = w.now + 1; assert(!w.all.saw(g)); }
    { // Durbin: a range known to 3 cm puts the thing's place there at once. The same from its size alone does not.
      for (float sd : {.03f, 0.0f}) {
          Water w; w.run(.1f, 0, 0, lo, hi); w.all.forget();
          Sighting g; g.capture_us = w.now; g.range = 4; g.range_sd = sd; assert(w.all.saw(g));
          assert(sd > 0 ? w.t.along() < .05f : w.t.along() > .5f);
      } }
    { // The colour camera below: the place itself, from a hull that points east, through a camera 0.2 m astern.
      Water w; w.yaw = 90 * DEG; w.sees = false; w.run(.1f, 0, 0, lo, hi);
      Sighting g; g.placed = true; g.ahead = .5f; g.right = -.3f; g.ahead_sd = g.right_sd = .03f; g.capture_us = w.now; g.name = 9;
      assert(w.all.saw(g) && std::fabs(w.t.east() - .5f) < .01f && std::fabs(w.t.north() - .3f) < .01f);
      // The camera ahead sees the same thing: 0.3 m ahead of the hull's middle, so 0.2 m short of it.
      g = {}; g.name = 9; g.capture_us = w.now + 2000; g.ahead = .3f; g.bearing = std::atan2(-.3f, .2f); g.range = std::hypot(.3f, .2f);
      w.run(.1f, 0, 0, lo, hi); assert(w.all.saw(g) && std::fabs(w.t.east() - .5f) < .03f && std::fabs(w.t.north() - .3f) < .03f); }
    { // Seven things: the one unseen the longest gives its place up; the others stay who they are.
      Water w; w.sees = false; w.run(.1f, 0, 0, lo, hi);
      for (uint8_t k = 1; k <= Things::KEPT + 1; ++k) {
          w.run(.05f, 0, 0, lo, hi);
          Sighting g; g.name = k; g.bearing = .1f * k; g.range = 3; g.capture_us = w.now; assert(w.all.saw(g));
      }
      assert(!w.all.find(1) && w.all.find(2) && w.all.find(Things::KEPT + 1));
      assert(std::fabs(w.all.find(4)->heading() - .4f) < .01f); }
    std::puts("target track: ok");
}
