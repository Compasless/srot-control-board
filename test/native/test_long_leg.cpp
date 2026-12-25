// A long measured leg, straight, on a hull with linear drag in moving water. The camera says a
// speed every 70 ms, 140 ms late, 1.1 cm/s off on each axis and 2 % too much, and claims what Arati
// claims for it: 2.6 cm/s. (The bottom camera in the simulated pool, 2026-12-24: every leg of 2 m
// ended "distance unsure, known to 50 mm" with the hull within 4 cm of where it said.)
// The bars, written before the first run:
//   - 2, 5, 10 and 20 m legs, ahead and to the side, still water and 5 cm/s across, end REACHED,
//     within 5 % of their length and never less than 5 cm;
//   - the claim is honest: no leg is off by over 3 of the sigma it ends with, plus the 2 %;
//   - a camera that claims 15 cm/s still ends a leg as unsure, before it has gone a metre and a half;
//   - a camera quiet for 0.4 s as a 5 m leg starts does not end it, and one quiet for 1.2 s does;
//   - in 6 cm/s of swell a 2 m leg ends within 10 s of a still one and 12 cm of its goal (it stood there until it
//     timed out);
//   - a held point is still given up at 5 cm, however long it is held.
#include "control/fused_distance.h"
#include <cassert>
#include <cmath>
#include <cstdio>

static constexpr float DT = .002f;

struct Noise {
    uint32_t s = 7;
    float normal() {
        auto u = [&] { s = s * 1664525u + 1013904223u; return ((s >> 8) + 1) * (1.0f / 16777218.0f); };
        const float a = u(), b = u();
        return std::sqrt(-2.0f * std::log(a)) * std::cos(6.2831853f * b);
    }
};

using Leg = fused_distance::Leg;
struct Result { Leg::Status status; Leg::Loss why; float along, cross, sigma, seconds; };

static Result fly(float metres, bool sway, float water, float claimed, uint32_t seed, bool hold = false, float limit = 400,
                  float quiet = 0, float swell = 0) {
    Leg leg;
    vision_speed_bench::Receiver cam;
    Noise noise; noise.s = seed;
    float x = 0, y = 0, vx = 0, vy = water;
    struct { uint64_t t; float vx, vy; } late[4]{};
    unsigned shot = 0;
    uint64_t now = 490000, going = 0;
    const auto sense = [&] {
        now += 2000;
        leg.observePose({now, now, 0, 0, 0, 0, 0, 0, 0});
        if (now % 70000) return;
        if (going && now < going + (uint64_t)(quiet * 1e6f)) return;
        ++shot;
        late[shot % 4] = {now, 1.02f * vx + .011f * noise.normal(), 1.02f * vy + .011f * noise.normal()};
        const auto& seen = late[(shot + 2) % 4];
        if (seen.t) cam.observe(true, now, seen.t, seen.vx, seen.vy, claimed * claimed, claimed * claimed);
    };
    for (int i = 0; i < 400; ++i) sense();
    assert(hold ? leg.startHold(.2f, now, cam) : leg.start(metres, .2f, sway, now, cam));
    going = now;
    Result out{Leg::Status::RUNNING, Leg::Loss::NONE, 0, 0, 0, 0};
    while (out.status == Leg::Status::RUNNING && out.seconds < limit) {
        sense();
        out.seconds += DT;
        float fwd = 0, right = 0;
        out.sigma = leg.displacementSigma();
        out.status = leg.update(now, cam, DT, .5f, fwd, right);
        const float w = 2.51f, at = w * now * 1e-6f;        // a wave every 2.5 s
        vx += (fwd - .5f * vx + swell * w * std::sin(at + 2 * seed)) * DT;
        vy += (right - .5f * (vy - water) + swell * w * std::cos(at + seed)) * DT;
        x += vx * DT; y += vy * DT;
    }
    out.why = leg.loss();
    out.along = sway ? y : x; out.cross = sway ? x : y;
    return out;
}

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    int bad = 0;
    for (float metres : {2.f, 5.f, 10.f, 20.f}) for (bool sway : {false, true}) for (float water : {0.f, .05f}) {
        float worst = 0, sigma = 0; int reached = 0, honest = 0;
        for (uint32_t seed = 1; seed <= 5; ++seed) {
            const Result r = fly(metres, sway, water, .026f, seed);
            const float off = std::hypot(r.along - metres, r.cross);
            worst = std::fmax(worst, off); sigma = std::fmax(sigma, r.sigma);
            reached += r.status == Leg::Status::REACHED;
            honest += off <= 3 * r.sigma + .02f * metres;
        }
        const bool ok = reached == 5 && honest == 5 && worst <= std::fmax(.05f, .05f * metres);
        bad += !ok;
        printf("  %4.0f m %-5s water %.2f: %d of 5 reached, %d honest, worst %.3f m off, sigma %.3f m%s\n",
               metres, sway ? "sway" : "surge", water, reached, honest, worst, sigma, ok ? "" : "  FAIL");
    }
    const Result blind = fly(10, false, 0, .15f, 1);
    printf("claimed 15 cm/s: ended at %.2f m, sigma %.3f m\n", blind.along, blind.sigma);
    assert(blind.status == Leg::Status::LOST_VELOCITY && blind.why == Leg::Loss::UNCERTAINTY && blind.along < 1.5f);
    for (float quiet : {.4f, 1.2f}) {
        const Result r = fly(5, false, 0, .026f, 1, false, 400, quiet);
        printf("camera quiet for the first %.1f s: %s at %.2f m\n", quiet, r.status == Leg::Status::REACHED ? "reached" : "ended", r.along);
        assert((r.status == Leg::Status::REACHED) == (quiet < 1));
    }
    for (bool sway : {false, true}) {
        const float still = fly(2, sway, 0, .026f, 1).seconds;
        for (uint32_t seed = 1; seed <= 10; ++seed) {
            const Result r = fly(2, sway, 0, .026f, seed, false, 60, 0, .06f);
            const float off = std::hypot(r.along - 2, r.cross);
            if (seed == 1) printf("in a swell, %s: %.1f s (still %.1f), %.3f m off\n", sway ? "sideways" : "ahead", r.seconds, still, off);
            assert(r.status == Leg::Status::REACHED && r.seconds < still + 10 && off < .12f);
        }
    }
    const Result held = fly(0, false, .05f, .026f, 1, true);
    printf("held: given up after %.0f s at sigma %.3f m, %.3f m off\n", held.seconds, held.sigma, std::hypot(held.along, held.cross));
    assert(held.status == Leg::Status::LOST_VELOCITY && held.sigma <= .051f);
    assert(!bad);
    puts("LONG LEG PASS");
}
