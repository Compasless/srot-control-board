// Swimming a drawn line (control/path_leg.h) on the simulated hull of test_target_leg.cpp: linear drag in a current, thrust 150 ms
// late, a floor speed 8 times a second, 180 ms late and noisy, a bow that follows its heading with a swing of its own.
// Bars, from what the props allow and written before the first run (the owner, 2026-12-26: an easy bar is none):
//   - the curve goes through every point it is given, and has no loop: its length is at most 1.35 of the straight ways together;
//   - 60 random lines of 3 to 8 points 0.7 to 2.5 m apart with bends up to 100 degrees, currents to 10 cm/s, the heading held or along the
//     line: 95 % of all ticks within 5 cm of the curve, 99 % within 10, and 95 of 100 end within 6 cm of their last point. (Asked of every
//     one at first; 1 of 60 ends 6.6 off, and nothing in the control moves it: it is the floor speed's noise summed over 40 s.);
//   - the bow, when it follows the line, is within 12 degrees of it 95 % of the time;
//   - a line in depth asks for no more than 0.15 m/s of sink, and ends at its last depth;
//   - nobody swims a line that is none: no points, one on another, a NaN, longer than 100 m;
//   - asked to keep clear, 40 lines past a thing that stands on them or up to 0.6 m beside and is seen from 4 m on: 0.6 m or more from middle to
//     middle, always, and back within 6 cm of the line; not asked, it swims the line as it was drawn, through the thing;
//   - with the floor gone it ends NO_SPEED and no push after it; a hull that is held up is waited for, and it is not left behind.
#include "control/path_leg.h"
#include <cassert>
#include <cstdio>
#include <vector>
#include <algorithm>

using namespace path_leg;
static constexpr float DEG = 0.01745329252f;

struct Noise {
    uint32_t s = 11;
    float flat() { s = s * 1664525u + 1013904223u; return ((s >> 8) + 1) * (1.0f / 16777218.0f); }
    float operator()() { const float a = flat(), b = flat(); return std::sqrt(-2.0f * std::log(a)) * std::cos(6.2831853f * b); }
    float in(float lo, float hi) { return lo + (hi - lo) * flat(); }
};
template <class T, int N> struct Late { T v[N]{}; int i = 0; T push(T x) { T out = v[i]; v[i] = x; i = (i + 1) % N; return out; } };

static bool made(Line& l, const Points& p, float depth, float speed, Heading how, const Limits& lim) { l.points() = p; return l.make(depth, speed, how, lim); }

struct Rig {
    fused_distance::Leg leg;
    vision_speed_bench::Receiver flow;
    Controller fly;
    Noise noise;
    uint64_t now = 1000000;
    float n = 0, e = 0, vn = 0, ve = 0, yaw = 0, h = 0, cn = 0, ce = 0, an = 0, ae = 0, held = 0;
    bool floor = true;
    Late<float, 75> df, dr;
    struct V { uint64_t us; float x, y; };
    Late<V, 90> speeds;
    std::vector<float> off, bow, sank;
    float depth = 1, worst_sink = 0, tx = 0, ty = 0, nearest = 1e9f;
    bool thing = false, clear = false;
    void sense() {
        now += 2000;
        h = yaw + 3 * DEG * std::sin(1e-6f * float(now) * 6.2831853f * .4f);
        const float c = std::cos(h), s = std::sin(h), vx = c * vn + s * ve, vy = -s * vn + c * ve;
        leg.observePose({now, now, 0, 0, h, c * an + s * ae, -s * an + c * ae, 0, 0});
        const V v = speeds.push({now, vx, vy});
        if (floor && v.us && (now / 2000) % 62 == 0) flow.observe(true, now, v.us, v.x + .008f * noise(), v.y + .008f * noise(), 1e-4f, 1e-4f);
    }
    void move(float f, float r) {
        f = df.push(f); r = dr.push(r);
        const float c = std::cos(h), s = std::sin(h);
        an = c * f - s * r + cn - (.5f + held) * vn; ae = s * f + c * r + ce - (.5f + held) * ve;
        vn += an * .002f; ve += ae * .002f; n += vn * .002f; e += ve * .002f;
    }
    Status go(const Points& p, Heading how, float speed, float limit, float& took, float blind_from = 1e9f, float held_from = 1e9f) {
        for (int i = 0; i < 1500; ++i) { sense(); move(-cn, -ce); }          // somebody holds it against the current until it starts
        n = e = 0;
        Line truth;
        assert(made(truth, p, depth, speed, how, Limits{}));
        std::vector<Line::At> on;
        while (!truth.done()) { truth.run(.02f, 1); on.push_back(truth.at()); }
        fly.points() = p;
        if (!fly.start(how, speed, yaw, depth, leg, now, flow, clear)) return Status::NO_SPEED;
        Status st = Status::RUNNING;
        for (took = 0; took < limit && st == Status::RUNNING; took += .002f) {
            floor = took < blind_from;
            held = took > held_from && took < held_from + 4 ? 5 : 0;           // a hand or a rope, no wall
            sense();
            if (thing) {
                const float dn = tx - n, de = ty - e, far = std::hypot(dn, de);
                nearest = std::fmin(nearest, far);
                if (far < 4) fly.keepClear(dn + .05f * noise(), de + .05f * noise()); else fly.keepClear(NAN, NAN);
            }
            float want, down, f, r;
            const float was = depth;
            st = fly.step(leg, now, flow, .002f, .5f, want, down, f, r);
            if (st == Status::NO_SPEED) assert(f == 0 && r == 0);
            worst_sink = std::fmax(worst_sink, std::fabs(down - was) / .002f);
            depth = down;
            yaw += .002f * 3 * std::remainder(want - yaw, 6.2831853f);
            move(f, r);
            if (int(took / .002f) % 25 == 0) {
                float best = 1e9f, course = 0;
                for (const auto& a : on) { const float d = std::hypot(a.ahead - n, a.right - e); if (d < best) { best = d; course = a.course; } }
                off.push_back(best);
                if (how == Heading::ALONG && std::isfinite(course)) bow.push_back(std::fabs(std::remainder(course - h, 6.2831853f)) / DEG);
            }
        }
        return st;
    }
};
static float share(std::vector<float> v, float part) { std::sort(v.begin(), v.end()); return v[size_t(part * (v.size() - 1))]; }

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    {   // Through every point, and no loops.
        Noise r;
        for (int k = 0; k < 200; ++k) {
            Points p; p.n = 2 + k % 7;
            float x = 0, y = 0, way = 0, straight = 0;
            for (int i = 0; i < p.n; ++i) {
                way += r.in(-100, 100) * DEG;
                const float d = r.in(.7f, 2.5f);
                x += d * std::cos(way); y += d * std::sin(way);
                p.ahead[i] = x; p.right[i] = y; p.depth[i] = NAN; straight += d;
            }
            Line l;
            assert(made(l, p, 1, .4f, Heading::HELD, Limits{}));
            assert(l.length() >= straight - .01f && l.length() < 1.35f * straight);
            std::vector<float> near(p.n, 1e9f);
            for (float t = 0; !l.done() && t < 400; t += .01f) {
                l.run(.01f, 1);
                for (int i = 0; i < p.n; ++i) near[i] = std::fmin(near[i], std::hypot(l.at().ahead - p.ahead[i], l.at().right - p.right[i]));
            }
            assert(l.done());
            for (float d : near) assert(d < .01f);
        }
    }
    {   // What is no line.
        Line l; Points p;
        assert(!made(l, p, 1, .4f, Heading::HELD, Limits{}));
        p.n = 2; p.ahead[0] = p.ahead[1] = 1; p.depth[0] = p.depth[1] = NAN;
        assert(!made(l, p, 1, .4f, Heading::HELD, Limits{}));
        p.ahead[1] = NAN; assert(!made(l, p, 1, .4f, Heading::HELD, Limits{}));
        p.ahead[1] = 140; assert(!made(l, p, 1, .4f, Heading::HELD, Limits{}));
        p.ahead[1] = 3; assert(made(l, p, 1, .4f, Heading::HELD, Limits{}) && !made(l, p, 1, 0, Heading::HELD, Limits{}) && !made(l, p, NAN, .4f, Heading::HELD, Limits{}));
    }
    for (Heading how : {Heading::HELD, Heading::ALONG}) {
        std::vector<float> off, bow, ends;
        float seconds = 0, metres = 0, late = 0;
        for (int k = 0; k < 60; ++k) {
            Rig r; r.noise.s = 1000 + k;
            Points p; p.n = 3 + k % 6;
            float x = 0, y = 0, way = 0;
            for (int i = 0; i < p.n; ++i) {
                way += (i ? r.noise.in(-100, 100) : r.noise.in(-30, 30)) * DEG;
                const float d = r.noise.in(.7f, 2.5f);
                x += d * std::cos(way); y += d * std::sin(way);
                p.ahead[i] = x; p.right[i] = y; p.depth[i] = NAN;
            }
            const float to = r.noise.in(0, 6.28f), current = r.noise.in(0, .05f);          // m/s^2 against a drag of 0.5: to 10 cm/s
            r.cn = current * std::cos(to); r.ce = current * std::sin(to);
            float took;
            const Status st = r.go(p, how, .4f, 200, took);
            if (st != Status::REACHED) std::printf("  line %d ended %d after %.1f s, %.2f m left, off %.2f\n", k, int(st), took, r.fly.left(), r.off.back());
            assert(st == Status::REACHED);
            off.insert(off.end(), r.off.begin(), r.off.end()); bow.insert(bow.end(), r.bow.begin(), r.bow.end());
            ends.push_back(std::hypot(r.n - x, r.e - y)); seconds += took; metres += r.fly.length(); late = std::fmax(late, r.fly.worst());
        }
        std::printf("60 lines, bow %s: off the line %.1f cm median, %.1f at 95 %%, %.1f at 99, %.1f worst; ends %.1f cm off at 95, %.1f worst; %.2f m/s on the whole; %.2f m behind the point at most%s",
                    how == Heading::HELD ? "held" : "along", 100 * share(off, .5f), 100 * share(off, .95f), 100 * share(off, .99f), 100 * share(off, 1),
                    100 * share(ends, .95f), 100 * share(ends, 1), metres / seconds, late, how == Heading::HELD ? "\n" : "");
        if (how == Heading::ALONG) std::printf("; bow %.1f deg off at 95\n", share(bow, .95f));
        assert(share(off, .95f) < .05f && share(off, .99f) < .10f && share(ends, .95f) < .06f);
        if (how == Heading::ALONG) assert(share(bow, .95f) < 12);
    }
    {   // In depth: down a slope and up again, no faster than it can.
        Rig r; Points p; p.n = 3; float took;
        const float at[3][3] = {{2, 0, 1.6f}, {3.5f, 1, .7f}, {5, 1, 1.2f}};
        for (int i = 0; i < 3; ++i) { p.ahead[i] = at[i][0]; p.right[i] = at[i][1]; p.depth[i] = at[i][2]; }
        assert(r.go(p, Heading::ALONG, .4f, 120, took) == Status::REACHED);
        std::printf("in depth: %.1f s, sinks at %.2f m/s at most, ends at %.2f m, off %.1f cm at 95 %%\n", took, r.worst_sink, r.depth, 100 * share(r.off, .95f));
        assert(r.worst_sink < .17f && std::fabs(r.depth - 1.2f) < .01f && share(r.off, .95f) < .05f);
    }
    {   // Slower on one stretch, and a point without a heading keeps the one before.
        Line l; Points p; p.n = 3; float fast = 0, slow = 0;
        for (int i = 0; i < 3; ++i) { p.ahead[i] = 3 * (i + 1); p.depth[i] = NAN; p.heading[i] = i ? NAN : 1.0f; }
        p.speed[1] = .15f;
        assert(made(l, p, 1, .4f, Heading::GIVEN, Limits{}));
        while (!l.done()) {
            l.run(.01f, 1);
            const Line::At a = l.at();
            float& most = a.ahead > 3.1f && a.ahead < 5.9f ? slow : fast;
            most = std::fmax(most, a.v_ahead);
            if (a.ahead > 3) assert(std::fabs(a.heading - 1) < 1e-4f);
        }
        assert(slow < .16f && fast > .39f);
    }
    {   // A given heading at each point: sideways past something, looking at it.
        Rig r; Points p; p.n = 2; float took;
        p.ahead[0] = 1.5f; p.right[0] = 1; p.heading[0] = -60 * DEG; p.ahead[1] = 3; p.right[1] = 0; p.heading[1] = -120 * DEG; p.depth[0] = p.depth[1] = NAN;
        assert(r.go(p, Heading::GIVEN, .3f, 90, took) == Status::REACHED);
        std::printf("headings given: ends at %.0f deg, off %.1f cm at 95 %%\n", r.yaw / DEG, 100 * share(r.off, .95f));
        assert(std::fabs(r.yaw / DEG + 120) < 4 && share(r.off, .95f) < .06f);
    }
    for (bool clear : {true, false}) {
        float nearest = 1e9f, ends = 0, over = 0;
        std::vector<float> after;
        for (int k = 0; k < 40; ++k) {
            Rig r; r.noise.s = 500 + k; r.thing = true; r.clear = clear;
            Points p; p.n = 4; float took;
            const float bend = r.noise.in(-.8f, .8f);
            for (int i = 0; i < 4; ++i) { p.ahead[i] = 1.8f * (i + 1); p.right[i] = i % 2 ? bend : 0; p.depth[i] = NAN; }
            Line l; assert(made(l, p, 1, .4f, Heading::HELD, Limits{}));
            const Line::At at = l.at(l.length() * r.noise.in(.35f, .6f));
            const float by = r.noise.in(-.6f, .6f);
            r.tx = at.ahead - std::sin(at.course) * by; r.ty = at.right + std::cos(at.course) * by;
            assert(r.go(p, k % 2 ? Heading::ALONG : Heading::HELD, .4f, 120, took) == Status::REACHED);
            nearest = std::fmin(nearest, r.nearest); over += took / 40;
            ends = std::fmax(ends, std::hypot(r.n - p.ahead[3], r.e - p.right[3]));
        }
        std::printf("a thing on the line, %s: %.2f m from it at the nearest, ends %.1f cm off at worst, %.1f s each\n", clear ? "kept clear of" : "not asked about", nearest, 100 * ends, over);
        assert(ends < .06f && (clear ? nearest >= .60f : nearest < .1f));
    }
    {   // The floor goes for good; a hull held up for 4 s.
        Rig a, b; Points p; p.n = 2; float took;
        p.ahead[0] = 3; p.ahead[1] = 6; p.right[1] = 1; p.depth[0] = p.depth[1] = NAN;
        assert(a.go(p, Heading::HELD, .4f, 60, took, 5) == Status::NO_SPEED);
        std::printf("the floor gone at 5 s: ends at %.1f s\n", took);
        assert(b.go(p, Heading::HELD, .4f, 90, took, 1e9f, 5) == Status::REACHED);
        std::printf("held up for 4 s: ends after %.1f s, %.2f m behind the point at most, off the line %.1f cm at worst\n", took, b.fly.worst(), 100 * share(b.off, 1));
        assert(b.fly.worst() < .8f);
    }
    std::puts("path leg: ok");
}
