// The one filter of everything on board (control/inertial_way.h) on a hull that is known: drag, thrust that comes and goes, turns, eddies of
// 4 cm/s2, a level that creeps by the gyro's noise and drift, an accelerometer's bias, a camera 14 times a second, 200 ms late, 1.1 cm/s off
// and claiming 2.6. Bars, written before the first run, over 40 swims of 100 s and then 10 s without the camera:
//   - the way swum in the blind 5 s is known to 8 cm in the median, 20 in 95 of 100; in 10 s to 15 and 35. By the thrust model alone it is
//     more than half as much again;
//   - it is honest: of the blind speeds 90 in 100 are within twice what it says they may be off, and it does not say more than 6 cm/s after 10 s;
//   - without a thrust model it still learns and is not worse than 60 cm in 10 s in the median;
//   - it is not trusted before it has watched the camera for 15 s, starts anew after a hole in the acceleration, and no wild number stays in it;
//   - a camera sample of long ago, of the future or out of order changes nothing.
#include "control/inertial_way.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <vector>

struct Noise {
    uint32_t s = 1;
    float flat() { s = s * 1664525u + 1013904223u; return ((s >> 8) + 1) * (1.0f / 16777218.0f); }
    float operator()() { const float a = flat(), b = flat(); return std::sqrt(-2 * std::log(a)) * std::cos(6.2831853f * b); }
};
static constexpr float DRAG[2] = {.45f, .8f}, DT = .002f;

struct World {
    inertial_way::Way way;
    Noise r;
    uint64_t now = 5000000;
    float n = 0, e = 0, vn = 0, ve = 0, yaw = 0, rate = 0, wn = 0, we = 0, ln = .15f, le = -.1f, push[2] = {0, 0}, bias[2] = {.03f, -.02f}, drift[2] = {.0006f, -.0004f};
    float mn = 0, me = 0, mvn = 0, mve = 0;             // the thrust model alone, from the moment the camera goes
    struct Shot { uint64_t us; float x, y; };
    std::vector<Shot> shots;
    bool model = true;
    explicit World(uint32_t seed) { r.s = seed; }
    void tick(bool camera) {
        now += 2000;
        const int k = int(now / 2000);
        if (k % 2000 == 0) { push[0] = .22f * (r.flat() < .5f ? -1 : 1) * (.5f + r.flat()); push[1] = r.flat() < .4f ? .15f * r() : 0; rate = r.flat() < .4f ? .4f * r() : 0; }
        yaw += rate * DT;
        const float c = std::cos(yaw), s = std::sin(yaw), keep = std::exp(-DT), add = .04f * std::sqrt(1 - keep * keep);
        wn = keep * wn + add * r(); we = keep * we + add * r();
        const float vx = c * vn + s * ve, vy = c * ve - s * vn, fx = push[0] - DRAG[0] * vx, fy = push[1] - DRAG[1] * vy;
        const float an = c * fx - s * fy + wn, ae = s * fx + c * fy + we;
        n += vn * DT; e += ve * DT; vn += an * DT; ve += ae * DT;
        ln += (c * drift[0] - s * drift[1]) * DT + 5e-4f * std::sqrt(DT) * r(); le += (s * drift[0] + c * drift[1]) * DT + 5e-4f * std::sqrt(DT) * r();
        const float hx = way.vx(), hy = way.vy();
        way.tick(now, an + ln + c * bias[0] - s * bias[1] + .03f * r(), ae + le + s * bias[0] + c * bias[1] + .03f * r(), yaw, model,
                 push[0] - DRAG[0] * hx, push[1] - DRAG[1] * hy, DRAG[0], DRAG[1]);
        const float gx = c * mvn + s * mve, gy = c * mve - s * mvn, ax = push[0] - DRAG[0] * gx, ay = push[1] - DRAG[1] * gy;
        mn += mvn * DT; me += mve * DT; mvn += (c * ax - s * ay) * DT; mve += (s * ax + c * ay) * DT;
        if (k % 35 == 0) shots.push_back({now, vx + .011f * r(), vy + .011f * r()});
        if (!shots.empty() && now - shots.front().us >= 200000) {
            if (camera) way.camera(shots.front().us, shots.front().x, shots.front().y, 6.8e-4f);
            shots.erase(shots.begin());
        }
    }
};
static float at(std::vector<float> v, float part) { std::sort(v.begin(), v.end()); return v[size_t(part * (v.size() - 1))]; }

int main() {
    std::vector<float> five, ten, bare, honest, says, alone;
    for (int run = 0; run < 40; ++run) {
        for (bool model : {true, false}) {
            World w(77 + run); w.model = model;
            for (int i = 0; i < 50000; ++i) { w.tick(true); if (i == 6000) assert(!w.way.learnt()); }
            assert(w.way.learnt());
            const float n0 = w.n, e0 = w.e;
            float n = 0, e = 0;
            w.mn = w.me = 0; w.mvn = w.vn; w.mve = w.ve;
            for (int i = 1; i <= 5000; ++i) {
                n += w.way.north() * DT; e += w.way.east() * DT;
                w.tick(false);
                if (model && i % 250 == 0) honest.push_back(std::hypot(w.way.north() - w.vn, w.way.east() - w.ve) / (1.41421f * w.way.sigma()));
                if (model && i == 2500) five.push_back(std::hypot(n - (w.n - n0), e - (w.e - e0)));
            }
            const float off = std::hypot(n - (w.n - n0), e - (w.e - e0));
            if (model) { ten.push_back(off); says.push_back(w.way.sigma()); alone.push_back(std::hypot(w.mn - (w.n - n0), w.me - (w.e - e0))); } else bare.push_back(off);
        }
    }
    std::printf("blind 5 s: %.1f cm in the median, %.1f at 95 %%; 10 s: %.1f, %.1f; by the thrust model alone %.1f, %.1f; without one %.1f, %.1f\n",
                100 * at(five, .5f), 100 * at(five, .95f), 100 * at(ten, .5f), 100 * at(ten, .95f), 100 * at(alone, .5f), 100 * at(alone, .95f), 100 * at(bare, .5f), 100 * at(bare, .95f));
    int within = 0; for (float h : honest) within += h < 2;
    std::printf("within twice what it says: %.0f of 100; after 10 s it says %.1f cm/s\n", 100.0f * within / honest.size(), 100 * at(says, .5f));
    assert(at(five, .5f) < .08f && at(five, .95f) < .20f && at(ten, .5f) < .15f && at(ten, .95f) < .35f && at(alone, .5f) > 1.5f * at(ten, .5f));
    assert(within >= .9f * honest.size() && at(says, .5f) < .06f && at(bare, .5f) < .60f);
    {
        World w(5);
        for (int i = 0; i < 20000; ++i) w.tick(true);
        const float n = w.way.north();
        assert(!w.way.camera(w.now + 10000, 1, 1, 1e-3f) && !w.way.camera(w.now - 900000, 1, 1, 1e-3f) && !w.way.camera(w.now - 200000, NAN, 1, 1e-3f));
        assert(!w.way.camera(w.now - 300000, 1, 1, 1e-3f) && w.way.north() == n);           // older than the last it took
        w.way.tick(w.now + 2000, NAN, 0, 0, false, 0, 0, 0, 0);
        assert(!w.way.begun() && !w.way.learnt());
        w.now += 2000; for (int i = 0; i < 20000; ++i) w.tick(true);
        assert(w.way.learnt());
        w.now += 300000; w.shots.clear(); w.tick(true);
        assert(!w.way.learnt());                    // a hole of 0.3 s: whatever happened in it was not felt
        for (int i = 0; i < 20000; ++i) { if (i == 9000) w.way.camera(w.now - 150000, 3, -3, 6.8e-4f); w.tick(true); }
        assert(std::hypot(w.way.north() - w.vn, w.way.east() - w.ve) < .05f);       // one wild sample is outlived
    }
    std::puts("inertial way: ok");
}
