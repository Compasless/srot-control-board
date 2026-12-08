#include "comms/vision_speed_bench.h"

#include <cassert>
#include <limits>

int main() {
    vision_speed_bench::Receiver rx;
    const uint64_t now = 1000000;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    assert(!rx.fresh(now));
    assert(!rx.observe(false, now, 999000, 0.3f, -0.2f, 0.1f, 0.2f));
    assert(!rx.observe(true, now, 0, 0.3f, -0.2f, 0.1f, 0.2f));
    assert(!rx.observe(true, now, now - rx.maxAgeUs, 0.3f, -0.2f, 0.1f, 0.2f));
    assert(!rx.observe(true, now, now + 1, 0.3f, -0.2f, 0.1f, 0.2f));
    assert(!rx.observe(true, now, 999000, nan, -0.2f, 0.1f, 0.2f));
    assert(!rx.observe(true, now, 999000, 3.1f, -0.2f, 0.1f, 0.2f));
    assert(!rx.observe(true, now, 999000, 0.3f, -0.2f, 0.0f, 0.2f));
    assert(!rx.observe(true, now, 999000, 0.3f, -0.2f, 0.1f, nan));
    assert(rx.observe(true, now, 999000, 0.3f, -0.2f, 0.1f, 0.2f));
    assert(rx.capture_us == 999000 && rx.receive_age_us == 1000);
    assert(rx.x == 0.3f && rx.y == -0.2f);
    assert(!rx.observe(true, now, 999000, -0.3f, 0.2f, 0.1f, 0.2f));
    assert(!rx.observe(true, now, 998999, -0.3f, 0.2f, 0.1f, 0.2f));
    assert(rx.accepted == 1 && rx.rejected == 10);
    assert(rx.fresh(999000 + rx.maxAgeUs - 1));
    assert(!rx.fresh(999000 + rx.maxAgeUs));
}
