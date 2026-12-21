#include "comms/vision_speed_bench.h"

#include <cassert>
#include <cmath>
#include <cstdio>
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
    using namespace vision_speed_bench;
    // Each rejection above has one cause (#226): source 1, not newer 3 (stamp 0,
    // the duplicate, the time-reversed), future 1, expired 1, invalid 4.
    assert(rx.rejected_by[REJECT_SOURCE] == 1 && rx.rejected_by[REJECT_NOT_NEWER] == 3);
    assert(rx.rejected_by[REJECT_FUTURE] == 1 && rx.rejected_by[REJECT_EXPIRED] == 1);
    assert(rx.rejected_by[REJECT_INVALID] == 4);
    int32_t sum = 0;
    for (int i = 0; i < REJECT_COUNT; ++i) sum += rx.rejected_by[i];
    assert(sum == rx.rejected);

    // The receiver limit is 400 ms: 399 ms is taken, 400 is not. The 249/251 ms
    // edge is the fused leg's settle age (fused_distance.h), not the receiver's:
    // both are taken here.
    Receiver edge;
    const uint64_t t = 5000000;
    assert(edge.observe(true, t, t - 251000, .1f, 0, .1f, .1f));
    assert(edge.observe(true, t + 1000, t + 1000 - 249000, .1f, 0, .1f, .1f));
    Receiver age;
    assert(age.observe(true, t, t - 399999, .1f, 0, .1f, .1f));
    assert(!age.observe(true, t + 10, t + 10 - 400000, .1f, 0, .1f, .1f));
    assert(age.rejected_by[REJECT_EXPIRED] == 1);

    // The record: exact counts, the cause columns and the capture stamp.
    float rec[58] = {};
    packRecord(rx, 7, 2, rec);
    assert(rec[0] == RECORD_FORMAT && rec[1] == 1 && rec[2] == 7 && rec[3] == 2);
    assert(rec[4] == 1 && rec[5] == 3 && rec[6] == 1 && rec[7] == 1 && rec[8] == 4);
    assert(rec[9] == 1.0f);                         // 1000 us receive age
    const uint64_t cap = (uint64_t(rec[10]) << 24) | uint64_t(rec[11]);
    assert(cap == rx.capture_us);
    Receiver big; big.capture_us = (uint64_t(1) << 40) + 12345; big.accepted = 1;
    packRecord(big, 0, 0, rec);
    assert(((uint64_t(rec[10]) << 24) | uint64_t(rec[11])) == big.capture_us);
    Receiver none; packRecord(none, 0, 0, rec);
    assert(std::isnan(rec[9]));                     // no sample yet: no age, never 0
    puts("vision speed receiver: classified rejects, 399/400 ms limit, record PASS");
}
