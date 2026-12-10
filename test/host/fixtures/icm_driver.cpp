#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "Arduino.h"
#include "config.h"
#include "drivers/icm42605.h"

namespace icm42605 {
static uint32_t edge_us, edges, consumed, received_samples, missed_edges;
static bool interrupt_during_read, transfer_fails;
static uint8_t int_status = 8;
static unsigned status_reads;
static bool interrupt_attached;
static constexpr int INPUT_PULLDOWN = 3, RISING = 1;
static void dataReady() {}
static void attachInterrupt(int, void(*)(), int) { interrupt_attached = true; }
static void detachInterrupt(int) { interrupt_attached = false; }
static bool write(uint8_t, uint8_t) { return true; }

static void edge() {
    ++edges;
    edge_us = edges*5000;
}

static bool read(uint8_t reg, uint8_t* bytes, unsigned len) {
    if (len == 1) {
        if (reg == 0x75) *bytes = 0x42;
        else if (reg == 0x64) *bytes = 0x10;
        else {
            assert(reg == 0x2d);
            ++status_reads;
            if (transfer_fails) return false;
            *bytes = int_status;
        }
        return true;
    }
    assert(reg == 0x1f && len == 12);
    if (transfer_fails) return false;
    const uint8_t sample[] = {0x10,0,0,0,0xf0,0,0,0,0,0,0x01,0x00};
    memcpy(bytes, sample, sizeof(sample));
    if (interrupt_during_read) edge();
    return true;
}

#include "icm_driver.inc"
}

int main() {
    using namespace icm42605;
    Sample sample;
    assert(!readLatest(sample));
    edge();
    assert(readLatest(sample) && sample.stamp_us == 5000);
    assert(std::fabs(sample.accel.x-9.80665f) < 1e-6f);
    assert(std::fabs(sample.accel.z+9.80665f) < 1e-6f);
    assert(sample.gyro.z > .13f && sample.gyro.z < .14f);

    edge();
    transfer_fails = true;
    assert(!readLatest(sample) && sample.stamp_us == 5000 && consumed == 1);
    transfer_fails = false;
    interrupt_during_read = true;
    assert(!readLatest(sample) && sample.stamp_us == 5000 && consumed == 1);
    interrupt_during_read = false;

    edge();
    assert(readLatest(sample) && sample.stamp_us == 20000);
    assert(received_samples == 2 && missed_edges == 2 && consumed == 4);
    assert(sample.max_gap_us == 15000 && sample.late_gaps == 0);
    ++edges;
    edge_us = 40000;
    assert(readLatest(sample) && sample.max_gap_us == 20000 && sample.late_gaps == 1);
    sample.stamp_us = UINT32_MAX-2000;
    ++edges;
    edge_us = 2999;
    assert(readLatest(sample) && sample.max_gap_us == 20000 && sample.late_gaps == 1);

    // Stalls are probed only after the freshness limit and only once per
    // outage. A status bit alone can never publish a rate with a fresh time.
    auto startStream = [&] {
        assert(!service(sample));
        host_millis += 10;
        assert(!service(sample));
        host_millis += 50;
        assert(!service(sample) && interrupt_attached);
        host_millis += 5;
        ++edges;
        edge_us = millis()*1000;
        assert(service(sample) && sample.gpio_edges == edges);
    };
    host_millis = 1000;
    startStream();
    for (unsigned outage = 1; outage <= 3; ++outage) {
        const auto stamp = sample.stamp_us;
        host_millis += 34;
        assert(!service(sample) && status_reads == outage-1);
        ++host_millis;
        transfer_fails = outage == 2;
        int_status = outage == 1 ? 8 : 0;
        assert(!service(sample) && status_reads == outage);
        ++host_millis;
        assert(!service(sample) && status_reads == outage);
        assert(sample.stamp_us == stamp);
        host_millis += 64;
        assert(!service(sample) && !interrupt_attached && sample.restarts == outage);
        transfer_fails = false;
        host_millis += 100;
        startStream();
    }
    assert(sample.stalled_ready == 1 && sample.stalled_io == 1 && sample.stalled_idle == 1);
    puts("ICM direct acquisition: coherent samples, gap evidence, restart and clock wrap PASS");
}
