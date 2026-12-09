#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "config.h"
#include "drivers/icm42605.h"

using icm42605::Sample;
static uint32_t edge_us, edges, consumed, received_samples, missed_edges;
static bool interrupt_during_read, transfer_fails;

static void edge() {
    ++edges;
    edge_us = edges*5000;
}

static bool read(uint8_t reg, uint8_t* bytes, unsigned len) {
    assert(reg == 0x1f && len == 12);
    if (transfer_fails) return false;
    const uint8_t sample[] = {0x10,0,0,0,0xf0,0,0,0,0,0,0x01,0x00};
    memcpy(bytes, sample, sizeof(sample));
    if (interrupt_during_read) edge();
    return true;
}

#include "icm_driver.inc"

int main() {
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
    puts("ICM direct acquisition: coherent samples, skipped edges, timeout gaps and clock wrap PASS");
}
