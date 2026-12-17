// 200 Hz, so the edges this fixture makes 5 ms apart are a period apart.
#define SROT_ICM_ODR_CODE 0x07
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
static unsigned status_reads, burst_reads;
static bool interrupt_attached;
static bool defer_burst;
static uint32_t micros() { return host_millis ? host_millis*1000u : edge_us; }
enum class ReadResult { Complete, Deferred, Failed };
static constexpr int INPUT_PULLDOWN = 3, RISING = 1;
#define IRAM_ATTR
using TaskHandle_t = void*;
using BaseType_t = int;
static constexpr int pdFALSE = 0;
static int task;
static unsigned notifications, yields;
static void (*interrupt_handler)(void*);
static void* interrupt_arg;
static TaskHandle_t xTaskGetCurrentTaskHandle() { return &task; }
static void vTaskNotifyGiveFromISR(TaskHandle_t owner, int* shouldYield) {
    assert(owner == &task);
    ++notifications;
    *shouldYield = 1;
}
static void portYIELD_FROM_ISR() { ++yields; }
static void attachInterruptArg(int pin, void (*handler)(void*), void* arg, int edgeType) {
    assert(pin == PIN_ICM_INT && edgeType == RISING);
    interrupt_attached = true;
    interrupt_handler = handler;
    interrupt_arg = arg;
}
static void detachInterrupt(int) {
    interrupt_attached = false;
    interrupt_handler = nullptr;
}
static uint8_t bank, drive, intf4, intf6;
static bool dropInterfaceWrite, failInterfaceRead;
static void resetRegisters() {
    bank = 0;
    drive = 0x05;
    intf4 = 0x03;
    intf6 = 0x5f;
}
static void edge();
// The chip's FIFO: one packet 3 per data-ready edge, stamped by the chip's own clock.
static uint8_t fifo[64][16];
static unsigned fifoHead, fifoTail, produced, flushes, lastBurstBytes;
static bool invalidNext;
static void pushPacket(uint16_t tmst) {
    uint8_t* p = fifo[fifoTail++ % 64];
    const uint8_t sample[] = {0x68, 0x10,0,0,0,0xf0,0, 0,0,0,0,0x01,0x00, 0x19};
    memcpy(p, sample, sizeof sample);
    if (invalidNext) { p[7] = 0x80; p[8] = 0; invalidNext = false; }
    p[14] = tmst >> 8;
    p[15] = tmst & 0xff;
}
static void produce() {
    for (; produced < edges; ++produced)
        pushPacket(uint16_t(edge_us-(edges-1-produced)*5000u));  // the 200 Hz period
}

static bool write(uint8_t reg, uint8_t value) {
    if (reg == 0x4b && value == 0x02) { produce(); fifoHead = fifoTail; ++flushes; return true; }
    if (reg == 0x76) bank = value;
    else if (bank == 1 && reg == 0x7a) intf4 = value;
    else if (bank == 1 && reg == 0x7c) {
        if (!dropInterfaceWrite) intf6 = value;
    } else {
        assert(bank == 0);
        if (reg == 0x11 && value == 1) resetRegisters();
        if (reg == 0x13) drive = value;
    }
    return true;
}

static void edge() {
    ++edges;
    edge_us = edges*5000;
}


static bool read(uint8_t reg, uint8_t* bytes, unsigned len) {
    if (len == 1) {
        if (bank == 1) {
            if (failInterfaceRead) return false;
            assert(reg == 0x7a || reg == 0x7c);
            *bytes = reg == 0x7a ? intf4 : intf6;
            return true;
        }
        assert(bank == 0);
        if (reg == 0x75) *bytes = 0x42;
        else if (reg == 0x64) *bytes = 0x10;
        else if (reg == 0x13) *bytes = drive;
        else {
            assert(reg == 0x2d);
            ++status_reads;
            if (transfer_fails) return false;
            *bytes = int_status;
        }
        return true;
    }
    assert(reg == 0x30 && len % 16 == 0 && len <= 32);
    ++burst_reads;
    lastBurstBytes = len;
    produce();
    if (transfer_fails) return false;
    for (unsigned k = 0; k < len/16; ++k) {
        if (fifoHead == fifoTail) memset(bytes+16*k, 0xff, 16);
        else memcpy(bytes+16*k, fifo[fifoHead++ % 64], 16);
    }
    if (interrupt_during_read) edge();
    return true;
}

static ReadResult readResult(uint8_t reg, uint8_t* bytes, unsigned len) {
    if (len > 1 && defer_burst) return ReadResult::Deferred;
    return read(reg,bytes,len) ? ReadResult::Complete : ReadResult::Failed;
}

#include "icm_driver.inc"
}

int main() {
    using namespace icm42605;
    Sample sample;
    bool deferred = false;
    resetRegisters();
    failInterfaceRead = true;
    assert(!configureInterface() && bank == 0);
    failInterfaceRead = false;
    dropInterfaceWrite = true;
    assert(!configureInterface() && bank == 0 && intf6 == 0x5f);
    dropInterfaceWrite = false;
    intf4 |= 0x40;
    assert(configureInterface() && bank == 0);
    assert(intf4 == 0x03 && intf6 == 0x50 && drive == 0x09);
    auto take = [&](uint32_t stamp) {
        assert(pop(sample) && sample.stamp_us == stamp);
    };
    assert(!fill(sample, deferred) && burst_reads == 0);
    edge();
    assert(fill(sample, deferred) && lastBurstBytes == 16);
    take(5000);
    assert(!pop(sample) && !pending());
    assert(std::fabs(sample.accel.x-9.80665f) < 1e-6f);
    assert(std::fabs(sample.accel.z+9.80665f) < 1e-6f);
    assert(sample.gyro.z > .13f && sample.gyro.z < .14f);

    // The bus held through two edges: both samples, in order, a period apart.
    edge(); edge();
    assert(fill(sample, deferred) && lastBurstBytes == 32);
    take(10000); take(15000);
    assert(received_samples == 3 && missed_edges == 0 && sample.max_gap_us == 5000);

    // A sample landing during a read waits for the next pass, with its own stamp.
    edge();
    interrupt_during_read = true;
    assert(fill(sample, deferred));
    interrupt_during_read = false;
    take(20000);
    assert(fill(sample, deferred));
    take(25000);

    // More than a batch behind: the rest drain at once, no edge needed.
    edge(); edge(); edge();
    assert(fill(sample, deferred) && pending());
    take(30000); take(35000);
    assert(pending() && fill(sample, deferred));
    take(40000);
    assert(!pending() && received_samples == 8 && missed_edges == 0);

    // The chip's clock carries the stamps across its 16-bit wrap (65 536 us).
    for (unsigned i = 0; i < 20; ++i) {
        edge();
        assert(fill(sample, deferred));
        take(edge_us);
    }
    assert(sample.max_gap_us == 5000 && sample.late_gaps == 0);

    // The chip's clock runs 1 % fast against the host's: each newest sample is put back
    // on its edge, so the stamps never walk away from the host clock.
    {
        uint16_t chip = uint16_t(edge_us);
        for (unsigned i = 0; i < 10; ++i) {
            ++edges;
            edge_us += 5000;
            produced = edges;
            chip = uint16_t(chip+5050);
            pushPacket(chip);
            assert(fill(sample, deferred));
            take(edge_us);
        }
    }

    // A failed transfer flushes the FIFO and counts the samples it held.
    edge(); edge();
    transfer_fails = true;
    assert(!fill(sample, deferred) && flushes == 1 && missed_edges == 2);
    transfer_fails = false;
    edge();
    assert(fill(sample, deferred));
    take(edge_us);

    // A packet with no edge counted (one missed while detached): the timestamps
    // show the read is behind, and the newer one follows at once.
    const uint32_t base = edge_us;
    pushPacket(uint16_t(base+odrPeriodUs));
    ++edges;
    edge_us = base+2*odrPeriodUs;
    produced = edges;
    pushPacket(uint16_t(edge_us));
    assert(fill(sample, deferred));
    take(base+odrPeriodUs);
    assert(pending() && fill(sample, deferred));
    take(base+2*odrPeriodUs);

    // A sample the chip marks invalid is skipped and counted; an empty FIFO ends a read.
    const uint32_t missedBefore = missed_edges;
    invalidNext = true;
    edge();
    produce();
    edge();
    assert(fill(sample, deferred) && missed_edges == missedBefore+1);
    take(edge_us);
    ++edges;                  // an edge whose packet never came
    edge_us += odrPeriodUs;
    produced = edges;
    assert(!fill(sample, deferred) && !pending());

    // The host clock wraps between samples.
    const uint32_t widest = sample.max_gap_us, late = sample.late_gaps;
    sample.stamp_us = UINT32_MAX-2000;
    chained = false;
    ++edges;
    edge_us = 2999;
    assert(fill(sample, deferred));
    take(2999);
    assert(widest < 20000 && sample.max_gap_us == widest && sample.late_gaps == late);

    // A status bit alone can never publish a rate with a fresh timestamp.
    auto startStream = [&] {
        assert(!service(sample));
        host_millis += 10;
        assert(!service(sample));
        host_millis += 50;
        assert(!service(sample) && interrupt_attached);
        assert(bank == 0 && intf4 == 0x03 && intf6 == 0x50 && drive == 0x09);
        host_millis += 5;
        const auto before = edges;
        const auto previousWake = notifications;
        assert(interrupt_handler);
        interrupt_handler(interrupt_arg);
        assert(edges == before+1 && edge_us == micros());
        assert(notifications == previousWake+1 && yields == notifications);
        assert(service(sample) && sample.gpio_edges == edges);
    };
    host_millis = 1000;
    startStream();
    host_millis += 5;
    ++edges;
    edge_us = micros();
    defer_burst = true;
    assert(!service(sample) && sample.stamp_us != edge_us);
    ++host_millis;
    defer_burst = false;
    assert(service(sample) && sample.stamp_us == edge_us);

    host_millis += 5;
    ++edges;
    edge_us = micros();
    defer_burst = true;
    assert(!service(sample));
    host_millis += 4;
    defer_burst = false;
    // 4 ms late, which the register read refused to start: the FIFO still holds it.
    assert(service(sample) && sample.stamp_us == edge_us);
    const auto lastGood = sample.stamp_us;
    transfer_fails = true;
    host_millis += 35;
    assert(!service(sample) && sample.stalled_io == 1 && status_reads == 1);
    for (int tick = 0; tick < 25; ++tick) {
        host_millis += 5;
        ++edges;
        edge_us = millis()*1000u;
        assert(!service(sample) && sample.stamp_us == lastGood);
        assert(interrupt_attached && sample.restarts == 0);
        const auto afterBurst = burst_reads;
        assert(!service(sample) && burst_reads == afterBurst);
    }
    // A failed status read still provides no reason to reset after edges stop.
    host_millis += 105;
    assert(!service(sample) && status_reads == 2 && sample.restarts == 0);
    transfer_fails = false;
    ++edges;
    edge_us = millis()*1000u;
    assert(service(sample) && sample.stamp_us == edge_us && sample.restarts == 0);

    for (unsigned outage = 1; outage <= 2; ++outage) {
        const auto stamp = sample.stamp_us;
        host_millis += 35;
        int_status = outage == 1 ? 8 : 0;
        assert(!service(sample));
        const auto atFirstProbe = status_reads;
        ++host_millis;
        assert(!service(sample) && status_reads == atFirstProbe);
        assert(sample.stamp_us == stamp);
        host_millis += 64;
        assert(!service(sample) && !interrupt_attached && sample.restarts == outage);
        startStream();
    }
    assert(sample.stalled_ready == 1 && sample.stalled_io == 1 && sample.stalled_idle == 1);
    assert(sample.superseded_reads == 0 && sample.late_starts == 0 && sample.admission_deferrals == 2);
    puts("ICM FIFO acquisition: every sample in order, chip-clock stamps anchored to the edge, backlog, flush, invalid samples, restart and clock wrap PASS");
}
