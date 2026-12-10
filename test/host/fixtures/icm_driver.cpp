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
static bool write(uint8_t reg, uint8_t value) {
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
    assert(reg == 0x1f && len == 12);
    ++burst_reads;
    if (transfer_fails) return false;
    const uint8_t sample[] = {0x10,0,0,0,0xf0,0,0,0,0,0,0x01,0x00};
    memcpy(bytes, sample, sizeof(sample));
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
    assert(!readLatest(sample, deferred));
    edge();
    assert(readLatest(sample, deferred) && sample.stamp_us == 5000);
    assert(std::fabs(sample.accel.x-9.80665f) < 1e-6f);
    assert(std::fabs(sample.accel.z+9.80665f) < 1e-6f);
    assert(sample.gyro.z > .13f && sample.gyro.z < .14f);

    edge();
    transfer_fails = true;
    assert(!readLatest(sample, deferred) && sample.stamp_us == 5000 && consumed == 1);
    transfer_fails = false;
    interrupt_during_read = true;
    assert(!readLatest(sample, deferred) && sample.stamp_us == 5000 && consumed == 1);
    interrupt_during_read = false;

    edge();
    assert(readLatest(sample, deferred) && sample.stamp_us == 20000);
    assert(received_samples == 2 && missed_edges == 2 && consumed == 4);
    assert(sample.max_gap_us == 15000 && sample.late_gaps == 0);
    ++edges;
    edge_us = 40000;
    assert(readLatest(sample, deferred) && sample.max_gap_us == 20000 && sample.late_gaps == 1);
    sample.stamp_us = UINT32_MAX-2000;
    ++edges;
    edge_us = 2999;
    assert(readLatest(sample, deferred) && sample.max_gap_us == 20000 && sample.late_gaps == 1);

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
    assert(!service(sample) && sample.stamp_us != edge_us);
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
    assert(sample.superseded_reads == 1 && sample.late_starts == 1 && sample.admission_deferrals == 2);
    puts("ICM direct acquisition: coherent samples, gap evidence, restart and clock wrap PASS");
}
