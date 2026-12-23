#include "drivers/icm42605.h"

#ifdef SROT_ICM42605
#include <Arduino.h>
#include <driver/i2c.h>
#include <freertos/task.h>
#include "config.h"

namespace icm42605 {
namespace {
static_assert(I2C0_FREQ == 400000, "Requalify the navigation bus transfer budget at the new clock");
constexpr uint8_t address = 0x68;
constexpr uint8_t identity = 0x42;
// Output data rate code (ICM-42605 GYRO_CONFIG0/ACCEL_CONFIG0): 0x0f = 500 Hz, so the
// 500 Hz control loop has a new gyro sample every tick instead of one in 2.5 (owner,
// 2026-12-18; benched on srot #199: 490/s, no control loss). 0x07 = 200 Hz, the rate
// first flown in water; 0x06 = 1 kHz. A build may choose another.
#ifndef SROT_ICM_ODR_CODE
#define SROT_ICM_ODR_CODE 0x0f
#endif
constexpr uint8_t odrCode = SROT_ICM_ODR_CODE;
constexpr uint32_t odrPeriodUs = odrCode == 0x0f ? 2000 : odrCode == 0x06 ? 1000 : 5000;
// GYRO_ACCEL_CONFIG0 (0x52): the UI low-pass for gyro (bits 3:0) and accel (7:4), held at
// the bandwidth the controller was tuned in water against: 200 Hz with the reset setting 1,
// 92.3 Hz 3 dB. Bandwidth is max(400 Hz, ODR) over a divisor, 2nd order at reset (0x51
// 0x16, 0x53 0x0D). Datasheet tables (IIM-42652 DS-000440 5.5.2, the same filter block):
//   ODR 200, setting 1: 92.3 Hz, group delay 5.1 ms (what flew)
//   ODR 500, setting 2: 95.8 Hz, group delay 4.7 ms
//   ODR 1k,  setting 4: 97.1 Hz, group delay 3.7 ms
// so a faster ODR buys latency (filter and sample age), not more vibration.
constexpr uint8_t uiFilter = odrCode == 0x0f ? 0x22 : odrCode == 0x06 ? 0x44 : 0x11;
static_assert(odrCode == 0x07 || odrCode == 0x0f || odrCode == 0x06,
              "choose the 0x52 UI filter that holds ~92 Hz at this ODR (datasheet 5.5.2)");
constexpr uint8_t bankSelect = 0x76;
constexpr uint8_t driveConfig = 0x13;
constexpr uint8_t interfaceConfig4 = 0x7a; // bank 1
constexpr uint8_t interfaceConfig6 = 0x7c; // bank 1
constexpr uint8_t intStatus = 0x2d;
constexpr uint8_t dataReadyFlag = 1u << 3;
constexpr uint8_t fifoData = 0x30;
constexpr uint8_t signalPathReset = 0x4b, fifoFlush = 0x02;
constexpr unsigned fifoPacket = 16, fifoBatch = 2;
constexpr TickType_t transactionWait = pdMS_TO_TICKS(4);
volatile uint32_t edge_us;
volatile uint32_t edges;
uint32_t consumed, missed_edges, received_samples, io_errors;

void IRAM_ATTR dataReady(void* owner) {
    edge_us = micros();
    ++edges;
    BaseType_t shouldYield = pdFALSE;
    vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(owner), &shouldYield);
    if (shouldYield) portYIELD_FROM_ISR();
}

enum class ReadResult { Complete, Deferred, Failed };

ReadResult readResult(uint8_t reg, uint8_t* data, uint8_t size) {
    // Arduino Wire owns BNO/Bar30 buffers. The ESP-IDF port mutex serializes
    // this independent command buffer with those devices' transactions.
    const auto result = i2c_master_write_read_device(I2C_NUM_0, address, &reg, 1,
                                                     data, size, transactionWait);
    if (result == ESP_OK) return ReadResult::Complete;
    if (result == ESP_ERR_NOT_FINISHED) return ReadResult::Deferred;
    ++io_errors;
    return ReadResult::Failed;
}

bool read(uint8_t reg, uint8_t* data, uint8_t size) {
    return readResult(reg, data, size) == ReadResult::Complete;
}

bool write(uint8_t reg, uint8_t value) {
    const uint8_t data[] = {reg, value};
    if (i2c_master_write_to_device(I2C_NUM_0, address, data, sizeof(data),
                                   transactionWait) == ESP_OK) return true;
    ++io_errors;
    return false;
}

bool setField(uint8_t reg, uint8_t mask, uint8_t value) {
    uint8_t original, updated;
    if (!read(reg, &original, 1)) return false;
    if ((original & mask) == value) return true;
    return write(reg, (original & ~mask) | value) &&
           read(reg, &updated, 1) && (updated & mask) == value;
}

bool configureInterface() {
    // DS-000292 section 12.3. Use I2C with a GPIO interrupt. Disable the
    // I3C SDR/DDR and optional in-band IRQ modes while keeping I3C_EN set.
    if (!write(bankSelect, 1)) return false;
    const bool config = setField(interfaceConfig4, 0x40, 0) &&
                        setField(interfaceConfig6, 0x1f, 0x10);
    if (!write(bankSelect, 0) || !config) return false;
    return setField(driveConfig, 0x3f, 0x09);
}

uint16_t word(const uint8_t* data) {
    return (uint16_t(data[0]) << 8) | data[1];
}

float scaledWord(const uint8_t* data, float scale) {
    return static_cast<int16_t>(word(data))*scale;
}

// The FIFO keeps every sample whatever the shared bus does: a BNO or Bar30 transfer
// holding the port at a data-ready edge used to cost that sample (ICM_OVR,
// measured-bars 127). Packet 3 is 16 bytes: header, accel and gyro big-endian, an
// 8-bit temperature and a 16-bit ODR timestamp in microseconds of the ICM's clock.
// Each sample is stamped from that timestamp, chained from the one before it, and the
// newest of a read that empties the FIFO is anchored to the data-ready edge it raised.
struct Queued { rotation::Vector gyro, accel; uint32_t stamp; };
Queued queued[fifoBatch];
unsigned queuedCount, queuedNext;
uint32_t fifoBacklog;            // packets the last count left behind
bool chained;
uint16_t chainTmst;
uint32_t chainStamp;

void resetFifoState() {
    queuedCount = queuedNext = fifoBacklog = 0;
    chained = false;
}

int16_t signedWord(const uint8_t* data) { return static_cast<int16_t>(word(data)); }

// One transaction a pass, sized by the data-ready edges since the last: a count read
// first doubled the ICM's transactions and starved the BNO (bench, measured-bars 127).
// At most fifoBatch packets, about 0.75 ms on the wire, so neither device holds the port
// for long. A read past the newest packet returns the empty header. Edges and packets
// can disagree (an edge missed while the interrupt was detached); the timestamps show it
// and a backlog drains on the passes that follow at once.
bool fill(Sample& sample, bool& deferred) {
    // The count and its time come from one edge: an interrupt between the two reads
    // would give an older sample the newer edge's time.
    uint32_t sequence, edgeStamp;
    do {
        sequence = edges;
        edgeStamp = edge_us;
    } while (sequence != edges);
    if (sequence == consumed && !fifoBacklog) return false;
    const uint32_t wanted = sequence-consumed+(fifoBacklog ? 1 : 0);
    const unsigned take = wanted < 1 ? 1 : wanted > fifoBatch ? fifoBatch : wanted;
    const uint32_t available = wanted;
    uint8_t bytes[fifoBatch*fifoPacket];
    const auto result = readResult(fifoData, bytes, take*fifoPacket);
    deferred = result == ReadResult::Deferred;
    if (deferred) ++sample.admission_deferrals;
    if (result == ReadResult::Deferred) return false;
    consumed = sequence;
    if (result != ReadResult::Complete) {
        // A transfer that failed part way may leave the FIFO's read point inside a packet.
        // Start again from an empty FIFO; the samples it held are lost, and counted.
        write(signalPathReset, fifoFlush);
        missed_edges += available;
        resetFifoState();
        return false;
    }
    fifoBacklog = available > take ? available-take : 0;
    queuedCount = queuedNext = 0;
    constexpr float accel = 9.80665f/4096.f, gyro = .01745329252f/32.768f;
    for (unsigned k = 0; k < take; ++k) {
        const uint8_t* packet = bytes+k*fifoPacket;
        const uint8_t header = packet[0];
        if (header & 0x80) {          // the FIFO ran empty
            fifoBacklog = 0;
            break;
        }
        bool valid = (header & 0x60) == 0x60;
        for (unsigned i = 1; valid && i < 13; i += 2) valid = signedWord(packet+i) != INT16_MIN;
        if (!valid) {                 // not an accel and gyro sample, or marked invalid
            ++missed_edges;
            chained = false;
            continue;
        }
        const bool timed = (header & 0x0c) == 0x08;
        const uint16_t tmst = word(packet+14);
        const uint16_t delta = static_cast<uint16_t>(tmst-chainTmst);
        uint32_t stamp;
        if (chained && timed && delta && delta <= 4*odrPeriodUs) stamp = chainStamp+delta;
        else stamp = edgeStamp-(take-1-k)*odrPeriodUs;
        chained = timed;
        chainTmst = tmst;
        chainStamp = stamp;
        auto& q = queued[queuedCount++];
        q.accel = {signedWord(packet+1)*accel, signedWord(packet+3)*accel, signedWord(packet+5)*accel};
        q.gyro = {signedWord(packet+7)*gyro, signedWord(packet+9)*gyro, signedWord(packet+11)*gyro};
        q.stamp = stamp;
    }
    if (queuedCount && !fifoBacklog) {
        // The newest sample read should be the one that raised the newest edge. Older by
        // a period or more on the chip's clock: packets remain, so read on. Within half a
        // period: anchor the chain to the edge. Newer: one landed during the read; keep
        // the chain's stamps and start a new chain.
        const int32_t error = static_cast<int32_t>(edgeStamp-queued[queuedCount-1].stamp);
        const int32_t half = static_cast<int32_t>(odrPeriodUs/2);
        if (chained && error >= half) fifoBacklog = 1;
        else if (error > -half && error < half) {
            for (unsigned k = 0; k < queuedCount; ++k) queued[k].stamp += error;
            chainStamp += error;
        } else chained = false;
    }
    return queuedCount != 0;
}

bool pop(Sample& sample) {
    if (queuedNext >= queuedCount) return false;
    const auto& q = queued[queuedNext++];
    sample.accel = q.accel;
    sample.gyro = q.gyro;
    if (sample.stamp_us) {
        const uint32_t gap = q.stamp-sample.stamp_us;
        if (gap > sample.max_gap_us) sample.max_gap_us = gap;
        if (gap >= ICM_GYRO_FRESHNESS_US) ++sample.late_gaps;
    }
    sample.stamp_us = q.stamp;
    ++received_samples;
    return true;
}
} // namespace

bool service(Sample& sample) {
    enum class Stage { Probe, Configure, EnableInterrupt, Running };
    static Stage stage = Stage::Probe;
    static uint32_t due = 0;
    static uint32_t last_seen = 0;
    static bool stall_probed = false;
    static uint32_t lastRecoveryCheck = 0;
    static uint32_t lastEdgeSeen = 0;
    static uint32_t observedEdges = 0;
    static uint32_t attemptedEdge = 0;
    const uint32_t now = millis();
    sample.gpio_edges = edges;
    if (sample.gpio_edges != observedEdges) {
        observedEdges = sample.gpio_edges;
        lastEdgeSeen = now;
    }
    if (stage != Stage::Running && static_cast<int32_t>(now-due) < 0) return false;
    if (stage == Stage::Running && pop(sample)) {
        last_seen = now;
        return true;
    }
    if (stage == Stage::Running && sample.gpio_edges == consumed && !fifoBacklog &&
        now-last_seen < 35) return false;

    if (stage == Stage::Probe) {
        uint8_t id;
        if (write(bankSelect, 0) && read(0x75, &id, 1) && id == identity && write(0x11, 1)) {
            stage = Stage::Configure;
            due = millis() + 10;
        } else due = now + 100;
    } else if (stage == Stage::Configure) {
        uint8_t config;
        if (configureInterface() && read(0x64, &config, 1) && write(0x64, config & ~0x10) &&
            write(0x14, 0x03) &&
            write(0x4f, 0x20 | odrCode) && // ±1000 °/s
            write(0x50, 0x20 | odrCode) && // ±8 g
            write(0x52, uiFilter) &&
            write(0x5f, 0x47) &&              // FIFO: partial reads resume; accel, gyro, temp
            write(0x16, 0x40) &&              // FIFO: stream
            write(0x4e, 0x0f)) {
            stage = Stage::EnableInterrupt;
            due = millis() + 50;
        } else {
            stage = Stage::Probe;
            due = now + 100;
        }
    } else if (stage == Stage::EnableInterrupt) {
        pinMode(PIN_ICM_INT, INPUT_PULLDOWN);
        resetFifoState();
        write(signalPathReset, fifoFlush);
        consumed = edges;
        attachInterruptArg(PIN_ICM_INT, dataReady, xTaskGetCurrentTaskHandle(), RISING);
        if (write(0x65, 0x08)) {
            stage = Stage::Running;
            last_seen = now;
            lastEdgeSeen = now;
            stall_probed = false;
        } else {
            detachInterrupt(PIN_ICM_INT);
            stage = Stage::Probe;
            due = now + 100;
        }
    } else {
        // A failed read leaves the old sample available for freshness checks.
        // Wait for the next conversion before putting another burst on the bus.
        if (sample.gpio_edges != attemptedEdge || fifoBacklog) {
            bool deferred = false;
            const bool received = fill(sample, deferred) && pop(sample);
            // A deferred transfer put no bytes on the bus. The next service
            // pass may still read this edge if the conversion has not advanced.
            if (!deferred) attemptedEdge = sample.gpio_edges;
            if (received) {
                last_seen = now;
                stall_probed = false;
                return true;
            }
        }
        if (!stall_probed && now-last_seen >= 35) {
            // The attitude sample has already expired. Query the chip once
            // so the outage retains diagnostic evidence.
            stall_probed = true;
            uint8_t status;
            if (!read(intStatus, &status, 1)) ++sample.stalled_io;
            else if (status & dataReadyFlag) ++sample.stalled_ready;
            else ++sample.stalled_idle;
        }
        if (now-last_seen >= 100 && now-lastEdgeSeen >= 100 &&
            now-lastRecoveryCheck >= 35) {
            lastRecoveryCheck = now;
            uint8_t status;
            // Reset only after the chip answers and its data-ready edges have
            // stopped. A blocked bus can leave the IMU converting normally.
            if (!read(intStatus, &status, 1) || sample.gpio_edges != edges) return false;
            detachInterrupt(PIN_ICM_INT);
            missed_edges += edges-consumed;
            ++sample.restarts;
            stage = Stage::Probe;
            due = now;
        }
    }
    return false;
}

bool pending() { return queuedNext < queuedCount || fifoBacklog; }

uint32_t missed() { return missed_edges; }
uint32_t ioErrors() { return io_errors; }
uint32_t received() { return received_samples; }
} // namespace icm42605
#endif
