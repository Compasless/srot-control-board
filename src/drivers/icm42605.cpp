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
// Output data rate code (ICM-42605 GYRO_CONFIG0/ACCEL_CONFIG0): 0x07 = 200 Hz (the
// commissioned rate), 0x0f = 500 Hz, 0x06 = 1 kHz. A build may choose another.
#ifndef SROT_ICM_ODR_CODE
#define SROT_ICM_ODR_CODE 0x07
#endif
constexpr uint8_t odr200Hz = SROT_ICM_ODR_CODE;
constexpr uint8_t bankSelect = 0x76;
constexpr uint8_t driveConfig = 0x13;
constexpr uint8_t interfaceConfig4 = 0x7a; // bank 1
constexpr uint8_t interfaceConfig6 = 0x7c; // bank 1
constexpr uint8_t intStatus = 0x2d;
constexpr uint8_t dataReadyFlag = 1u << 3;
constexpr uint32_t latestReadStartUs = 4000;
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

bool readLatest(Sample& sample, bool& deferred) {
    const uint32_t sequence = edges;
    if (sequence == consumed) return false;
    const uint32_t stamp = edge_us;
    uint8_t bytes[12];
    if (!stamp || micros()-stamp >= latestReadStartUs) {
        ++sample.late_starts;
        return false;
    }
    const auto result = readResult(0x1f, bytes, sizeof(bytes));
    deferred = result == ReadResult::Deferred;
    if (deferred) ++sample.admission_deferrals;
    if (result != ReadResult::Complete) return false;
    if (sequence != edges) {
        ++sample.superseded_reads;
        return false;
    }
    constexpr float accel = 9.80665f/4096.f, gyro = .01745329252f/32.768f;
    sample.accel = {scaledWord(bytes,accel),scaledWord(bytes+2,accel),scaledWord(bytes+4,accel)};
    sample.gyro = {scaledWord(bytes+6,gyro),scaledWord(bytes+8,gyro),scaledWord(bytes+10,gyro)};
    if (sample.stamp_us) {
        const uint32_t gap = stamp-sample.stamp_us;
        if (gap > sample.max_gap_us) sample.max_gap_us = gap;
        if (gap >= ICM_GYRO_FRESHNESS_US) ++sample.late_gaps;
    }
    sample.stamp_us = stamp;
    missed_edges += sequence-consumed-1;
    consumed = sequence;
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
    if (stage == Stage::Running && sample.gpio_edges == consumed && now-last_seen < 35) return false;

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
            write(0x4f, 0x20 | odr200Hz) && // ±1000 °/s
            write(0x50, 0x20 | odr200Hz) && // ±8 g
            write(0x4e, 0x0f)) {
            stage = Stage::EnableInterrupt;
            due = millis() + 50;
        } else {
            stage = Stage::Probe;
            due = now + 100;
        }
    } else if (stage == Stage::EnableInterrupt) {
        pinMode(PIN_ICM_INT, INPUT_PULLDOWN);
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
        if (sample.gpio_edges != attemptedEdge) {
            bool deferred = false;
            const bool received = readLatest(sample, deferred);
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

uint32_t missed() { return missed_edges; }
uint32_t ioErrors() { return io_errors; }
uint32_t received() { return received_samples; }
} // namespace icm42605
#endif
