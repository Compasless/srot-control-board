// =============================================================================
//  drivers/sd_log — implementation (framework SD over VSPI)
// =============================================================================

#include "drivers/sd_log.h"
#include <FS.h>
#include <SD.h>
#include "config.h"
#include "comms/params.h"
#include <atomic>
#ifdef SROT_ICM_CONTROL
#include "drivers/pid_ring.h"
#endif
#ifdef SROT_ICM_VIBRATION_LOG
#include <esp_timer.h>
#include "control/mixer.h"
#include "drivers/icm42605.h"
#include "state_types.h"
#endif

namespace sd_log {

static File s_file;
static std::atomic<bool> s_ok{false};
#ifdef SROT_ICM_CONTROL
static pid_log::Ring<64> s_pid;
static File s_pid_file;
static char s_pid_path[16];
static std::atomic<bool> s_pid_failed{false}, s_pid_open{false};

bool pidAvailable() {
    return healthy() && !s_pid_failed.load(std::memory_order_acquire);
}

bool pidRecording() {
    return pidAvailable() && s_pid_open.load(std::memory_order_acquire) && g_params.ctrl_trace == 1;
}

uint32_t pidDrops() { return s_pid.drops(); }

void queuePid(const control_trace::Slot* sample, bool enabled) {
    if (enabled) s_pid.push(sample);
    else s_pid.finish();
}

static bool pidError() {
    s_pid_failed.store(true, std::memory_order_release);
    s_pid_file.close();
    return false;
}

bool servicePid(uint32_t now) {
    static uint32_t lastFlush;
    static bool dirty;
    if (!pidAvailable()) return true;
    const bool enabled = g_params.ctrl_trace == 1;
    const auto write = [](const void* data, size_t size) {
        return s_pid_file.write(static_cast<const uint8_t*>(data), size);
    };
    if (s_pid.pending()) {
        if (!s_pid_open.load(std::memory_order_relaxed)) {
            s_pid_file = SD.open(s_pid_path, FILE_WRITE);
            if (!s_pid_file || !pid_log::header(write)) return pidError();
            s_pid_file.flush();
            lastFlush = now;
            s_pid_open.store(true, std::memory_order_release);
        }
        if (!enabled || s_pid.pending() >= 8) {
            if (!s_pid.writeBatch(write, !enabled)) return pidError();
            dirty = true;
        }
    }
    // Disabling the trace must also drain and flush the last partial batch.
    if (dirty && (now - lastFlush >= 1000 || (!enabled && !s_pid.pending()))) {
        s_pid_file.flush();
        lastFlush = now;
        dirty = false;
    }
    return true;
}
#endif
static uint32_t s_since_flush = 0;

// 10-byte header: magic "SROTLOG1" + record size.
static const char MAGIC[8] = { 'S', 'R', 'O', 'T', 'L', 'O', 'G', '1' };

#ifdef SROT_ICM_VIBRATION_LOG
#ifndef SROT_ICM_USB_LOG
static File s_icm_file;
static std::atomic<bool> s_icm_ready{false};
#endif
// One ring per producer so logging never makes either real-time task wait.
template<uint32_t Capacity>
class IcmQueue {
public:
    void push(const IcmRecord& record) {
        const uint32_t head = head_.load(std::memory_order_relaxed);
        if (head - tail_.load(std::memory_order_acquire) >= Capacity) return;
        records_[head % Capacity] = record;
        head_.store(head + 1, std::memory_order_release);
    }

    unsigned drain(IcmRecord* output, unsigned capacity) {
        uint32_t tail = tail_.load(std::memory_order_relaxed);
        const uint32_t head = head_.load(std::memory_order_acquire);
        unsigned count = 0;
        while (tail != head && count < capacity) output[count++] = records_[tail++ % Capacity];
        tail_.store(tail, std::memory_order_release);
        return count;
    }

private:
    IcmRecord records_[Capacity];
    std::atomic<uint32_t> head_{0}, tail_{0};
};
static IcmQueue<128> s_imu;
#ifdef SROT_ICM_CONTROL
static IcmQueue<128> s_control;
#endif
#endif

bool begin(SPIClass* spi) {
    if (!SD.begin(params::pinOr(g_params.pin_sdcs, PIN_SD_CS, true), *spi)) { s_ok = false; return false; }

    // Find the next free log file name.
    char path[16];
#if defined(SROT_ICM_VIBRATION_LOG) && !defined(SROT_ICM_USB_LOG)
    char icm_path[16];
#endif
    for (int i = 0; i < 1000; ++i) {
        snprintf(path, sizeof(path), "/log%03d.bin", i);
#if defined(SROT_ICM_VIBRATION_LOG) && !defined(SROT_ICM_USB_LOG)
        snprintf(icm_path, sizeof(icm_path), "/icm%03d.bin", i);
#endif
#ifdef SROT_ICM_CONTROL
        snprintf(s_pid_path, sizeof(s_pid_path), "/pid%03d.bin", i);
#endif
        bool freeName = !SD.exists(path);
#if defined(SROT_ICM_VIBRATION_LOG) && !defined(SROT_ICM_USB_LOG)
        freeName = freeName && !SD.exists(icm_path);
#endif
#ifdef SROT_ICM_CONTROL
        freeName = freeName && !SD.exists(s_pid_path);
#endif
        if (freeName) break;
        if (i == 999) return false;
    }
    s_file = SD.open(path, FILE_WRITE);
    if (!s_file) { s_ok = false; return false; }

    uint16_t recsz = sizeof(Record);
    if (s_file.write((const uint8_t*)MAGIC, sizeof(MAGIC)) != sizeof(MAGIC) ||
        s_file.write((const uint8_t*)&recsz, sizeof(recsz)) != sizeof(recsz)) {
        s_file.close();
        return false;
    }
    s_file.flush();
#if defined(SROT_ICM_VIBRATION_LOG) && !defined(SROT_ICM_USB_LOG)
    s_icm_file = SD.open(icm_path, FILE_WRITE);
    if (s_icm_file) {
        constexpr uint16_t size = sizeof(IcmRecord);
        const bool headerOk = s_icm_file.write(reinterpret_cast<const uint8_t*>(ICM_MAGIC), ICM_MAGIC_SIZE) == ICM_MAGIC_SIZE &&
                              s_icm_file.write(reinterpret_cast<const uint8_t*>(&size), sizeof(size)) == sizeof(size);
        if (headerOk) s_icm_file.flush();
        else s_icm_file.close();
        s_icm_ready.store(headerOk, std::memory_order_release);
    }
#endif
    s_ok = true;
    return true;
}

void logRecord(const Record& r) {
    if (!s_ok) return;
    if (s_file.write((const uint8_t*)&r, sizeof(Record)) != sizeof(Record)) {
        s_ok = false;
#if defined(SROT_ICM_VIBRATION_LOG) && !defined(SROT_ICM_USB_LOG)
        s_icm_ready.store(false, std::memory_order_release);
#endif
        s_file.close();
        return;
    }
    if (++s_since_flush >= 20) { s_file.flush(); s_since_flush = 0; }
}

void flush() {
    if (s_ok) s_file.flush();
#ifdef SROT_ICM_CONTROL
    if (s_pid_file) s_pid_file.flush();
#endif
#if defined(SROT_ICM_VIBRATION_LOG) && !defined(SROT_ICM_USB_LOG)
    if (icmHealthy()) s_icm_file.flush();
#endif
}

bool healthy() { return s_ok; }

#ifdef SROT_ICM_VIBRATION_LOG
bool icmHealthy() {
#ifdef SROT_ICM_USB_LOG
    return true;
#else
    return s_icm_ready.load(std::memory_order_acquire);
#endif
}

static uint64_t expandStamp(uint32_t stampUs) {
    const uint64_t now = esp_timer_get_time();
    return now - (static_cast<uint32_t>(now) - stampUs);
}

void queueIcm(const icm42605::Sample& sample, uint32_t sequence) {
    if (!icmHealthy()) return;
    IcmRecord record{expandStamp(sample.stamp_us), sequence, IcmRecord::GYRO, {}, {}};
    record.imu = {{sample.gyro.x, sample.gyro.y, sample.gyro.z},
                  {sample.accel.x, sample.accel.y, sample.accel.z}};
    s_imu.push(record);
}

#ifdef SROT_ICM_CONTROL
void queueIcmControl(IcmRecord& record) {
    static uint32_t sequence = 0;
    record.seq = ++sequence;
    record.kind = IcmRecord::CONTROL;
    s_control.push(record);
}

void queueIcmFilter(uint32_t stampUs, rotation::Vector before, rotation::Vector after,
                    uint8_t mode, bool armed, uint8_t status) {
    static uint32_t previousStamp = 0;
    static uint32_t sequence = 0;
    if (!stampUs || stampUs == previousStamp || !icmHealthy()) return;
    previousStamp = stampUs;
    IcmRecord record{expandStamp(stampUs), ++sequence, IcmRecord::FILTER, {}, {}};
    record.filter = {status, mode, static_cast<uint8_t>(armed)};
    record.notch = {{before.x, before.y, before.z}, {after.x, after.y, after.z}};
    s_control.push(record);
}
#endif

IcmRecord rpmSnapshot(const ThrusterState& thr) {
    IcmRecord record{};
    record.kind = IcmRecord::RPM;
    record.stamp_us = esp_timer_get_time();
    record.seq = thr.rpm_evidence_epoch;
    record.rpm.armed = thr.armed;
    const uint32_t now = millis();
    if (!thr.armed || !thr.output_valid || thr.kill_inhibit || thr.pico_recovery_pending ||
        !thr.output_stamp_ms || now - thr.output_stamp_ms >= CTRL_OUTPUT_MAX_AGE_MS) return record;

    constexpr uint32_t transitUs = (sizeof(tl_rpm_evidence_t)*10000000u + PICO_LINK_BAUD-1)/PICO_LINK_BAUD;
    constexpr uint32_t maxRpmAgeUs = 50000;
    constexpr uint8_t rpmFlags = TL_ST_RPM_VALID | TL_ST_REVERSING | TL_ST_STARTING;
    const uint8_t active = mixer::activeOutputMask();
    const uint8_t available = thr.esc_present & ~thr.esc_fault;
    const uint64_t receipt = thr.rpm_evidence_stamp_us;
    for (unsigned i = 0; i < NUM_THRUSTERS; ++i) {
        const int16_t duty = thr.throttle[i];
        const uint8_t bit = 1u << i;
        if (!(active & bit) || duty < DSHOT_THROTTLE_MIN || duty > DSHOT_THROTTLE_MAX ||
            duty == mixer::dutyToDshot(0.0f)) continue;
        record.rpm.drive_mask |= bit;
        if (!(available & bit) || (thr.esc_status[i] & TL_ST_STARTING) ||
            !thr.link_ok || !receipt || receipt > record.stamp_us) continue;
        const auto& sample = thr.rpm_evidence.sample[i];
        const uint64_t age = record.stamp_us - receipt + sample.age_us + transitUs;
        if ((sample.flags & rpmFlags) != TL_ST_RPM_VALID || age >= maxRpmAgeUs) continue;
        record.rpm.valid_mask |= bit;
        record.esc.age_ms[i] = (age + 999) / 1000;
        record.esc.magnitude[i] = sample.magnitude;
    }
    return record;
}

#ifdef SROT_ICM_USB_LOG
unsigned drainIcmUsb(IcmRecord* records, unsigned capacity) {
    const unsigned count = s_control.drain(records, capacity);
    return count + s_imu.drain(records + count, capacity - count);
}
#else
bool writeIcmBatch(const IcmRecord& rpm) {
    if (!icmHealthy()) return false;
    // Limit SD work per pass. The gyro drops logging records on a full ring and
    // keeps controlling. Accepted sample indices reveal any drops on playback.
#ifdef SROT_ICM_CONTROL
    static constexpr unsigned maxControl = 24;
#else
    static constexpr unsigned maxControl = 0;
#endif
    static constexpr unsigned maxGyro = 24;
    static IcmRecord batch[maxGyro + maxControl + 1];
    unsigned count = s_imu.drain(batch, maxGyro);
#ifdef SROT_ICM_CONTROL
    count += s_control.drain(batch+count, maxControl);
#endif
    if (rpm.stamp_us) batch[count++] = rpm;
    if (!count) return true;
    const size_t size = count * sizeof(IcmRecord);
    if (s_icm_file.write(reinterpret_cast<const uint8_t*>(batch), size) != size) {
        s_icm_ready.store(false, std::memory_order_release);
        s_icm_file.close();
        return false;
    }
    static uint32_t flushed_ms = 0;
    const uint32_t now = millis();
    if (now - flushed_ms >= 1000) {
        s_icm_file.flush();
        flushed_ms = now;
    }
    return true;
}
#endif
#endif

}  // namespace sd_log
