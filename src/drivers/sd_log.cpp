// =============================================================================
//  drivers/sd_log — implementation (framework SD over VSPI)
// =============================================================================

#include "drivers/sd_log.h"
#include <FS.h>
#include <SD.h>
#include "config.h"
#include "comms/params.h"
#ifdef SROT_ICM_VIBRATION_LOG
#include <atomic>
#include <esp_timer.h>
#include "control/mixer.h"
#include "drivers/icm42605.h"
#include "state_types.h"
#endif

namespace sd_log {

static File s_file;
static bool s_ok = false;
static uint32_t s_since_flush = 0;

// 12-byte header: magic "SROTLOG1" + record size.
static const char MAGIC[8] = { 'S', 'R', 'O', 'T', 'L', 'O', 'G', '1' };

#ifdef SROT_ICM_VIBRATION_LOG
static File s_icm_file;
static std::atomic<bool> s_icm_ready{false};
// Single producer on the ICM task and single consumer on the LoRa/SD task.
static constexpr uint32_t icmCapacity = 128;
static IcmRecord s_icm_queue[icmCapacity];
static std::atomic<uint32_t> s_icm_head{0}, s_icm_tail{0};
#endif

bool begin(SPIClass* spi) {
    if (!SD.begin(params::pinOr(g_params.pin_sdcs, PIN_SD_CS, true), *spi)) { s_ok = false; return false; }

    // Find the next free log file name.
    char path[16];
#ifdef SROT_ICM_VIBRATION_LOG
    char icm_path[16];
#endif
    for (int i = 0; i < 1000; ++i) {
        snprintf(path, sizeof(path), "/log%03d.bin", i);
#ifdef SROT_ICM_VIBRATION_LOG
        snprintf(icm_path, sizeof(icm_path), "/icm%03d.bin", i);
        if (!SD.exists(path) && !SD.exists(icm_path)) break;
        if (i == 999) return false;
#else
        if (!SD.exists(path)) break;
#endif
    }
    s_file = SD.open(path, FILE_WRITE);
    if (!s_file) { s_ok = false; return false; }

    uint16_t recsz = sizeof(Record);
    s_file.write((const uint8_t*)MAGIC, sizeof(MAGIC));
    s_file.write((const uint8_t*)&recsz, sizeof(recsz));
    s_file.flush();
#ifdef SROT_ICM_VIBRATION_LOG
    s_icm_file = SD.open(icm_path, FILE_WRITE);
    if (s_icm_file) {
        static constexpr char icmMagic[] = "SROTICM1";
        constexpr uint16_t size = sizeof(IcmRecord);
        const bool headerOk = s_icm_file.write(reinterpret_cast<const uint8_t*>(icmMagic), 8) == 8 &&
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
    s_file.write((const uint8_t*)&r, sizeof(Record));
    if (++s_since_flush >= 20) { s_file.flush(); s_since_flush = 0; }
}

void flush() {
    if (s_ok) s_file.flush();
#ifdef SROT_ICM_VIBRATION_LOG
    if (icmHealthy()) s_icm_file.flush();
#endif
}

bool healthy() { return s_ok; }

#ifdef SROT_ICM_VIBRATION_LOG
bool icmHealthy() { return s_icm_ready.load(std::memory_order_acquire); }

void queueIcm(const icm42605::Sample& sample, uint32_t sequence) {
    if (!icmHealthy()) return;
    const uint32_t head = s_icm_head.load(std::memory_order_relaxed);
    if (head - s_icm_tail.load(std::memory_order_acquire) >= icmCapacity) return;
    const uint64_t now = esp_timer_get_time();
    const uint64_t stamp = now - (static_cast<uint32_t>(now) - sample.stamp_us);
    IcmRecord& record = s_icm_queue[head % icmCapacity];
    record = {stamp, sequence, IcmRecord::GYRO, 0, 0, 0, {
        { {sample.gyro.x, sample.gyro.y, sample.gyro.z},
          {sample.accel.x, sample.accel.y, sample.accel.z} }
    }};
    s_icm_head.store(head + 1, std::memory_order_release);
}

IcmRecord rpmSnapshot(const ThrusterState& thr) {
    IcmRecord record{};
    record.kind = IcmRecord::RPM;
    record.stamp_us = esp_timer_get_time();
    record.seq = thr.rpm_evidence_epoch;
    record.armed = thr.armed;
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
        record.drive_mask |= bit;
        if (!(available & bit) || (thr.esc_status[i] & TL_ST_STARTING) ||
            !thr.link_ok || !receipt || receipt > record.stamp_us) continue;
        const auto& sample = thr.rpm_evidence.sample[i];
        const uint64_t age = record.stamp_us - receipt + sample.age_us + transitUs;
        if ((sample.flags & rpmFlags) != TL_ST_RPM_VALID || age >= maxRpmAgeUs) continue;
        record.valid_mask |= bit;
        record.esc.age_ms[i] = (age + 999) / 1000;
        record.esc.magnitude[i] = sample.magnitude;
    }
    return record;
}

bool writeIcmBatch(const IcmRecord& rpm) {
    if (!icmHealthy()) return false;
    // Limit SD work per pass. The gyro drops logging records on a full ring and
    // keeps controlling. Accepted sample indices reveal any drops on playback.
    static IcmRecord batch[25];
    uint32_t tail = s_icm_tail.load(std::memory_order_relaxed);
    const uint32_t head = s_icm_head.load(std::memory_order_acquire);
    unsigned count = 0;
    while (tail != head && count < 24) batch[count++] = s_icm_queue[tail++ % icmCapacity];
    s_icm_tail.store(tail, std::memory_order_release);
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

}  // namespace sd_log
