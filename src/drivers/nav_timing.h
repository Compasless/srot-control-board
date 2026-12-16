#pragma once

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include "control/reference_check.h"

namespace nav_timing {

enum Device : uint8_t { Bno, Icm, Baro, Unknown };
enum Result : uint8_t { Ok, Deferred, TimedOut, Nack };
enum PicoEvent : uint8_t { IdOk, IdInvalid, IdCrc, TlmOk, TlmCrc, RpmCrc, Rescan, Overflow, PicoEvents };
enum Task : uint8_t { Sensor, Control, Dshot };
enum Section : uint8_t { Admit, Move, Attitude, Depth, Mix, Sections };
// Each counter has a single writer on the flight core. A changed value proves
// peer activity during the measurement. An unchanged value cannot rule out an ISR.
struct Activity { uint32_t icm, sensor, output; };
extern volatile Activity activity;
inline Activity sampleActivity() { return {activity.icm, activity.sensor, activity.output}; }
enum Step : uint8_t { Startup, Snapshot, Imu, Pressure, Analog, Calibration, Publish, Sleep };

inline Device device(uint8_t address) {
    switch (address) {
    case 0x4a: case 0x4b: return Bno;
    case 0x68: return Icm;
    case 0x76: return Baro;
    default: return Unknown;
    }
}

struct Bus {
    uint32_t count, worst, nack, timeout, deferred, clears;
    // 250 us bins to 10 ms. Use the measured maximum for the overflow bin.
    uint32_t bins[41];
    float p99() const {
        if (!count) return NAN;
        uint32_t rank = count - count / 100;
        for (unsigned i=0; i<40; ++i) {
            if (rank <= bins[i]) return (i + 1) * 250;
            rank -= bins[i];
        }
        return worst;
    }
};

struct Window {
    Bus bus[3];
    struct { uint32_t count, overrun; } loops[3];
    uint32_t duration_ms, step_ms;
    Step step;

    void add(Device d, uint32_t us, Result result, unsigned recoveries) {
        if (d == Unknown) return;
        auto& b = bus[d];
        b.clears += recoveries;
        if (result == Deferred) {
            ++b.deferred;
            return; // IDF declined admission before touching the device
        }
        ++b.count;
        if (us > b.worst) b.worst = us;
        ++b.bins[us > 10000 ? 40 : (us ? us - 1 : 0) / 250];
        if (result == Nack) ++b.nack;
        if (result == TimedOut) ++b.timeout;
    }

    uint32_t skips[3];
    struct { uint32_t calls, total, worst; } sections[Sections];
    void section(Section site, uint32_t us) {
        auto& m = sections[site];
        ++m.calls;
        m.total += us;
        if (us > m.worst) m.worst = us;
    }
    void tick(Task task, bool overrun, bool skipped = false) {
        if (skipped) ++skips[task];
        ++loops[task].count;
        if (overrun) ++loops[task].overrun;
    }

    uint32_t ctlUs[4], profiles;
    uint32_t txLow, txCount, txNamed, txOther, txDrops, txHbDrops;

    void recordTx(unsigned room, unsigned len, bool named, bool heartbeat) {
        const bool fits = room >= len;
        const unsigned remaining = fits ? room - len : room;
        if (!txCount++ || remaining < txLow) txLow = remaining;
        if (fits) (named ? txNamed : txOther) += len;
        else { ++txDrops; if (heartbeat) ++txHbDrops; }
    }

    uint32_t refCounts[7], refMaxUs, refGapUs;
    uint16_t refAgeBins[36];

    void recordRef(inertial::ReferenceCheck check, uint32_t gap) {
        if (check.result == inertial::ReferenceCheck::None) return;
        ++refCounts[check.result];
        if (check.result != inertial::ReferenceCheck::Accepted) return;
        const unsigned bin = check.ageUs ? (check.ageUs-1)/1000 : 0;
        ++refAgeBins[bin < 35 ? bin : 35];
        if (check.ageUs > refMaxUs) refMaxUs = check.ageUs;
        if (gap > refGapUs) refGapUs = gap;
    }

    float refP99() const {
        const unsigned count = refCounts[inertial::ReferenceCheck::Accepted];
        if (!count) return NAN;
        unsigned rank = count-count/100;
        for (unsigned i=0; i<35; ++i) {
            if (rank <= refAgeBins[i]) return (i+1)*1000;
            rank -= refAgeBins[i];
        }
        return refMaxUs;
    }

    uint32_t picoCount[PicoEvents];
    static constexpr unsigned lockSites = 35;
    struct { uint32_t worstUs, misses; } locks[lockSites];
    uint32_t pubCount, pubGapUs, maxPhaseUs[4];
    void lockWait(unsigned site, uint32_t us, bool acquired) {
        if (!site || site > lockSites) return;
        auto& entry = locks[site-1];
        if (!acquired) ++entry.misses;
        if (us > entry.worstUs) entry.worstUs = us;
    }
    void published(uint32_t gap) {
        ++pubCount;
        if (gap > pubGapUs) pubGapUs = gap;
    }
    static constexpr unsigned baseFields = 49 + PicoEvents;
    static constexpr unsigned sectionStart = baseFields + 6 + 2*lockSites;
    static constexpr unsigned peerStart = sectionStart + 2 + 3*Sections;
    static constexpr unsigned fieldCount = peerStart + 13;
    // With CTRL_TRACE on, a closed window goes out packed in DEBUG_FLOAT_ARRAY:
    // data[0] schema, data[1] part, data[2..57] fields part*56 onwards, NaN past
    // the end. Field order is field(i); docs/NAV_TIMING_FIELDS.txt lists it and the
    // nav_timing fixture holds it there. Bump packedSchema when the order changes.
    static constexpr uint16_t packedId = 21316;
    static constexpr unsigned packedSchema = 1;
    static constexpr unsigned packedFields = 56;
    static constexpr unsigned packedParts = (fieldCount + packedFields - 1) / packedFields;
    uint32_t pressureN, pressureGapMs, pressureAgeMs;
    void pressure(uint32_t gapMs, uint32_t ageMs) {
        ++pressureN;
        if (gapMs > pressureGapMs) pressureGapMs = gapMs;
        if (ageMs > pressureAgeMs) pressureAgeMs = ageMs;
    }
    uint32_t sampled, icmInside, snsInside, outInside, quietN, quietUs, minUs, busyUs, cpuMhz;
    uint64_t cycles;
    void observe(uint32_t us, uint32_t ticks, uint32_t mhz, Activity a, Activity b) {
        if (!sampled || us < minUs) minUs = us;
        ++sampled;
        cycles += ticks;
        cpuMhz = mhz;
        if (a.icm != b.icm) ++icmInside;
        if (a.sensor != b.sensor) ++snsInside;
        if (a.output != b.output) ++outInside;
        if (a.icm == b.icm && a.sensor == b.sensor && a.output == b.output) {
            ++quietN;
            quietUs += us;
        } else busyUs += us;
    }
    // Executed only by the MAVLink task, on the closed interval.
    float field(unsigned i, char (&name)[11]) const {
        static const char* const devices[] = {"BNO", "ICM", "BAR"};
        static const char* const fields[] = {"TXN", "MAXUS", "P99US", "NACK", "TO", "DEF", "CLR"};
        static const char* const tasks[] = {"SNS", "CTL", "DSH"};
        if (i < 21) {
            const auto& b = bus[i/7];
            snprintf(name, sizeof(name), "%s_%s", devices[i/7], fields[i%7]);
            switch (i%7) {
            case 0: return b.count;
            case 1: return b.count ? (float)b.worst : NAN;
            case 2: return b.p99();
            case 3: return b.nack;
            case 4: return b.timeout;
            case 5: return b.deferred;
            default: return b.clears;
            }
        }
        if (i < 27) {
            const unsigned task = (i-21)/2;
            snprintf(name, sizeof(name), "%s_%s", tasks[task], (i-21)%2 ? "OVR" : "N");
            return (i-21)%2 ? loops[task].overrun : loops[task].count;
        }
        if (i >= peerStart) {
            static const char* const labels[] = {"A_N","A_ICM_N","A_SNS_N","A_DSH_N","A_ALONE_N",
                "A_ALONE_US","A_OTHER_US","A_MIN_US","A_CYCLES","CPU_MHZ","BAR_PUB_N","BAR_GAP_MS","BAR_AGE_MS"};
            const unsigned j = i-peerStart;
            snprintf(name, sizeof(name), "%s", labels[j]);
            switch (j) {
                case 0: return sampled;
                case 1: return icmInside;
                case 2: return snsInside;
                case 3: return outInside;
                case 4: return quietN;
                case 5: return quietN ? float(quietUs)/quietN : NAN;
                case 6: return sampled > quietN ? float(busyUs)/(sampled-quietN) : NAN;
                case 7: return sampled ? float(minUs) : NAN;
                case 8: return sampled ? float(cycles)/sampled : NAN;
                case 9: return sampled ? float(cpuMhz) : NAN;
                case 10: return pressureN;
                case 11: return pressureN ? float(pressureGapMs) : NAN;
                default: return pressureN ? float(pressureAgeMs) : NAN;
            }
        }
        if (i >= sectionStart + 2) {
            static const char* const labels[Sections] = {"ADM", "MOV", "ATT", "DEP", "MIX"};
            const unsigned j = i-sectionStart-2, index = j/3;
            const auto& m = sections[index];
            snprintf(name, sizeof(name), "A_%s_%s", labels[index], j%3==0 ? "N" : j%3==1 ? "US" : "MAX");
            if (j%3 == 0) return m.calls;
            if (!m.calls) return NAN;
            return j%3 == 1 ? float(m.total)/m.calls : float(m.worst);
        }
        if (i >= sectionStart) {
            const Task task = i == sectionStart ? Control : Dshot;
            snprintf(name, sizeof(name), "%s_SKIP", tasks[task]);
            return skips[task];
        }
        if (i >= baseFields + 6) {
            const unsigned index = (i-baseFields-6)/2;
            const bool miss = (i-baseFields-6)%2;
            snprintf(name, sizeof(name), "L%02u_%s", index+1, miss ? "MISS" : "US");
            return miss ? locks[index].misses : locks[index].worstUs;
        }
        if (i >= baseFields) {
            static const char* const fields[] = {"PUB_N", "PUB_GAPUS", "IN_MAXUS", "PRE_MAXUS",
                                                  "PID_MAXUS", "OUT_MAXUS"};
            const unsigned j = i-baseFields;
            snprintf(name, sizeof(name), "%s", fields[j]);
            if (j == 0) return pubCount;
            if (j == 1) return pubGapUs ? (float)pubGapUs : NAN;
            return profiles ? (float)maxPhaseUs[j-2] : NAN;
        }
        if (i >= 49) {
            static const char* const labels[] = {"PIC_ID_OK", "PIC_ID_BAD", "PIC_ID_CRC",
                                                 "PIC_TLM_N", "PIC_TL_CRC", "PIC_RP_CRC",
                                                 "PIC_RESCAN", "PIC_RX_OVF"};
            snprintf(name, sizeof(name), "%s", labels[i-49]);
            return picoCount[i-49];
        }
        if (i >= 39) {
            static const char* const labels[] = {"REF_LOCK", "REF_OLD", "REF_HIST", "REF_GRAV",
                "REF_RATE", "REF_ERR", "REF_OK", "REF_P99US", "REF_MAXUS", "REF_GAPUS"};
            snprintf(name, sizeof(name), "%s", labels[i-39]);
            if (i < 46) return refCounts[i-39];
            if (i == 46) return refP99();
            if (i == 47) return refCounts[inertial::ReferenceCheck::Accepted] ? float(refMaxUs) : NAN;
            return refGapUs ? float(refGapUs) : NAN;
        }
        if (i >= 30) {
            static const char* const labels[] = {"CTL_IN_US", "CTL_PRE_US", "CTL_PID_US", "CTL_OUT_US",
                                                "TX_LOW", "TX_NAM_B", "TX_OTH_B", "TX_DROP", "TX_HB_DRP"};
            snprintf(name, sizeof(name), "%s", labels[i-30]);
            if (i < 34) return profiles ? float(ctlUs[i-30])/profiles : NAN;
            if (i == 34) return txCount ? float(txLow) : NAN;
            return i == 35 ? txNamed : i == 36 ? txOther : i == 37 ? txDrops : txHbDrops;
        }
        const char* label = i==27 ? "NAV_WIN" : i==28 ? "SNS_STEP" : "SNS_MS";
        snprintf(name, sizeof(name), "%s", label);
        return i==27 ? duration_ms : i==28 ? (uint32_t)step : step_ms;
    }
};

void tick(Task task, bool overrun, bool skipped = false);
void section(Section site, uint32_t us);
void observe(uint32_t us, uint32_t cycles, uint32_t mhz, Activity a, Activity b);
void profile(uint32_t in, uint32_t pre, uint32_t pid, uint32_t out);
void tx(unsigned room, unsigned len, bool named, bool heartbeat);
void pico(PicoEvent event);
void lockWait(uint8_t site, uint32_t elapsedUs, bool acquired);
void published(uint32_t nowUs);
void baroClear();
void pressure(uint32_t gapMs, uint32_t ageMs);
void referenceLockMiss();
void reference(inertial::ReferenceCheck check, uint32_t stamp);
void mark(Step step);
const Window& closeWindow(uint32_t now);

} // namespace nav_timing
