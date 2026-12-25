// hold_record.h -- one coherent record of a flow hold, for the companion (srot #227).
//
// PH_V and PH_STAT carried one hold in two messages, sent apart and read by the
// telemetry task from state the control task was writing. A dropped or reordered
// half let the companion join one step's kind to another's anchor, and nothing
// said whether the point was still being corrected by the camera or only
// predicted through a gap. This is the same report as ONE record:
//
//   - Snapshot is taken by the control task at the end of each hold step and
//     handed to the telemetry task through a seqlock (Published), so a record
//     is never assembled from two steps.
//   - pack() lays it out in DEBUG_FLOAT_ARRAY "PH_REC": every field in one
//     message, each integer exact in a float (below 2^24), the camera capture
//     time split into two exact halves.
//   - evidence says what is vouching for the point now: OBSERVED (a camera
//     capture younger than the settle age), PREDICTED (the leg runs on, the
//     camera older than that), or UNAVAILABLE (no point held).
//   - An exit record (kind NONE) is sent once when the hold stops.
//
// Layout of data[] (PH_REC_FORMAT 1); time_usec is the report time, board us;
// array_id the report sequence (wraps at 65536):
//   0 format   1 session (random per boot, 24 bits)   2 invocation
//   3 anchor   4 reacquisitions   5 kind   6 state   7 loss   8 sigma (m)
//   9 capture age at the report (s)   10 evidence
//   11 capture_us / 2^24   12 capture_us mod 2^24   (0, 0: no capture)
#pragma once

#include "control/fused_distance.h"
#include <atomic>
#include <cstdint>

namespace hold_record {

constexpr unsigned FORMAT = 1;
constexpr unsigned FIELDS = 13;
enum class Evidence : uint8_t { UNAVAILABLE = 0, OBSERVED = 1, PREDICTED = 2 };

struct Snapshot {
    uint64_t step_us = 0;          // when the control task took it
    uint64_t capture_us = 0;       // the last camera capture the leg took, 0 = none
    uint32_t invocation = 0, anchor = 0, reacquisitions = 0;
    uint8_t kind = 0, state = 0, loss = 0;   // movement::HoldReport's codes
    bool holding = false;          // BRAKING or HOLDING: a point is being held
    float sigma_m = 0;
};

inline Evidence evidence(const Snapshot& s, uint64_t now_us) {
    if (!s.kind || !s.holding || !s.capture_us || now_us < s.capture_us) return Evidence::UNAVAILABLE;
    return now_us - s.capture_us <= fused_distance::Leg::settle_age_us ? Evidence::OBSERVED
                                                                      : Evidence::PREDICTED;
}

inline void pack(const Snapshot& s, uint64_t now_us, uint32_t session, float out[FIELDS]) {
    const uint64_t half = 1ull << 24;
    out[0] = float(FORMAT);
    out[1] = float(session & 0xFFFFFFu);
    out[2] = float(s.invocation & 0xFFFFFFu);
    out[3] = float(s.anchor & 0xFFFFFFu);
    out[4] = float(s.reacquisitions & 0xFFFFFFu);
    out[5] = float(s.kind);
    out[6] = float(s.state);
    out[7] = float(s.loss);
    out[8] = s.sigma_m;
    out[9] = (s.capture_us && now_us >= s.capture_us) ? float(double(now_us - s.capture_us) * 1e-6) : -1.0f;
    out[10] = float(uint8_t(evidence(s, now_us)));
    out[11] = float((s.capture_us / half) & 0xFFFFFFu);
    out[12] = float(s.capture_us % half);
}

inline uint64_t captureFrom(const float in[FIELDS]) {
    return uint64_t(in[11]) * (1ull << 24) + uint64_t(in[12]);
}

// One writer (control), any number of readers (telemetry): the reader retries
// while a write is in progress, so it never sees half of one step.
template <class Kept> class Seqlock {
public:
    void write(const Kept& s) {
        seq_.fetch_add(1, std::memory_order_acq_rel);          // odd: writing
        value_ = s;
        seq_.fetch_add(1, std::memory_order_acq_rel);          // even: done
    }
    bool read(Kept& out) const {
        for (int tries = 0; tries < 4; ++tries) {
            const uint32_t a = seq_.load(std::memory_order_acquire);
            if (a & 1u) continue;
            Kept copy = value_;
            std::atomic_thread_fence(std::memory_order_acquire);
            if (seq_.load(std::memory_order_acquire) == a) { out = copy; return a != 0; }
        }
        return false;
    }
private:
    std::atomic<uint32_t> seq_{0};
    Kept value_;
};
using Published = Seqlock<Snapshot>;

}  // namespace hold_record
