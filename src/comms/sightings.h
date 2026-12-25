#pragma once
// =============================================================================
//  comms/sightings — LANDING_TARGET, from the wire to the control loop.
//
//  One picture can hold several things, so they queue: one writer (Task_MAVLink), one
//  reader (Task_ControlLoop), no lock. How the message is filled (VISION_API.md):
//    time_usec       the board's own clock, when the picture was taken
//    target_num      which thing
//    frame           MAV_FRAME_BODY_FRD
//    position_valid  0: angle_x the bearing in the water (rad, + right), distance the range over the
//                       ground (m, 0 unknown), x and y the camera from the hull's middle (m),
//                       q[0], q[1] the bearing's and the range's 1 sigma (0: the board's own)
//                    1: x and y the thing itself, ahead and to the right (m), q[0], q[1] their 1 sigma
//    q[3]            1: time_usec is the board's clock. Anything else is refused.
// =============================================================================
#include "control/target_track.h"
#include <atomic>

namespace sightings {

template <class T, unsigned N> class Queue {
public:
    bool put(const T& v) {
        const uint32_t head = head_.load(std::memory_order_relaxed);
        if (head - tail_.load(std::memory_order_acquire) >= N) return false;
        kept_[head % N] = v;
        head_.store(head + 1, std::memory_order_release);
        return true;
    }
    bool take(T& out) {
        const uint32_t tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) return false;
        out = kept_[tail % N];
        tail_.store(tail + 1, std::memory_order_release);
        return true;
    }
private:
    T kept_[N]{};
    std::atomic<uint32_t> head_{0}, tail_{0};
};

// The message's own fields, so this is tested without a MAVLink library.
struct Fields {
    uint64_t time_usec; uint8_t target_num, frame, position_valid;
    float angle_x, distance, x, y; const float* q;
};
static constexpr uint8_t BODY_FRD = 12;
static constexpr uint64_t OLDEST_US = 600000;       // the way kept to lay it on

inline bool read(const Fields& m, uint64_t now_us, target_track::Sighting& out) {
    if (m.frame != BODY_FRD || m.q[3] != 1.0f || m.time_usec > now_us || now_us - m.time_usec > OLDEST_US ||
        m.position_valid > 1) return false;
    out = {};
    out.capture_us = m.time_usec;
    out.name = m.target_num;
    out.placed = m.position_valid == 1;
    out.ahead = m.x;
    out.right = m.y;
    if (out.placed) { out.ahead_sd = m.q[0]; out.right_sd = m.q[1]; }
    else { out.bearing = m.angle_x; out.range = m.distance; out.bearing_sd = m.q[0]; out.range_sd = m.q[1]; }
    return target_track::Track::sane(out);
}

}  // namespace sightings
