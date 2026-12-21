// velocity_delivery.h -- the newest accepted camera sample, carried to control (srot #226).
//
// The receiver accepted a sample and set a pending bit; the copy into the
// control snapshot happened inside the telemetry reporter, which is skipped
// for a whole parameter download, and a busy control lock deferred it too. The
// receiver counted valid measurements while control still saw an old one.
//
// Delivery is now its own step, run every pass of the MAVLink task whatever
// else is going on: offer() keeps only the newest accepted sample (an older
// pending one is replaced, and counted), and deliver() hands it over when the
// control lock can be had, retrying next pass when it cannot. Nothing here
// blocks, and nothing re-stamps a sample: its capture time travels with it.
#pragma once

#include <cstdint>

namespace velocity_delivery {

template <typename Sample>
class Mailbox {
public:
    void offer(const Sample& s) {
        if (pending_) ++replaced_;
        sample_ = s;
        pending_ = true;
    }
    // `store` is called with the newest sample when `lock_ok`; returns
    // whether it delivered. A failed lock leaves the sample pending.
    template <typename Store>
    bool deliver(bool lock_ok, Store store) {
        if (!pending_ || !lock_ok) return false;
        store(sample_);
        pending_ = false;
        ++delivered_;
        return true;
    }
    bool pending() const { return pending_; }
    uint32_t delivered() const { return delivered_; }
    uint32_t replaced() const { return replaced_; }

private:
    Sample sample_{};
    bool pending_ = false;
    uint32_t delivered_ = 0, replaced_ = 0;
};

}  // namespace velocity_delivery
