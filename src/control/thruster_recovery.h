#pragma once
#include "thruster_startup.h"

// Output-task owner. A matching control acknowledgement identifies a newly
// computed failsafe SURFACE demand. Existing output permission remains mandatory.
class ThrusterRecovery {
public:
    enum class Output { STOP, NEUTRAL, DEMAND };

    Output update(bool armed, bool permitted, bool link_qualified, bool reboot,
                  uint32_t acknowledged, uint32_t now, bool neutral_ready) {
        if (!armed) {
            pending_ = false;
            prior_link_ = link_qualified;
            neutral_.ready(false, now);
            return Output::STOP;
        }
        if (reboot || (!neutral_ready && !pending_) ||
            (!link_qualified && (!pending_ || prior_link_))) {
            if (++sequence_ == 0) ++sequence_;
            pending_ = true;
            neutral_.ready(false, now);
        }
        prior_link_ = link_qualified;
        if (!pending_) return permitted ? Output::DEMAND : Output::STOP;
        if (!permitted || !link_qualified || acknowledged != sequence_) {
            neutral_.ready(false, now);
            return Output::STOP;
        }
        if (!neutral_.ready(true, now) || !neutral_ready) return Output::NEUTRAL;
        pending_ = false;
        return Output::DEMAND;
    }

    bool pending() const { return pending_; }
    uint32_t sequence() const { return sequence_; }
private:
    ThrusterStartupNeutral neutral_;
    uint32_t sequence_ = 0;
    bool pending_ = false, prior_link_ = false;
};
