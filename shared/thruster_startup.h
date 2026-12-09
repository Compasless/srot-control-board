#pragma once
#include <stdint.h>
#include "thruster_link_proto.h"

// An interrupted permission requires a complete new neutral interval.
class ThrusterStartupNeutral {
public:
    bool ready(bool permitted, uint32_t now) {
        if (!permitted) { started_ = qualified_ = false; return false; }
        if (!started_) { started_ = true; start_ms_ = now; }
        if (now - start_ms_ >= TL_NEUTRAL_START_MS) qualified_ = true;
        return qualified_;
    }
private:
    bool started_ = false, qualified_ = false;
    uint32_t start_ms_ = 0;
};
