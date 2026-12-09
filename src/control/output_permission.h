#pragma once

#include <stdint.h>

// Final software permission at the output boundary. This does not replace the
// Pico/ESC timeout or a physical kill. It can act only when the output task runs.
class OutputPermission {
public:
    explicit OutputPermission(uint32_t maximum_age_ms) : maximum_age_ms_(maximum_age_ms) {}

    void observeAuthority(bool armed, uint32_t observed_ms) {
        authority_valid_ = true;
        authority_armed_ = armed;
        authority_ms_ = observed_ms;
        ++authority_observation_;
    }

    bool allow(bool published, uint32_t published_ms, bool demand_armed, uint32_t now_ms) {
        // Both timestamps are copied before the caller reads now_ms. Unsigned
        // subtraction handles millis() rollover; a cached demand is never made
        // fresh merely because the output task could read it again.
        const bool demand_fresh = published && (now_ms - published_ms <= maximum_age_ms_);
        const bool authority_fresh = authority_valid_ && (now_ms - authority_ms_ <= maximum_age_ms_);

        if (faulted_) {
            // An armed producer resuming cannot restart thrust. Require a fresh
            // disarmed publication AND a new disarmed authority observation
            // after the fault, then a later arm.
            if (demand_fresh && authority_fresh && !demand_armed && !authority_armed_ &&
                authority_observation_ != fault_authority_observation_)
                faulted_ = false;
            previously_allowed_ = false;
            return false;
        }

        if (!demand_fresh || !authority_fresh || (demand_armed && !authority_armed_)) {
            if (demand_armed || previously_allowed_) {
                // Record why, once per fault, so the stop message can name the cause.
                if (!faulted_) {
                    fault_why_ = (uint8_t)((!published ? 1 : 0) | (!demand_fresh ? 2 : 0) |
                                           (!authority_fresh ? 4 : 0) |
                                           (demand_armed && !authority_armed_ ? 8 : 0));
                    fault_demand_age_ms_ = now_ms - published_ms;
                    fault_authority_age_ms_ = authority_valid_ ? now_ms - authority_ms_ : 0xFFFFFFFFu;
                }
                markFault();
            }
            previously_allowed_ = false;
            return false;
        }

        previously_allowed_ = demand_armed && authority_armed_;
        return previously_allowed_;
    }

    bool faulted() const { return faulted_; }
    void latchFault(uint8_t why = 16) { if (!faulted_) fault_why_ = why; markFault(); }
    // Why the latched fault fired: 1 unpublished, 2 demand stale, 4 authority stale,
    // 8 armed demand under disarmed authority, 16 backend refusal, 32 kill inhibit.
    // 0 before any fault.
    uint8_t faultWhy() const { return fault_why_; }
    uint32_t faultDemandAgeMs() const { return fault_demand_age_ms_; }
    uint32_t faultAuthorityAgeMs() const { return fault_authority_age_ms_; }

private:
    void markFault() {
        if (!faulted_) fault_authority_observation_ = authority_observation_;
        faulted_ = true;
        previously_allowed_ = false;
    }

    const uint32_t maximum_age_ms_;
    uint32_t authority_observation_ = 0;
    uint32_t fault_authority_observation_ = 0;
    uint32_t authority_ms_ = 0;
    bool authority_valid_ = false;
    bool authority_armed_ = false;
    bool previously_allowed_ = false;
    bool faulted_ = false;
    uint8_t fault_why_ = 0;
    uint32_t fault_demand_age_ms_ = 0;
    uint32_t fault_authority_age_ms_ = 0;
};
