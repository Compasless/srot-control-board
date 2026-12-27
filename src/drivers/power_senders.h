#pragma once
// =============================================================================
//  drivers/power_senders — which power boards are on the air, and whose word counts.
//
//  The power board broadcasts, and any board built like it is believed: on 2025's bench CUT came in while our switch stood at CLEAR
//  (srot_power_subsystem #2), and nothing said from whom. A spare switched on at the poolside would stop a run the same way.
//
//    - disarmed, every board heard counts: one that says CUT refuses arming, whoever it is;
//    - armed, only those heard before arming do. The cut itself is made by the power board's own switch, not by this message, so a
//      stranger that is not listened to takes no protection away; ours going silent still reads as a lost link.
//
//  Pure: no clock, no radio.
// =============================================================================
#include <stdint.h>
#include <string.h>

namespace power_senders {

struct Sender {
    uint8_t mac[6];
    uint8_t code;
    float volts;
    uint32_t heard_ms;
    bool used, ours;      // ours: heard while disarmed
};

class Senders {
public:
    static constexpr int KEPT = 4;
    // One good frame. `mac` null: an address the radio did not give, kept as all zeros. True when this board was not on the air before.
    bool heard(const uint8_t* mac, uint8_t code, float volts, uint32_t now, bool armed) {
        static const uint8_t none[6] = {};
        const uint8_t* who = mac ? mac : none;
        Sender* s = nullptr;
        for (Sender& k : kept_) if (k.used && !memcmp(k.mac, who, 6)) s = &k;
        const bool fresh_face = !s;
        if (!s) {
            // The place of one never used, else of the one silent for longest: never of ours while a stranger's can be had.
            for (Sender& k : kept_)
                if (!s || (s->used && (!k.used || (s->ours && !k.ours) || (s->ours == k.ours && now - k.heard_ms > now - s->heard_ms)))) s = &k;
            *s = {};
            memcpy(s->mac, who, 6);
            s->used = true;
        }
        s->code = code;
        s->volts = volts;
        s->heard_ms = now;
        if (!armed) s->ours = true;
        return fresh_face;
    }
    // What counts now: cut when any that counts says so, its reason, and the pack's volts by the one of them heard first.
    bool now(uint32_t now, uint32_t stale_ms, uint8_t clear, uint8_t& code, float& volts) const {
        bool fresh = false;
        for (const Sender& k : kept_) {
            if (!k.used || !k.ours || now - k.heard_ms >= stale_ms) continue;
            if (!fresh) { code = k.code; volts = k.volts; }
            else if (code == clear) code = k.code;
            fresh = true;
        }
        if (!fresh) {                       // the last volts stay to be seen; `fresh` says they are old
            const Sender* last = nullptr;
            for (const Sender& k : kept_) if (k.used && k.ours && (!last || now - k.heard_ms < now - last->heard_ms)) last = &k;
            if (last) volts = last->volts;
        }
        return fresh;
    }
    int onAir(uint32_t now, uint32_t stale_ms) const {
        int n = 0;
        for (const Sender& k : kept_) n += k.used && now - k.heard_ms < stale_ms;
        return n;
    }
    const Sender& operator[](int i) const { return kept_[i]; }

private:
    Sender kept_[KEPT] = {};
};

}  // namespace power_senders
