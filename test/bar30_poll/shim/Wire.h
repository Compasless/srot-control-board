#pragma once
// A fake MS5837-30BA on a fake I2C bus. It answers RESET, the PROM and the two
// conversions, and like the part it returns 0 from an ADC read made before the
// conversion's datasheet maximum time (0.60 .. 18.08 ms by OSR) has passed.
#include "Arduino.h"
#include <vector>
#include "drivers/bar30.h"

struct FakeMs5837 {
    uint16_t prom[8] = {0};
    uint32_t d1 = 0, d2 = 0;
    // Bus model
    uint8_t cmd = 0xFF;
    int convert_kind = -1;           // 0 D1, 1 D2, -1 none
    uint8_t convert_osr = 0;
    uint32_t convert_ms = 0;
    uint32_t pressure_ms = 0;
    uint32_t ready = 0;              // conversion result latched for the next ADC read
    bool ready_valid = false;
    std::vector<uint8_t> out;
    // Instrumentation
    unsigned transactions = 0, early_adc_reads = 0, fail_next = 0;
    unsigned reset_commands = 0;
    std::vector<uint8_t> osr_seen;
    unsigned defer_next = 0;
    bool reject_conversion = false;
    bool reject_reset = false, reject_prom = false, short_prom = false;

    static uint32_t maxConversionUs(uint8_t osr) {
        static const uint32_t us[6] = {600, 1170, 2280, 4540, 9040, 18080};
        return us[osr];
    }
    int command(uint8_t c, uint32_t now) {
        ++transactions;
        if (defer_next) { --defer_next; bar30::noteDeferredTransfer(); return 4; }
        if (fail_next) { --fail_next; return 2; }
        if (c == 0x1E) {
            ++reset_commands;
            if (reject_reset) return 2;
        }
        if (reject_prom && c >= 0xA0 && c <= 0xAE) return 2;
        if (reject_conversion && ((c >= 0x40 && c <= 0x4A) ||
                                  (c >= 0x50 && c <= 0x5A))) return 2;
        cmd = c;
        if (c >= 0x40 && c <= 0x4A) { convert_kind = 0; convert_osr = (c - 0x40) / 2; convert_ms = pressure_ms = now; ready_valid = false; osr_seen.push_back(convert_osr); }
        else if (c >= 0x50 && c <= 0x5A) { convert_kind = 1; convert_osr = (c - 0x50) / 2; convert_ms = now; ready_valid = false; osr_seen.push_back(convert_osr); }
        else if (c == 0x00) {
            bool done = convert_kind >= 0 && (now - convert_ms) * 1000u >= maxConversionUs(convert_osr);
            if (convert_kind >= 0 && !done) ++early_adc_reads;
            ready = done ? (convert_kind == 0 ? d1 : d2) : 0;
            ready_valid = true; convert_kind = -1;
        }
        return 0;
    }
    uint8_t request(uint8_t len) {
        ++transactions;
        out.clear();
        if (cmd >= 0xA0 && cmd <= 0xAE && len == 2) {
            uint16_t w = prom[(cmd - 0xA0) / 2]; out = {(uint8_t)(w >> 8), (uint8_t)w};
            if (short_prom) out.resize(1);
        } else if (cmd == 0x00 && len == 3 && ready_valid) {
            out = {(uint8_t)(ready >> 16), (uint8_t)(ready >> 8), (uint8_t)ready};
            ready_valid = false;
        }
        return (uint8_t)out.size();
    }
};
inline FakeMs5837 g_fake;

class TwoWire {
public:
    void beginTransmission(uint8_t) { pending_.clear(); }
    size_t write(uint8_t b) { pending_.push_back(b); return 1; }
    uint8_t endTransmission(bool = true) {
        if (pending_.empty()) { ++g_fake.transactions; return 0; }   // address probe
        return (uint8_t)g_fake.command(pending_[0], millis());
    }
    uint8_t requestFrom(uint8_t, uint8_t len) { return g_fake.request(len); }
    int read() {
        if (g_fake.out.empty()) return -1;
        uint8_t b = g_fake.out.front(); g_fake.out.erase(g_fake.out.begin()); return b;
    }
    int available() { return (int)g_fake.out.size(); }
private:
    std::vector<uint8_t> pending_;
};
inline TwoWire Wire;
