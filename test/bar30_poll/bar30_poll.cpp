// Runs the real src/drivers/bar30.cpp and lib/MS5837 against a fake sensor and a
// simulated clock, one call per 2 ms sensor-task tick. See README.
#include "Arduino.h"
#include "Wire.h"
#include "drivers/bar30.h"
#include <MS5837.h>
#include <cstring>
#include <string>

#ifdef SROT_BAR30_OSR8192
static const uint8_t OSR_BITS = 13;
#else
static const uint8_t OSR_BITS = 8;
#endif

static uint16_t crc4(const uint16_t* p) {   // datasheet CRC-4 over words 0..6, word 7 = 0
    uint16_t n[8]; for (int i = 0; i < 7; ++i) n[i] = p[i]; n[0] &= 0x0FFF; n[7] = 0;
    uint16_t r = 0;
    for (int c = 0; c < 16; ++c) {
        r ^= (c % 2) ? (n[c >> 1] & 0xFF) : (n[c >> 1] >> 8);
        for (int b = 8; b > 0; --b) r = (r & 0x8000) ? (uint16_t)((r << 1) ^ 0x3000) : (uint16_t)(r << 1);
    }
    return (r >> 12) & 0xF;
}

static void sensor() {
    // MS5837-30BA datasheet example coefficients and conversions (19.8 C, ~4 bar).
    const uint16_t c[7] = {0x0000, 34982, 36352, 20328, 22354, 26646, 26146};
    for (int i = 0; i < 7; ++i) g_fake.prom[i] = c[i];
    g_fake.prom[0] = (uint16_t)(crc4(g_fake.prom) << 12);
    g_fake.d1 = 4958179; g_fake.d2 = 6815414;
}

struct Run { unsigned samples = 0, failed = 0, max_tx = 0, delays = 0; float p = 0, t = 0; };

static Run tick(uint32_t ms) {
    Run r; bar30::Sample s;
    for (uint32_t elapsed = 0; elapsed < ms; elapsed += 2, host_millis += 2) {
        unsigned tx0 = g_fake.transactions, d0 = host_delay_calls;
        bar30::Poll p = bar30::poll(s, 1013.25f);
        unsigned tx = g_fake.transactions - tx0;
        if (tx > r.max_tx) r.max_tx = tx;
        r.delays += host_delay_calls - d0;
        if (p == bar30::Poll::SAMPLE) { ++r.samples; r.p = s.pressure_mbar; r.t = s.temp_c; }
        if (p == bar30::Poll::FAILED) ++r.failed;
    }
    return r;
}

int main(int argc, char** argv) {
    const std::string scenario = argc > 1 ? argv[1] : "steady";
    sensor();
    assert(bar30::begin());
    if (scenario == "steady") {
        Run r = tick(2000);
        // Both OSRs leave conversion waits between calls, with at most a fetch and start.
        for (uint8_t osr : g_fake.osr_seen) assert(osr == OSR_BITS - 8);
        assert(r.samples >= 40);
        if (OSR_BITS == 8) assert(r.samples == 40);
        assert(r.delays == 0);
        assert(r.max_tx <= 3);
        assert(g_fake.early_adc_reads == 0 && r.failed == 0);
        // The same conversions through the blocking read() give the same numbers: one
        // compensation, D1 and D2 in their places.
        MS5837 ref(&Wire); assert(ref.begin(MS5837_TYPE_30)); assert(ref.read(OSR_BITS) == 0);
        assert(std::fabs(ref.getPressure() - r.p) < 1e-3f && std::fabs(ref.getTemperature() - r.t) < 1e-4f);
        // The datasheet worked example for these conversions: 3999.8 mbar, 19.81 C.
        assert(std::fabs(r.p - 3999.8f) < 0.5f && std::fabs(r.t - 19.81f) < 0.02f);
        printf("steady: %u samples in 2 s, max %u transactions per tick, %u waits, p=%.2f mbar t=%.2f C PASS\n",
               r.samples, r.max_tx, r.delays, r.p, r.t);
    } else if (scenario == "rollover") {
        tick(200);
        // Quiesce the pressure schedule before crossing the 32-bit millisecond wrap.
        g_fake.fail_next = 1;
        tick(100);
        host_millis = UINT32_MAX - 100;
        const Run r = tick(2500);
        assert(r.samples >= 30 && r.delays == 0 && r.max_tx <= 3);
        assert(g_fake.early_adc_reads == 0);
        puts("rollover: sample scheduling recovers across the clock wrap PASS");
    } else if (scenario == "recovery") {
        // Conversion writes fail for long enough to enter the runtime reset
        // path. A readable but corrupted PROM must keep depth unavailable.
        g_fake.reject_conversion = true;
        g_fake.prom[0] ^= 0x1000;
        const Run bad = tick(5600);
        assert(bad.failed >= 10 && bad.samples == 0 && !bar30::healthy());
        assert(bad.delays == 0 && bad.max_tx <= 3);

        g_fake.reject_conversion = false;
        const Run corrupt = tick(2200);
        assert(corrupt.samples == 0 && !bar30::healthy());
        assert(corrupt.delays == 0 && corrupt.max_tx <= 3);

        g_fake.prom[0] ^= 0x1000;
        const Run recovered = tick(2500);
        assert(recovered.samples >= 5 && bar30::healthy());
        assert(recovered.delays == 0 && recovered.max_tx <= 3);
        printf("recovery: invalid PROM suppressed, then %u samples without a tick wait PASS\n",
               recovered.samples);
    } else if (scenario == "bus_error") {
        tick(200);
        g_fake.fail_next = 1;                       // the next conversion command fails
        Run bad = tick(100);
        assert(bad.failed == 1);
        unsigned tx = g_fake.transactions;
        tick(380);                                  // inside the 500 ms back-off: no traffic
        assert(g_fake.transactions == tx);
        Run back = tick(400);
        assert(back.samples >= 5 && back.failed == 0);
        printf("bus_error: one FAILED, silent back-off, then %u samples PASS\n", back.samples);
    } else {
        return 2;
    }
    return 0;
}
