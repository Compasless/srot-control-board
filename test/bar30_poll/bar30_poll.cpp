// Runs the real src/drivers/bar30.cpp and lib/MS5837 against a fake sensor and a
// simulated clock, one call per 2 ms sensor-task tick. See README.
#include "Arduino.h"
#include "Wire.h"
#include "drivers/bar30.h"
#include "comms/params.h"
#include <MS5837.h>
#include <cstring>
#include <string>
#include "drivers/bar30_bus.h"
#include "config.h"

static bool stuck, clockHeld, owned;
static unsigned clears, stops, pulses, notices, ready, takeovers, restores, idle;
static bool restoreFails;
struct FakePins {
    bool data=true, clock=true;
    void takeOver() { ++takeovers; }
    bool restore() { ++restores; return !restoreFails; }
    unsigned halves=0;
    void half() { assert(++halves<=43); }
    uint8_t lines() { return 2*(data && !stuck) + (clock && !clockHeld); }
    void sda(bool release) {
        if (!data && release && clock && !clockHeld) {
            assert(pulses==9);
            ++stops;
            if (stuck) g_fake.reject_reset=stuck=false;
        }
        data=release;
    }
    void scl(bool release) {
        if (!clock && release && data && !clockHeld) ++pulses;
        clock=release;
    }
};
namespace bar30 {
bool tryClear(ClearResult& r) {
    if (owned) return false;
    ++clears;
    pulses=0;
    FakePins io;
    pulseBus(io,r);
    assert(io.data && io.clock);
    return true;
}
void reportRecovery(const char* text, bool) {
    assert(strlen(text)<50);
    if (strstr(text,"Bar30 #")) ++notices;
    if (strstr(text,"SDA/SCL 11>11 clk0 idle")) ++idle;
    if (strstr(text,"Bar30 ready")) ++ready;
}
}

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

// Conversion slope for the fixture PROM and D2, rounded to the nearest count.
static constexpr float D1_COUNTS_PER_MBAR = 149.936f;
static constexpr float MBAR_PER_METRE = .99802f * 9.80665f * 10.f;

static Run tick(uint32_t ms, float down_m_s = 0, float noise_mbar = 0) {
    Run r; bar30::Sample s;
    const auto startD1 = g_fake.d1;
    for (uint32_t elapsed = 0; elapsed < ms; elapsed += 2, host_millis += 2) {
        if (down_m_s != 0 || noise_mbar != 0) {
            const float noise = (elapsed/50 % 2) ? -noise_mbar : noise_mbar;
            const float pressureChange = down_m_s * (elapsed*.001f) * MBAR_PER_METRE + noise;
            g_fake.d1 = startD1 + int32_t(std::lround(pressureChange * D1_COUNTS_PER_MBAR));
        }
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
    using bar30::InitStatus;
    sensor();
    bar30::begin();
    assert(host_delay_calls == 0 && g_fake.transactions == 0);
    assert(bar30::healthReason() == 3 && bar30::initStatus() == InitStatus::WAITING);
    if (scenario == "hold_time") {
        // How long a call holds the 500 Hz sensor task. The blocking read() waits for each
        // conversion inside the call; poll() starts it, returns, and fetches on a later tick.
        tick(400);
        MS5837 ref(&Wire); assert(ref.begin(MS5837_TYPE_30));
        uint32_t worstRead = 0;
        for (int i = 0; i < 5; ++i) {
            const uint32_t before = host_millis;
            assert(ref.read(OSR_BITS) == 0);
            if (host_millis - before > worstRead) worstRead = host_millis - before;
        }
        uint32_t worstPoll = 0, delays = 0; unsigned worstTx = 0;
        for (uint32_t elapsed = 0; elapsed < 4000; elapsed += 2, host_millis += 2) {
            bar30::Sample s;
            const uint32_t before = host_millis, d0 = host_delay_calls;
            const unsigned tx0 = g_fake.transactions;
            bar30::poll(s, 1013.25f);
            if (host_millis - before > worstPoll) worstPoll = host_millis - before;
            if (g_fake.transactions - tx0 > worstTx) worstTx = g_fake.transactions - tx0;
            delays += host_delay_calls - d0;
        }
        assert(worstRead >= 2u * (MS5837::conversionMillis(OSR_BITS) - 1u));   // the trap is real
        assert(worstPoll == 0 && delays == 0 && worstTx <= 3);
        printf("hold_time: blocking read() held the task %u ms per call; poll() %u ms, %u delay() calls, at most %u transactions per call PASS\n",
               (unsigned)worstRead, (unsigned)worstPoll, (unsigned)delays, worstTx);
        return 0;
    }
    if (scenario == "hot_unplug") {
        assert(tick(1000).samples && bar30::healthy());
        // The Bar30 disappears while in service. Every addressed command
        // NACKs with both lines idle. Account for the entire ICM profile
        // Wire budget per failed command plus the next SensorRead tick.
        g_fake.fail_next = 10000;
        const auto start = host_millis;
        unsigned worst = 0, attempts = 0;
        while (host_millis - start < 120000) {
            const auto before = host_millis;
            const auto pass = tick(2);
            assert(!pass.samples && !pass.delays && pass.max_tx <= 1);
            attempts += pass.max_tx;
            host_millis += 8 * pass.max_tx;
            const unsigned gap = host_millis - before;
            if (gap > worst) worst = gap;
            if (host_millis - start > 1500) assert(!bar30::healthy());
        }
        assert(attempts >= 59 && attempts <= 65 && worst <= 10);
        assert(!takeovers && !stops && !pulses && idle == notices && idle >= 59);
        g_fake.fail_next = 0;
        assert(tick(2500).samples && bar30::healthy());
        printf("hot_unplug: %u failed transfers, max modeled service gap %u ms, recovered PASS\n",
               attempts, worst);
        return 0;
    } else if (scenario == "idle_retry") {
        // An absent MS5837 NACKs RESET with SDA/SCL both high. Reproduce
        // repeated retries while the gyro and tilt reference share this port.
        g_fake.reject_reset = true;
        const auto absent = tick(6800);
        assert(absent.samples == 0 && !bar30::healthy());
        assert(g_fake.reset_commands >= 5 && notices >= 4);
        assert(!stops && !pulses);
        g_fake.reject_reset = false;
        const auto back = tick(2500);
        assert(back.samples && bar30::healthy() && ready == 1);
        assert(!stops && !pulses && !host_delay_calls);
        assert(idle == notices && !takeovers && !restores);
        puts("idle_retry: RESET NACKs, zero extra SCL or STOP, hot reconnect PASS");
        return 0;
    }
    if (scenario == "stuck_boot") {
        // A held SDA needs nine clocks and a STOP before RESET can succeed.
        stuck = g_fake.reject_reset = true;
        assert(tick(2).failed == 1 && !bar30::healthy());
        assert(tick(200).samples && bar30::healthy());
        assert(g_fake.reset_commands == 2 && stops==1 && pulses==9 && notices==1 && ready==1);
        assert(g_fake.transactions >= 16);
        bar30::requestRecovery();
        assert(!bar30::healthy() && !tick(4).samples);
        assert(tick(120).samples && ready==2);
        assert(stops==1 && notices==2 && clears==2 && idle==1);
        assert(takeovers==1 && restores==1);
        stops = notices = clears = ready = 0;
        g_fake.prom[0] ^= 0x1000;
        host_millis += DEPTH_STALE_MS;
        assert(!bar30::healthy());
        owned=true;
        assert(!tick(40).samples && clears==0);
        owned=false;
        assert(!tick(100).samples && clears==1 && bar30::initStatus()==InitStatus::PROM_INVALID);
        sensor();
        clockHeld=true;
        assert(!tick(2100).samples && pulses==0 && stops==0 && clears==2 && takeovers==1);
        clockHeld=false;
        assert(tick(2200).samples && bar30::healthy());
        assert(clears==3 && stops==0 && notices==3 && ready==1 && !host_delay_calls);
        // If routing cannot be restored, even released pads are not success.
        stuck = restoreFails = true;
        bar30::ClearResult bus;
        assert(bar30::tryClear(bus) && !bus.ready() && bus.after==3);
        assert(takeovers==2 && restores==2);
        puts("stuck_boot: nine clocks, STOP, stale pair, port busy, CRC, held clock and recovery PASS");
        return 0;
    }
    if (scenario == "startup_faults") {
        g_fake.reject_reset = true;
        const auto reset = tick(100);
        assert(reset.failed == 3 && reset.samples == 0 && reset.max_tx == 1);
        assert(bar30::initStatus() == InitStatus::RESET_IO && bar30::healthReason() == 3);
        assert(tick(1000).max_tx == 0); // All three quick startup attempts have been used.

        g_fake.reject_reset = false;
        g_fake.reject_prom = true;
        const auto promIo = tick(2100);
        assert(promIo.samples == 0 && bar30::initStatus() == InitStatus::PROM_IO);
        g_fake.reject_prom = false;
        g_fake.short_prom = true;
        const auto shortProm = tick(2100);
        assert(shortProm.samples == 0 && bar30::initStatus() == InitStatus::PROM_SHORT);
        g_fake.short_prom = false;
        g_fake.prom[0] ^= 0x1000;
        const auto crc = tick(2100);
        assert(crc.samples == 0 && bar30::initStatus() == InitStatus::PROM_INVALID);

        sensor();
        g_fake.d1 = 3500000;
        const auto invalid = tick(2200);
        assert(invalid.samples == 0 && bar30::healthReason() == 3);
        assert(bar30::initStatus() == InitStatus::PRESSURE_INVALID);
        const unsigned resets = g_fake.reset_commands;
        assert(tick(5500).samples == 0 && g_fake.reset_commands > resets);
        assert(bar30::healthReason() == 3);
        sensor();
        assert(tick(800).samples >= 1 && bar30::healthy());
        assert(bar30::initStatus() == InitStatus::READY && host_delay_calls == 0);
        puts("startup_faults: reset, PROM I/O, short PROM, CRC, implausible pressure, and recovery PASS");
        return 0;
    }
    const auto calibrated = tick(34);
    assert(calibrated.samples == 0 && calibrated.failed == 0 && calibrated.max_tx <= 2);
    assert(g_fake.transactions == 15); // RESET and seven PROM command/request pairs.
    assert(bar30::healthReason() == 3 && bar30::initStatus() == InitStatus::WAITING);
    const auto startup = tick(100);
    assert(startup.samples > 0 && startup.failed == 0 && startup.delays == 0);
    assert(bar30::healthy() && bar30::initStatus() == InitStatus::READY);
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
        // The 1.5 s freshness deadline now preempts ten half-second
        // conversion retries. Require the PROM reloads themselves instead.
        // The pressure conversion already running when the fault began may still arrive.
        assert(bad.failed >= 4 && bad.samples <= 1 && !bar30::healthy());
        assert(idle >= 2 && stops == 0 && takeovers == 0 && g_fake.reset_commands >= 3 && bar30::initStatus()==InitStatus::PROM_INVALID);
        assert(bad.delays == 0 && bad.max_tx <= 3);

        g_fake.reject_conversion = false;
        const Run corrupt = tick(2200);
        assert(corrupt.samples == 0 && !bar30::healthy());
        assert(corrupt.delays == 0 && corrupt.max_tx <= 3);
        assert(bar30::initStatus() == InitStatus::PROM_INVALID);

        g_fake.prom[0] ^= 0x1000;
        const Run recovered = tick(2500);
        assert(recovered.samples >= 5 && bar30::healthy());
        assert(recovered.delays == 0 && recovered.max_tx <= 3);
        printf("recovery: invalid PROM suppressed, then %u samples without a tick wait PASS\n",
               recovered.samples);
    } else if (scenario == "deferred") {
        tick(200);
        // Refuse one transfer at every phase of the cycle: conversions run back to back at
        // OSR 8192, so this meets the D1 start, both fetches and the D2 start.
        for (unsigned phase = 0; phase < 300; phase += 2) {
            tick(200 + phase);
            g_fake.defer_next = 1;
            unsigned waited = 0;
            while (g_fake.defer_next) { assert(!tick(2).failed); assert((waited += 2) <= 60); }
            const auto refused = host_millis;
            bar30::Sample next;
            while (bar30::poll(next, 1013.25f) != bar30::Poll::SAMPLE || int32_t(next.stamp_ms-refused) < 0) {
                assert(host_millis - refused < 120);
                host_millis += 2;
            }
            assert(bar30::healthy() && !g_fake.early_adc_reads);
        }
        // With a period between samples each stage can be met by name.
        if (OSR_BITS == 8) for (unsigned stage = 0; stage < 3; ++stage) {
            // Synchronize just after a sample, then defer D1, the D1
            // fetch or the D2 fetch. No partial pair may be published.
            bar30::Sample out;
            unsigned steps = 0;
            while (bar30::poll(out, 1013.25f) != bar30::Poll::SAMPLE) {
                assert(++steps < 60);
                host_millis += 2;
            }
            auto old = out.stamp_ms;
            auto start = host_millis;
            for (unsigned i=0; i<stage; ++i) {
                host_millis += 60;
                assert(bar30::poll(out,1013.25f) == bar30::Poll::PENDING);
            }
            host_millis += 60;
            g_fake.defer_next = 1;
            assert(bar30::poll(out,1013.25f) == bar30::Poll::PENDING);
            assert(!g_fake.defer_next && out.stamp_ms == old);
            auto failedAt = host_millis;
            host_millis += 2;
            auto recovered = tick(60);
            assert(recovered.samples && !recovered.failed && !recovered.delays);
            assert(g_fake.pressure_ms > failedAt && failedAt >= start);
        }
        g_fake.defer_next = 2;
        Run blocked = tick(120);
        assert(blocked.failed == 1 && !blocked.samples && !blocked.delays);
        unsigned tx = g_fake.transactions;
        tick(350);
        assert(g_fake.transactions == tx);
        assert(tick(400).samples && bar30::healthy());
        puts("deferred: one fresh pair retry, repeated refusal backs off PASS");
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
    } else if (scenario == "pressure_time") {
        constexpr float speed = .2f;
        const uint32_t wait = MS5837::conversionMillis(OSR_BITS);
        const uint32_t initialD1 = g_fake.d1;
        uint32_t published = 0, stamp = 0;
        unsigned samples = 0;
        float depth = 0, maxAcquisitionError = 0, maxPublicationError = 0;
        for (unsigned elapsed = 0; elapsed < 2000; elapsed += 2, host_millis += 2) {
            // The converter holds the pressure of its own conversion, however late it is read.
            if (g_fake.convert_kind != 0 || millis() - g_fake.convert_ms < wait)
                g_fake.d1 = initialD1 + uint32_t(speed * elapsed * .001f * MBAR_PER_METRE * D1_COUNTS_PER_MBAR);
            // Every other sample is collected 20 ms late, as a busy bus would.
            if ((samples % 2) && g_fake.convert_kind == 0 &&
                millis() - g_fake.convert_ms < wait + 20) continue;
            bar30::Sample current;
            if (bar30::poll(current, 1013.25f) != bar30::Poll::SAMPLE) continue;
            // At OSR 8192 the next conversion already runs, so the stamp is checked by the rate.
            if (OSR_BITS == 8) assert(current.stamp_ms == g_fake.pressure_ms + wait/2);
            assert(millis() - current.stamp_ms >= wait/2);
            if (samples > 1) {
                const float change = current.depth_m - depth;
                const float onAcquisition = change * 1000 / (current.stamp_ms - stamp);
                const float onPublication = change * 1000 / (millis() - published);
                maxAcquisitionError = fmaxf(maxAcquisitionError, fabsf(onAcquisition-speed));
                maxPublicationError = fmaxf(maxPublicationError, fabsf(onPublication-speed));
            }
            depth = current.depth_m;
            stamp = current.stamp_ms;
            published = millis();
            ++samples;
        }
        assert(samples >= 30 && bar30::healthy());
        assert(maxAcquisitionError < .004f && maxPublicationError > .04f);
        printf("pressure_time: peak rate error %.4f at fetch and %.4f at acquisition PASS\n",
               maxPublicationError, maxAcquisitionError);
    } else if (scenario == "temperature_reuse") {
        // The hull goes from air into water: 0.23 C/s, the fastest seen on the vehicle, at
        // one true pressure. The raw D1 moves with the temperature, as the part's does.
        MS5837 part(&Wire); assert(part.begin(MS5837_TYPE_30));
        const auto pressureOf = [&](uint32_t d1, uint32_t d2) { part.compute(d1, d2); return part.getPressure(); };
        constexpr float countsPerDegree = 32084, truth = 1013;
        const uint32_t warm = g_fake.d2 + uint32_t(10 * countsPerDegree);     // about 30 C
        const auto climate = [&](float seconds) {
            g_fake.d2 = warm - uint32_t(.23f * seconds * countsPerDegree);
            const float low = pressureOf(1000000, g_fake.d2), high = pressureOf(5000000, g_fake.d2);
            g_fake.d1 = 1000000 + uint32_t((truth - low) / (high - low) * 4000000);
        };
        climate(0);
        bar30::requestRecovery();
        tick(400);
        g_fake.osr_seen.clear();
        unsigned samples = 0, temperatures = 0;
        int last = -1;
        float worst = 0;
        for (unsigned elapsed = 0; elapsed < 10000; elapsed += 2, host_millis += 2) {
            climate(elapsed * .001f);
            bar30::Sample now;
            const auto result = bar30::poll(now, 1013.25f);
            assert(result != bar30::Poll::FAILED);
            if (g_fake.convert_kind == 1 && last != 1) ++temperatures;
            last = g_fake.convert_kind;
            if (result != bar30::Poll::SAMPLE) continue;
            ++samples;
            worst = fmaxf(worst, fabsf(now.pressure_mbar - truth));
        }
        assert(temperatures >= 40 && temperatures <= 51);      // about five a second
        if (OSR_BITS == 13) assert(samples >= 440);            // it was 263 with D2 every time
        assert(worst < .2f);
        // A failed read discards the temperature too: the next sample converts both.
        g_fake.fail_next = 1;
        assert(tick(100).failed == 1);
        while (g_fake.convert_kind != 0) tick(2);
        while (g_fake.convert_kind == 0) tick(2);
        assert(g_fake.convert_kind == 1);
        printf("temperature_reuse: %.1f samples/s, %u temperatures in 10 s, worst error %.2f mbar PASS\n",
               samples / 10., temperatures, worst);
    } else if (scenario == "smooth_motion") {
        // Bring the pressure schedule forward in steps below half the clock
        // range, then put the simulated dive across the wrap.
        host_millis = UINT32_MAX/3;
        tick(1000);
        host_millis = 2*(UINT32_MAX/3);
        tick(1000);
        host_millis = UINT32_MAX - 1800;
        const auto still = tick(1000);
        const auto dive = tick(2000, .5f, .75f);
        assert(dive.samples >= 40 && dive.failed == 0 && bar30::healthy());
        assert(std::fabs(dive.p - still.p - MBAR_PER_METRE) < 5);
        const auto ascend = tick(2000, -.5f, .75f);
        assert(ascend.samples >= 40 && ascend.failed == 0 && bar30::healthy());
        assert(std::fabs(ascend.p - still.p) < 5);
        if (OSR_BITS == 8) assert(bar30::jitterP2P() > 15);
        printf("smooth_motion: %u dive and %u ascent samples at 0.50 m/s PASS\n",
               dive.samples, ascend.samples);
    } else if (scenario == "jitter_faults") {
        tick(1000);
        tick(700, .5f);
        // A jump during real motion must survive detrending and revoke depth.
        g_fake.d1 += uint32_t(18 * D1_COUNTS_PER_MBAR);
        const auto jump = tick(120, .5f);
        assert(jump.failed >= 1 && bar30::healthReason() == 1);
        assert(tick(800).samples >= 8 && bar30::healthy());

        const auto noise = tick(800, 0, 10);
        assert(noise.failed >= 10 && bar30::healthReason() == 1);
        assert(tick(800).samples >= 8 && bar30::healthy());

        const auto fast = tick(1500, .9f);
        assert(fast.failed >= 20 && bar30::healthReason() == 1);
        assert(tick(800).samples >= 8 && bar30::healthy());

        constexpr float gapSpeed = .38f;
        assert(tick(700, gapSpeed).failed == 0);
        host_millis += 200;
        g_fake.d1 += uint32_t(gapSpeed * .2f * MBAR_PER_METRE * D1_COUNTS_PER_MBAR);
        const auto afterGap = tick(100, gapSpeed);
        assert(afterGap.failed >= 1 && bar30::healthReason() == 1);
        assert(tick(800).samples >= 8 && bar30::healthy());

        g_params.baro_jit_max = 6;
        const auto lowLimit = tick(800, 0, 4);
        assert(lowLimit.failed >= 10 && bar30::healthReason() == 1);
        puts("jitter_faults: abrupt jump, oscillation, excessive ramp, gap and configured limit PASS");
    } else {
        return 2;
    }
    return 0;
}
