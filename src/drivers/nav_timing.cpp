#ifdef SROT_ICM42605
#include "drivers/nav_timing.h"
#include "drivers/bar30.h"
#include "config.h"
#include <Arduino.h>
#include <esp_err.h>

namespace nav_timing {
static_assert(I2C_ADDR_BAR30 == 0x76 && (I2C_ADDR_BNO085 == 0x4a || I2C_ADDR_BNO085 == 0x4b),
              "Recheck I2C0 timing address map");
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static Window windows[2]{};
volatile Activity activity{};
static unsigned active = 0;
static Step stage = Startup;
static uint32_t stage_ms = 0;

// Called by the pinned master driver in task context after releasing its bus.
extern "C" void srot_nav_complete(uint8_t address, uint32_t elapsed, int error, unsigned clears) {
    const Device d = device(address);
    const Result result = error == ESP_ERR_NOT_FINISHED ? Deferred :
                          error == ESP_ERR_TIMEOUT ? TimedOut : error == ESP_FAIL ? Nack : Ok;
    portENTER_CRITICAL(&mux);
    windows[active].add(d, elapsed, result, clears);
    portEXIT_CRITICAL(&mux);
    if (d == Baro && result == Deferred) bar30::noteDeferredTransfer();
}

void observe(uint32_t us, uint32_t cycles, uint32_t mhz, Activity a, Activity b) {
    portENTER_CRITICAL(&mux);
    windows[active].observe(us, cycles, mhz, a, b);
    portEXIT_CRITICAL(&mux);
}

void section(Section site, uint32_t us) {
    portENTER_CRITICAL(&mux);
    windows[active].section(site, us);
    portEXIT_CRITICAL(&mux);
}

void tick(Task task, bool overrun, bool skipped) {
    portENTER_CRITICAL(&mux);
    windows[active].tick(task, overrun, skipped);
    portEXIT_CRITICAL(&mux);
}

void profile(uint32_t in, uint32_t pre, uint32_t pid, uint32_t out) {
    portENTER_CRITICAL(&mux);
    auto& w = windows[active];
    w.ctlUs[0] += in;
    w.ctlUs[1] += pre;
    w.ctlUs[2] += pid;
    w.ctlUs[3] += out;
    const uint32_t phases[] = {in, pre, pid, out};
    for (unsigned i=0; i<4; ++i)
        if (phases[i] > w.maxPhaseUs[i]) w.maxPhaseUs[i] = phases[i];
    ++w.profiles;
    portEXIT_CRITICAL(&mux);
}

void heartbeatSnapshotMiss() {
    portENTER_CRITICAL(&mux);
    ++windows[active].hbSnapshotMiss;
    portEXIT_CRITICAL(&mux);
}

void tx(unsigned room, unsigned len, bool named, bool heartbeat) {
    portENTER_CRITICAL(&mux);
    windows[active].recordTx(room, len, named, heartbeat);
    portEXIT_CRITICAL(&mux);
}

void lockWait(uint8_t site, uint32_t elapsedUs, bool acquired) {
    portENTER_CRITICAL(&mux);
    windows[active].lockWait(site, elapsedUs, acquired);
    portEXIT_CRITICAL(&mux);
}

void pressure(uint32_t gapMs, uint32_t ageMs) {
    portENTER_CRITICAL(&mux);
    windows[active].pressure(gapMs, ageMs);
    portEXIT_CRITICAL(&mux);
}

void published(uint32_t nowUs) {
    // Single writer (ControlLoop). Keep the previous edge across windows.
    static uint32_t previousUs = 0;
    static bool havePrevious = false;
    const uint32_t gap = havePrevious ? nowUs-previousUs : 0;
    previousUs = nowUs;
    havePrevious = true;
    portENTER_CRITICAL(&mux);
    windows[active].published(gap);
    portEXIT_CRITICAL(&mux);
}

void pico(PicoEvent event) {
    portENTER_CRITICAL(&mux);
    ++windows[active].picoCount[event];
    portEXIT_CRITICAL(&mux);
}

void referenceLockMiss() {
    portENTER_CRITICAL(&mux);
    ++windows[active].refCounts[0];
    portEXIT_CRITICAL(&mux);
}

void reference(inertial::ReferenceCheck check, uint32_t stamp) {
    static uint32_t previous = 0;
    const uint32_t gap = previous ? stamp-previous : 0;
    if (check.result == inertial::ReferenceCheck::Accepted) previous = stamp;
    portENTER_CRITICAL(&mux);
    windows[active].recordRef(check, gap);
    portEXIT_CRITICAL(&mux);
}

void mark(Step step) {
    const uint32_t now = millis();
    portENTER_CRITICAL(&mux);
    stage = step;
    stage_ms = now;
    portEXIT_CRITICAL(&mux);
}

const Window& closeWindow(uint32_t now) {
    // Only Core 0 changes the index. No clearing, bin scans or formatting
    // while Core 1 is blocked.
    static uint32_t last = 0;
    windows[active ^ 1] = {};
    portENTER_CRITICAL(&mux);
    auto& closed = windows[active];
    active ^= 1;
    closed.step = stage;
    closed.step_ms = (int32_t)(now-stage_ms) > 0 ? now-stage_ms : 0;
    portEXIT_CRITICAL(&mux);
    closed.duration_ms = now-last;
    last = now;
    return closed;
}
} // namespace nav_timing
#endif
