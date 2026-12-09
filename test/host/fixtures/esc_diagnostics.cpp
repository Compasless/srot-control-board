#include <cassert>
#include <math.h>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>
#include "config.h"

#define MAV_SEVERITY_ERROR 3
#define MAV_SEVERITY_WARNING 4

struct Snap {
    bool armed = false;
    bool thr_link_ok = false;
    bool demand_valid = false;
    uint32_t demand_stamp_ms = 0;
    uint8_t esc_present = 0;
    float esc_warning = NAN;
    float demand[NUM_THRUSTERS]{};
};

static std::vector<std::pair<uint8_t, std::string>> status_texts;
static void sendStatusText(uint8_t severity, const char* message) {
    status_texts.emplace_back(severity, message);
}
static void queueStatusText(uint8_t severity, const char* message) {
    sendStatusText(severity, message);
}

#include "esc_diagnostics.inc"

static void sample(Snap& snap, uint32_t now) {
    snap.demand_valid = true;
    snap.demand_stamp_ms = now;
    reportEscNotDetected(snap, now);
}

int main() {
    Snap snap;
    snap.armed = true;
    snap.thr_link_ok = true;

    sample(snap, 0); // Idle at arm is not evidence of missing ESCs.
    assert(status_texts.empty() && s_esc_ever_seen == 0);

    snap.demand[0] = 0.3f;
    sample(snap, 100);
    sample(snap, 599);
    assert(status_texts.empty());
    sample(snap, 600);
    assert(status_texts.size() == 1);
    assert(status_texts[0].first == MAV_SEVERITY_WARNING);
    assert(status_texts[0].second == "Thruster 1 no telemetry under demand");

    snap.esc_present = 1;
    snap.demand[1] = 0.4f;
    sample(snap, 700);
    assert(s_esc_ever_seen == 1);
    sample(snap, 1200);
    assert(status_texts.size() == 2);
    assert(status_texts[1].second == "Thruster 2 no telemetry under demand");

    snap.esc_present = 3;
    sample(snap, 1201);
    assert(s_esc_ever_seen == 3);
    assert(status_texts.size() == 2);

    snap.esc_present = 1;
    sample(snap, 1300);
    assert(status_texts.size() == 3);
    assert(status_texts[2].first == MAV_SEVERITY_ERROR);
    assert(status_texts[2].second == "Thruster 2 LOST telemetry under demand");
    sample(snap, 1400);
    assert(status_texts.size() == 3);

    snap.demand[2] = 0.5f;
    sample(snap, 1500);
    snap.demand_stamp_ms = 1400;
    reportEscNotDetected(snap, 1600); // Stale demand cannot qualify as a spin command.
    assert(status_texts.size() == 3);
    status_texts.clear();
    snap.armed = false;
    snap.esc_warning = 4;
    reportEscNotDetected(snap, 1700);
    assert(status_texts.size() == 1);
    assert(status_texts.back().second == "RPM feedback invalid mask=04 feedforward");
    reportEscNotDetected(snap, 1701);
    assert(status_texts.size() == 1);
    snap.esc_warning = NAN;
    reportEscNotDetected(snap, 1702);
    snap.esc_warning = 4;
    reportEscNotDetected(snap, 1703);
    assert(status_texts.size() == 1);
    snap.esc_warning = 0;
    reportEscNotDetected(snap, 1704);
    snap.esc_warning = 4;
    reportEscNotDetected(snap, 1705);
    assert(status_texts.size() == 2);
}
