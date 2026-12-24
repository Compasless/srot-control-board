#include <set>
#include <cassert>
#include <math.h>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>
#include "common/mavlink.h"
#include "Arduino.h"
#include "config.h"
#include "thruster_link_proto.h"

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
    tl_esc_stats_t esc_stats{};
    tl_edt_t edt{};
    uint32_t esc_stats_stamp_ms = 0;
};

static std::vector<std::pair<uint8_t, std::string>> status_texts;
static void sendStatusText(uint8_t severity, const char* message) {
    status_texts.emplace_back(severity, message);
}
static void queueStatusText(uint8_t severity, const char* message) {
    sendStatusText(severity, message);
}

#include "esc_diagnostics.inc"

static std::vector<mavlink_named_value_float_t> rates;
#include "comms/packed_names.h"
using mav_stream::PackedNames;
namespace mav {
static int waiting = 0;
static int pending() { return waiting; }
static void tapOnly(const mavlink_message_t&) {}
static bool tx(const mavlink_message_t& m) {
    assert(m.msgid == MAVLINK_MSG_ID_NAMED_VALUE_FLOAT && m.sysid == 1 && m.compid == 1);
    mavlink_named_value_float_t v{};
    mavlink_msg_named_value_float_decode(&m, &v);
    rates.push_back(v);
    return true;
}
}
#include "esc_reply_rates.inc"

static void checkRates() {
    Snap s;
    s.thr_link_ok = true;
    host_millis = 2000;
    sendEscReplyRate(s, 500);
    assert(rates.empty()); // legacy Pico, no made-up zeros
    s.esc_stats_stamp_ms = host_millis;
    s.esc_stats.window_ms = 1050;
    for (auto& c : s.esc_stats.counts) c = {1050, 210, 21, 819};
    sendEscReplyRate(s, 0);
    mav::waiting = 61;                     // more than 5 ms of wire already taken
    sendEscReplyRate(s, 500);
    assert(rates.empty());
    mav::waiting = 0;
    const char* stems[] = {"ESC_ERPM", "ESC_EDT", "ESC_CRC", "ESC_NONE"};
    const float expected[] = {1000, 200, 20, 780};
    for (int i = 0; i < 32; ++i) {
        host_millis += 10;
        sendEscReplyRate(s, 500);
        assert(rates.size() == size_t(i + 1));
        const auto& v = rates.back();
        assert(v.time_boot_ms == 2000 && v.value == expected[i % 4]);
        assert(std::string(v.name) == stems[i % 4] + std::to_string(i / 4 + 1));
    }
    sendEscReplyRate(s, 500);
    host_millis = s.esc_stats_stamp_ms = 3000;
    s.thr_link_ok = false;
    sendEscReplyRate(s, 500);
    s.thr_link_ok = true;
    sendEscReplyRate(s, 2000);
    assert(rates.size() == 32);
    sendEscReplyRate(s, 500);
    assert(rates.size() == 33 && rates.back().time_boot_ms == 3000);
    for (int i=1; i<32; ++i) sendEscReplyRate(s, 500);
    s.edt.schema = TL_EDT_SCHEMA;
    s.edt.temperature_valid = 0x81;
    s.edt.temperature_c[0] = 35;
    s.edt.voltage_valid = 2;
    s.edt.voltage_qv[1] = 61;
    s.edt.status_valid = 1;
    s.esc_present = 0x7f;
    for (int i=0; i<24; ++i) sendEscReplyRate(s, 500);
    assert(rates.size()==67);
    assert(std::string(rates[64].name)=="ESC_TEMP1" && rates[64].value==35);
    assert(std::string(rates[65].name)=="ESC_STAT1" && rates[65].value==0);
    assert(std::string(rates[66].name)=="ESC_V2" && rates[66].value==15.25f);
    host_millis += TL_ESC_STALE_MS;
    sendEscReplyRate(s, 500);
    assert(rates.size() == 67);
    // Trace mode starts with valid EDT, even in a short TX window.
    host_millis = s.esc_stats_stamp_ms = 6000;
    rates.clear();
    s.edt.temperature_valid = 0xff;
    s.edt.voltage_valid = s.edt.status_valid = 0;
    for (int i=0; i<7; ++i) {
        sendEscReplyRate(s, 500, true);
        assert(rates.size()==size_t(i+1));
        assert(std::string(rates.back().name)=="ESC_TEMP"+std::to_string(i+1));
    }
    sendEscReplyRate(s, 500, true);
    assert(rates.size()==7);
    // A busy link that sends two fields a window still reaches every ESC: the
    // rotation resumes where the last window stopped (2026-12-15: M7 went silent).
    rates.clear();
    std::set<std::string> seen;
    for (int w = 0; w < 7; ++w) {
        host_millis = s.esc_stats_stamp_ms = 7000 + 600 * w;
        sendEscReplyRate(s, 500, true);
        sendEscReplyRate(s, 500, true);
    }
    for (const auto& r : rates) seen.insert(r.name);
    for (int i = 1; i <= 7; ++i) assert(seen.count("ESC_TEMP" + std::to_string(i)));
    puts("ESC diagnostic rates: 32 MAVLink fields, timing, stale data, TX reserve and legacy Pico PASS");
}

static void sample(Snap& snap, uint32_t now) {
    snap.demand_valid = true;
    snap.demand_stamp_ms = now;
    reportEscNotDetected(snap, now);
}

int main() {
    checkRates();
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
