#include <cassert>
#include <cstdio>
#include <string>
#include <vector>
#include <utility>
#include "comms/mavlink_bridge.h"

static std::vector<std::pair<uint8_t, std::string>> notices;
namespace mav_stream {
void queueStatusText(uint8_t severity, const char* text) { notices.emplace_back(severity, text); }
}
namespace ui_log {
static std::string latest;
void set(const char* text) { latest = text; }
}
namespace thruster_link {
static uint32_t reset_sequence = 0, resyncs = 0;
static bool link = true, bytes = false;
uint32_t picoResetSequence() { return reset_sequence; }
bool linkOk() { return link; }
bool bytesRecent() { return bytes; }
uint32_t flapCount() { return resyncs; }
void resyncRx() { ++resyncs; }
}
static uint32_t previous_reset_seq = 0, reboot_cnt = 0, last_stall_ms = 0;
static bool prev_link = false;
static void tick(bool fresh = true) {
#include "pico_reset_notice.inc"
#include "pico_link_notice.inc"
}

int main() {
    host_millis = 10000;
    tick();
    assert(notices.empty());
    thruster_link::reset_sequence = 1;
    tick(false);
    assert(notices.empty() && previous_reset_seq == 0);
    tick();
    assert(reboot_cnt == 1 && notices.size() == 1);
    assert(notices.back().first == MAV_SEVERITY_CRITICAL);
    assert(notices.back().second == ui_log::latest && ui_log::latest == "PICO REBOOT#1");
    tick();
    assert(notices.size() == 1);
    thruster_link::link = false;
    tick();
    assert(thruster_link::resyncs == 1 && notices.size() == 2);
    assert(notices.back().first == MAV_SEVERITY_CRITICAL);
    assert(notices.back().second.find("PICO-SILENT") != std::string::npos);
    tick();
    assert(thruster_link::resyncs == 1 && notices.size() == 2);
    thruster_link::link = true;
    tick();
    thruster_link::bytes = true;
    thruster_link::link = false;
    tick();
    assert(notices.back().second.find("LINK-NOISE") != std::string::npos);
    thruster_link::link = true;
    tick();
    last_stall_ms = host_millis - 100;
    thruster_link::link = false;
    tick();
    assert(notices.back().second.find("ESP32-STALL") != std::string::npos);
    puts("pico_health: fresh reboot evidence, queued critical notices, classified link-loss edges and single resync");
}
