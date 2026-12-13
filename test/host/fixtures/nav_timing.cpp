#include <cassert>
#include <cmath>
#include <cstring>
#include <set>
#include <string>
#include "drivers/nav_timing.h"
#include "Arduino.h"
#include "config.h"

static nav_timing::Window snapshot;
static uint32_t closed;
static unsigned sent;
const nav_timing::Window& nav_timing::closeWindow(uint32_t now) {
    closed = now;
    return snapshot;
}

static void sendNamed(uint32_t stamp, const char* key, float value) {
    assert(stamp == closed && strlen(key) <= 10);
    if (!strcmp(key, "BNO_MAXUS")) assert(value == 837422);
    ++sent;
}

#define MAVLINK_MSG_ID_NAMED_VALUE_FLOAT_LEN 18
#define MAVLINK_NUM_NON_PAYLOAD_BYTES 12
#include "nav_timing.inc"

int main() {
    using namespace nav_timing;
    Window w{};
    assert(device(0x4a) == Bno && device(0x4b) == Bno);
    assert(device(0x68) == Icm && device(0x76) == Baro);
    assert(device(0x3c) == Unknown);
    for (int i=0; i<99; ++i) w.add(Bno, 377, Ok, 0);
    w.add(Bno, 837422, TimedOut, 2);
    w.add(Baro, 125, Nack, 0);
    w.add(Icm, 10, Deferred, 0);
    w.add(Unknown, 90000, Ok, 9);
    assert(w.bus[Bno].count == 100 && w.bus[Bno].worst == 837422);
    assert(w.bus[Bno].p99() == 500);
    assert(w.bus[Bno].timeout == 1 && w.bus[Bno].clears == 2);
    assert(w.bus[Baro].nack == 1 && w.bus[Baro].count == 1);
    assert(w.bus[Icm].deferred == 1 && !w.bus[Icm].timeout && !w.bus[Icm].count);
    assert(std::isnan(w.bus[Icm].p99()));
    w.add(Baro, 8494, Ok, 0);
    assert(w.bus[Baro].p99() >= 8494 && w.bus[Baro].p99() <= 10000);
    w.tick(Sensor, false);
    w.tick(Control, true);
    w.tick(Control, false);
    assert(w.loops[Sensor].count == 1 && w.loops[Control].count == 2);
    assert(w.loops[Control].overrun == 1 && !w.loops[Sensor].overrun);
    std::set<std::string> keys;
    for (unsigned i=0; i<Window::fieldCount; ++i) {
        char name[11]{};
        const float value = w.field(i, name);
        assert(strlen(name) && strlen(name) <= 10 && keys.insert(name).second);
        if (!strcmp(name,"BNO_MAXUS")) assert(value == 837422);
        if (!strcmp(name,"ICM_MAXUS")) assert(std::isnan(value));
        if (!strcmp(name,"CTL_OVR")) assert(value == 1);
    }
    assert(keys.count("BNO_P99US") && keys.count("BAR_CLR") && keys.count("ICM_MAXUS"));
    assert(keys.count("SNS_N") && keys.count("CTL_OVR") && keys.count("DSH_OVR"));
    snapshot = w;
    sendNavTiming(5000, 0);
    assert(!closed);
    host_serial_room = 541;
    sendNavTiming(5010, 500);
    assert(closed == 5010 && !sent);
    host_serial_room = 1024;
    for (unsigned i=0; i<Window::fieldCount; ++i) {
        sendNavTiming(5020 + i*10, 500);
        assert(sent == i + 1);
    }
    sendNavTiming(5500, 500);
    assert(sent == Window::fieldCount);
    sendNavTiming(10010, 500);
    sendNavTiming(12510, 500);
    assert(closed == 10010 && sent == Window::fieldCount + 1);
}
