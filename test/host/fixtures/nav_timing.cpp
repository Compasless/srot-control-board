#include <cassert>
#include <cmath>
#include <cstring>
#include <set>
#include <string>
#include <vector>
#include <fstream>
#include "drivers/nav_timing.h"
#include "comms/named_batch.h"
#include "Arduino.h"
#include "config.h"

static nav_timing::Window snapshot;
static uint32_t closed;
static unsigned sent;
static std::set<std::string> emitted;
const nav_timing::Window& nav_timing::closeWindow(uint32_t now) {
    closed = now;
    return snapshot;
}

static void sendNamed(uint32_t stamp, const char* key, float value) {
    assert(stamp == closed && strlen(key) <= 10);
    if (!strcmp(key, "BNO_MAXUS")) assert(value == 837422);
    emitted.insert(key);
    ++sent;
}

static bool link_quiet = true, packed_on = false;
static bool linkQuiet() { return link_quiet; }
#define MAVLINK_MSG_ID_NAMED_VALUE_FLOAT_LEN 18
#define MAVLINK_NUM_NON_PAYLOAD_BYTES 12
#include "nav_timing.inc"
#define SROT_ICM_ARATI_MOUNT
namespace arati {
#include "nav_timing.inc"
}
#undef SROT_ICM_ARATI_MOUNT

// The same function with the control trace on: the window goes out packed.
struct TraceParams { float ctrl_trace; };
static TraceParams g_params{1};
struct mavlink_message_t { uint16_t id; uint64_t stamp; char name[11]; float data[58]; };
#define MAVLINK_MAX_PACKET_LEN 280
#define MAV_SYSTEM_ID 1
#define MAV_COMPONENT_ID 1
static void mavlink_msg_debug_float_array_pack(int, int, mavlink_message_t* m, uint64_t stamp,
                                               const char* name, uint16_t id, const float* data) {
    m->id = id; m->stamp = stamp;
    strncpy(m->name, name, 10); m->name[10] = 0;
    memcpy(m->data, data, sizeof(m->data));
}
static std::vector<mavlink_message_t> packed;
namespace mav { static void tx(const mavlink_message_t& m) { packed.push_back(m); } }
static struct { bool on() const { return packed_on; } } s_packed;
#define SROT_ICM_CONTROL
namespace traced {
#include "nav_timing.inc"
}
#undef SROT_ICM_CONTROL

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
    w.tick(Control, true, true);
    w.observe(400, 96000, 240, {}, {});
    w.observe(1600, 384000, 240, {UINT32_MAX,0,0}, {0,1,1});
    w.section(Attitude, 100);
    w.section(Attitude, 300);
    w.tick(Control, false);
    assert(w.loops[Sensor].count == 1 && w.loops[Control].count == 2);
    assert(w.loops[Control].overrun == 1 && !w.loops[Sensor].overrun);
    assert(std::isnan(w.refP99()));
    inertial::ReferenceCheck ref;
    ref.result = inertial::ReferenceCheck::Accepted;
    ref.ageUs = 7800;
    for (unsigned i=0; i<99; ++i) w.recordRef(ref,10000);
    ref.ageUs = 34000;
    w.recordRef(ref,55000);
    ref.result = inertial::ReferenceCheck::Old;
    ref.ageUs = 51000;
    w.recordRef(ref,72000);
    assert(w.refMaxUs == 34000 && w.refP99() == 8000 && w.refGapUs == 55000);
    assert(w.refCounts[inertial::ReferenceCheck::Old] == 1);
    w.recordTx(100, 30, true, false);
    w.recordTx(70, 40, false, false);
    w.recordTx(18, 21, false, true);
    w.recordTx(17, 30, true, false);
    assert(w.txLow == 17 && w.txNamed == 30 && w.txOther == 40);
    assert(w.txDrops == 2 && w.txHbDrops == 1);
    mav_stream::NamedBatch batch{};
    batch.begin(UINT32_MAX-19);
    for (int i=0; i<10; ++i) batch.add("ICM_N", i);
    int room = 0, delivered = 0;                  // how many more the link takes now
    auto drain = [&](uint32_t now) {
        batch.drain(now, [&] { return room > 0; }, [&](uint32_t stamp, const char* name, float v) {
            assert(stamp == UINT32_MAX-19 && !strcmp(name,"ICM_N") && v == delivered);
            ++delivered;
            --room;
        });
    };
    drain(0); assert(!delivered);
    room = 4; drain(10); assert(delivered == 4);
    room = 1; drain(20); assert(delivered == 5 && room == 0);
    room = 9; drain(380); assert(delivered == 5 && batch.dropped == 5);
    batch.begin(390); drain(400); assert(delivered == 5 && batch.dropped == 5);
    // Replaced before it could go: lost just the same.
    batch.add("ICM_N", 5); batch.add("ICM_N", 6); batch.begin(500); assert(batch.dropped == 7);
    w.lockWait(0, 9000, false);
    w.lockWait(36, 9000, false);
    w.lockWait(1, 2400, false);
    w.lockWait(1, 1900, true);
    w.lockWait(35, 3700, true);
    w.published(0);
    w.published(21345);
    w.published(3100);
    w.pressure(0,25);
    w.pressure(215,21);
    std::set<std::string> keys;
    for (unsigned i=0; i<Window::fieldCount; ++i) {
        char name[11]{};
        const float value = w.field(i, name);
        assert(strlen(name) && strlen(name) <= 10 && keys.insert(name).second);
        if (!strcmp(name,"BNO_MAXUS")) assert(value == 837422);
        if (!strcmp(name,"ICM_MAXUS")) assert(std::isnan(value));
        if (!strcmp(name,"CTL_OVR")) assert(value == 1);
        if (!strcmp(name,"CTL_SKIP")) assert(value == 1);
        if (!strcmp(name,"A_ATT_US")) assert(value == 200);
        if (!strcmp(name,"A_ALONE_US")) assert(value == 400);
        if (!strcmp(name,"A_OTHER_US")) assert(value == 1600);
        if (!strcmp(name,"A_CYCLES")) assert(value == 240000);
        if (!strcmp(name,"A_ICM_N")) assert(value == 1);
        if (!strcmp(name,"A_ATT_MAX")) assert(value == 300);
        if (!strcmp(name,"A_DEP_US")) assert(std::isnan(value));
        if (!strcmp(name,"L01_MISS")) assert(value == 1);
        if (!strcmp(name,"L01_US")) assert(value == 2400);
        if (!strcmp(name,"L35_US")) assert(value == 3700);
        if (!strcmp(name,"L35_MISS")) assert(value == 0);
        if (!strcmp(name,"PUB_N")) assert(value == 3);
        if (!strcmp(name,"BAR_PUB_N")) assert(value == 2);
        if (!strcmp(name,"BAR_GAP_MS")) assert(value == 215);
        if (!strcmp(name,"BAR_AGE_MS")) assert(value == 25);
        if (!strcmp(name,"PUB_GAPUS")) assert(value == 21345);
        if (!strcmp(name,"TX_LOW")) assert(value == 17);
        if (!strcmp(name,"TX_HB_DRP")) assert(value == 1);
    }
    assert(keys.count("BNO_P99US") && keys.count("BAR_CLR") && keys.count("ICM_MAXUS"));
    assert(keys.count("PIC_ID_OK") && keys.count("PIC_ID_CRC") && keys.count("PIC_TLM_N"));
    assert(keys.count("SNS_N") && keys.count("CTL_OVR") && keys.count("DSH_OVR"));
    snapshot = w;
    sendNavTiming(5000, 0);
    assert(!closed);
    link_quiet = false;
    sendNavTiming(5010, 500);
    assert(closed == 5010 && !sent);
    link_quiet = true;
    for (unsigned i=0; i<Window::fieldCount; ++i) {
        sendNavTiming(5020 + i*10, 500);
        assert(sent == i + 1);
    }
    sendNavTiming(7000, 500);
    assert(sent == Window::fieldCount);
    sendNavTiming(10010, 500);
    sendNavTiming(12510, 500);
    assert(closed == 10010 && sent == Window::fieldCount + 1);
    for (unsigned end : {5000u, 10000u, 15000u, 20000u, 25000u, 30000u}) {
        emitted.clear();
        sent = 0;
        for (unsigned i=0; i<Window::fieldCount; ++i)
            arati::sendNavTiming(end + 10*i, 500);
        const bool full = end == 30000;
        assert(sent == Window::fieldCount - (full ? 0 : 2*Window::lockSites));
        assert(emitted.count("CTL_N") && emitted.count("DSH_N") && emitted.count("NAV_WIN"));
        assert(emitted.count("PUB_GAPUS") && emitted.count("DSH_SKIP"));
        assert(emitted.count("L01_US") == full && emitted.count("L35_MISS") == full);
    }

    // Packed: every field of the window, in field() order, in packedParts messages.
    {
        snapshot = w;
        sent = 0;
        packed.clear();
        for (unsigned i = 0; i < 10; ++i) traced::sendNavTiming(40000 + 10*i, 500);
        assert(sent == 0 && packed.size() == Window::packedParts);
        char name[11];
        std::vector<std::string> names;
        for (unsigned k = 0; k < packed.size(); ++k) {
            const auto& m = packed[k];
            assert(m.id == Window::packedId && !strcmp(m.name, "NAV_TIMING"));
            assert(m.stamp == 40000ull * 1000u);
            assert(m.data[0] == Window::packedSchema && m.data[1] == k);
            for (unsigned j = 0; j < Window::packedFields; ++j) {
                const unsigned i = k*Window::packedFields + j;
                if (i >= Window::fieldCount) { assert(std::isnan(m.data[2+j])); continue; }
                const float v = w.field(i, name);
                assert((std::isnan(v) && std::isnan(m.data[2+j])) || v == m.data[2+j]);
                names.push_back(name);
                if (!strcmp(name, "BNO_MAXUS")) assert(m.data[2+j] == 837422);
            }
        }
        // The host decodes by position, from the committed list.
        std::string path = __FILE__;
        path = path.substr(0, path.rfind("/test/host/")) + "/docs/NAV_TIMING_FIELDS.txt";
        std::ifstream in(path);
        std::vector<std::string> listed;
        for (std::string line; std::getline(in, line);)
            if (!line.empty() && line[0] != '#') listed.push_back(line);
        if (listed != names) {
            fprintf(stderr, "docs/NAV_TIMING_FIELDS.txt is not the packed order; it should read:\n");
            for (const auto& n : names) fprintf(stderr, "%s\n", n.c_str());
            assert(false);
        }
        // A busy link sends nothing and loses nothing: the part waits.
        packed.clear();
        link_quiet = false;
        traced::sendNavTiming(45000, 500);
        assert(packed.empty());
        // A companion that takes packed names gets the packed window with the trace off too:
        // 163 more names do not fit in the name table.
        link_quiet = packed_on = true;
        g_params.ctrl_trace = 0;
        sent = 0;
        for (unsigned i = 0; i < 10; ++i) traced::sendNavTiming(60000 + 10*i, 500);
        assert(sent == 0 && packed.size() == Window::packedParts);
    }
}
