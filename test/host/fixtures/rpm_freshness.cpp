#include <cassert>
#include <cstdio>
#include <deque>
#include <vector>
#include <string>
#include "state_types.h"
#include "thruster_link_proto.h"

SystemState g_state;
namespace thruster_link {
static uint32_t s_last_byte_ms=0, s_last_tlm_ms=0, s_crc_errs=0, s_pico_uptime=0;
static uint8_t s_rx_idx=0;
static tl_identity_t s_identity{};
static uint32_t s_identity_stamp_ms = 0;
static struct {
    std::deque<uint8_t> bytes;
    int available() const { return static_cast<int>(bytes.size()); }
    int read() { const auto value=bytes.front(); bytes.pop_front(); return value; }
} s_uart;
#include "rpm_poll.inc"
}

static const uint32_t __pico_build_note[] = {4,20,3,0x00554E47,1,2,3,4,5};
namespace pico_sender {
static struct {
    int room = 1024;
    std::vector<uint8_t> bytes;
    int availableForWrite() const { return room; }
    void write(const uint8_t* data, size_t size) { bytes.insert(bytes.end(), data, data+size); }
} Serial1;
#include "pico_identity_send.inc"
}
struct Named { uint32_t stamp; std::string name; float value; };
static std::vector<Named> named;
static void sendNamed(uint32_t stamp, const char* name, float value) { named.push_back({stamp,name,value}); }
#include "pico_identity_publish.inc"

static void receive(tl_tlm_t packet, bool corrupt=false) {
    packet.magic0=TL_MAGIC_TLM_0; packet.magic1=TL_MAGIC_TLM_1;
    packet.crc=tl_tlm_crc(&packet);
    if (corrupt) packet.crc ^= 1;
    const auto* bytes=reinterpret_cast<const uint8_t*>(&packet);
    for (size_t i=0;i<sizeof(packet);++i) thruster_link::s_uart.bytes.push_back(bytes[i]);
}

static void publish(bool fresh, const int16_t rpm[NUM_THRUSTERS],
                    const uint8_t st[NUM_THRUSTERS], uint8_t fault) {
#include "rpm_publish.inc"
}
static uint8_t learning_mask(uint32_t nowt) {
    uint8_t present = 0;
    int16_t rpm_now[NUM_THRUSTERS]{};
#include "rpm_learning_mask.inc"
    return present;
}

int main() {
    g_state.initMutexes();
    tl_tlm_t first{}, second{}, held{};
    const uint8_t direction=TL_ST_DIR_KNOWN|TL_ST_DIR_TRACKED;
    first.rpm[0]=1000; first.status[0]=TL_ST_PRESENT|TL_ST_RPM_VALID|direction;
    second=first; second.status[0]=TL_ST_PRESENT|direction;
    second.rpm[1]=2000; second.status[1]=TL_ST_PRESENT|TL_ST_RPM_VALID|direction;
    held=second; held.status[1]=TL_ST_PRESENT|TL_ST_WARNING|direction;
    held.fault_mask=4;
    receive(first); receive(second); receive(held);
    int16_t rpm[NUM_THRUSTERS]{};
    uint8_t st[NUM_THRUSTERS]{}, fault=0;
    host_millis=100;
    assert(thruster_link::poll(rpm,st,fault));
    assert(rpm[0]==1000 && rpm[1]==2000 && fault==4);
    assert(st[0]==(TL_ST_PRESENT|TL_ST_RPM_VALID|direction));
    assert(st[1]==(TL_ST_PRESENT|TL_ST_RPM_VALID|TL_ST_WARNING|direction));
    publish(true,rpm,st,fault);
    assert(g_state.thrusters.rpm_stamp_ms[0]==100 && g_state.thrusters.rpm_stamp_ms[1]==100);
    assert(g_state.thrusters.rpm_stamp_ms[2]==0);
    host_millis=120;
    receive(held);
    assert(thruster_link::poll(rpm,st,fault));
    assert(!(st[0]&TL_ST_RPM_VALID) && !(st[1]&TL_ST_RPM_VALID));
    publish(true,rpm,st,fault);
    assert(g_state.thrusters.rpm_stamp_ms[0]==100 && g_state.thrusters.rpm_stamp_ms[1]==100);
    receive(first,true);
    assert(!thruster_link::poll(rpm,st,fault) && thruster_link::s_crc_errs==1);
    assert(!thruster_link::poll(rpm,st,fault));
    host_millis = 1000;
    receive(held);
    assert(thruster_link::poll(rpm,st,fault));
    pico_sender::Serial1.room = 0;
    pico_sender::sendBuildIdentity(host_millis);
    assert(pico_sender::Serial1.bytes.empty());
    pico_sender::Serial1.room = 1024;
    pico_sender::sendBuildIdentity(host_millis);
    assert(pico_sender::Serial1.bytes.size() == sizeof(tl_identity_t));
    const auto wire = pico_sender::Serial1.bytes;
    // A partial identity cannot establish freshness or change RPM reception.
    for (size_t i=0; i<wire.size()/2; ++i) thruster_link::s_uart.bytes.push_back(wire[i]);
    assert(!thruster_link::poll(rpm,st,fault));
    tl_identity_t identity{};
    uint32_t stamp = 0;
    assert(!thruster_link::buildIdentity(identity,stamp));
    for (size_t i=wire.size()/2; i<wire.size(); ++i) thruster_link::s_uart.bytes.push_back(wire[i]);
    assert(!thruster_link::poll(rpm,st,fault));
    assert(thruster_link::buildIdentity(identity,stamp) && stamp == 1000);
    assert(identity.schema == TL_ID_SCHEMA && identity.protocol_rev == TL_PROTOCOL_REV);
    assert(!memcmp(identity.build_id, __pico_build_note+4, 16));
    publish(true,rpm,st,fault);
    g_state.thrusters.link_ok = true;
    sendPicoBuildIdentity(host_millis);
    assert(named.size() == 12 && named[0].name == "PIC_SCHEMA" && named[0].value == 1);
    for (const auto& item : named) assert(item.stamp == 1000);
    assert(named[4].name == "PIC_B0" && named[4].value == 1);
    named.clear();
    g_state.mtx_thrusters->fail_next = 1;
    sendPicoBuildIdentity(host_millis);
    assert(named.size() == 1 && named[0].value == 0);
    named.clear();
    host_millis += PICO_LINK_TIMEOUT_MS;
    assert(!thruster_link::buildIdentity(identity,stamp) && stamp == 0);
    sendPicoBuildIdentity(host_millis);
    assert(named.size() == 1 && named[0].value == 0);
    // Old identity must remain unknown after a disconnect followed by legacy telemetry.
    assert(!thruster_link::poll(rpm,st,fault));
    held.uptime_ms = 1000;
    receive(held); assert(thruster_link::poll(rpm,st,fault));
    assert(!thruster_link::buildIdentity(identity,stamp));
    for (uint8_t byte : wire) thruster_link::s_uart.bytes.push_back(byte);
    assert(!thruster_link::poll(rpm,st,fault));
    assert(thruster_link::buildIdentity(identity,stamp));
    held.uptime_ms = 1;
    receive(held); assert(thruster_link::poll(rpm,st,fault));
    assert(!thruster_link::buildIdentity(identity,stamp));
    // CRC failure and unknown identity schemas cannot establish an ID.
    auto invalid = wire;
    invalid.back() ^= 1;
    for (uint8_t byte : invalid) thruster_link::s_uart.bytes.push_back(byte);
    assert(!thruster_link::poll(rpm,st,fault));
    assert(!thruster_link::buildIdentity(identity,stamp));
    auto receive_identity = [&](uint8_t schema) {
        tl_identity_t packet;
        memcpy(&packet, wire.data(), sizeof(packet));
        packet.schema = schema;
        packet.uptime_ms = held.uptime_ms;
        packet.crc = tl_identity_crc(&packet);
        const auto* bytes = reinterpret_cast<const uint8_t*>(&packet);
        for (size_t i=0; i<sizeof(packet); ++i) thruster_link::s_uart.bytes.push_back(bytes[i]);
        assert(!thruster_link::poll(rpm,st,fault));
    };
    receive_identity(99);
    assert(!thruster_link::buildIdentity(identity,stamp));
    receive_identity(TL_ID_SCHEMA);
    assert(thruster_link::buildIdentity(identity,stamp));
    host_millis += TL_ID_TIMEOUT_MS;
    held.uptime_ms += TL_ID_TIMEOUT_MS;
    receive(held); assert(thruster_link::poll(rpm,st,fault));
    assert(!thruster_link::buildIdentity(identity,stamp));
    host_millis = held.uptime_ms = UINT32_MAX - 100;
    receive(held); assert(thruster_link::poll(rpm,st,fault));
    receive_identity(TL_ID_SCHEMA);
    assert(thruster_link::buildIdentity(identity,stamp));
    host_millis += 110; held.uptime_ms += 110;
    receive(held); assert(thruster_link::poll(rpm,st,fault));
    assert(thruster_link::buildIdentity(identity,stamp));
    held.status[0] &= ~TL_ST_DIR_KNOWN;
    receive(held); assert(thruster_link::poll(rpm,st,fault));
    publish(true,rpm,st,fault);
    assert(g_state.thrusters.rpm_stamp_ms[0] == 0);
    g_state.thrusters.esc_present = 3;
    g_state.thrusters.esc_status[0] = TL_ST_DIR_TRACKED | TL_ST_DIR_KNOWN;
    g_state.thrusters.esc_status[1] = TL_ST_PRESENT;
    g_state.thrusters.rpm_stamp_ms[0] = g_state.thrusters.rpm_stamp_ms[1] = host_millis;
    assert(learning_mask(host_millis) == 1);
    assert(learning_mask(host_millis + 50) == 0);
    g_state.thrusters.esc_status[0] = TL_ST_DIR_KNOWN;
    assert(learning_mask(host_millis) == 0);
    puts("RPM freshness: burst updates, held data, unknown-direction learning gates and CRC rejection PASS");
}
