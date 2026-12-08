#include <cassert>
#include <cstdio>
#include <deque>
#include "state_types.h"
#include "thruster_link_proto.h"

SystemState g_state;
namespace thruster_link {
static uint32_t s_last_byte_ms=0, s_last_tlm_ms=0, s_crc_errs=0, s_pico_uptime=0;
static uint8_t s_rx_idx=0;
static struct {
    std::deque<uint8_t> bytes;
    int available() const { return static_cast<int>(bytes.size()); }
    int read() { const auto value=bytes.front(); bytes.pop_front(); return value; }
} s_uart;
#include "rpm_poll.inc"
}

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

int main() {
    tl_tlm_t first{}, second{}, held{};
    first.rpm[0]=1000; first.status[0]=TL_ST_PRESENT|TL_ST_RPM_VALID;
    second=first; second.status[0]=TL_ST_PRESENT;
    second.rpm[1]=2000; second.status[1]=TL_ST_PRESENT|TL_ST_RPM_VALID;
    held=second; held.status[1]=TL_ST_PRESENT|TL_ST_WARNING;
    held.fault_mask=4;
    receive(first); receive(second); receive(held);
    int16_t rpm[NUM_THRUSTERS]{};
    uint8_t st[NUM_THRUSTERS]{}, fault=0;
    host_millis=100;
    assert(thruster_link::poll(rpm,st,fault));
    assert(rpm[0]==1000 && rpm[1]==2000 && fault==4);
    assert(st[0]==(TL_ST_PRESENT|TL_ST_RPM_VALID));
    assert(st[1]==(TL_ST_PRESENT|TL_ST_RPM_VALID|TL_ST_WARNING));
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
    puts("RPM freshness: burst updates retained, held data cannot refresh stamps, CRC failures rejected PASS");
}
