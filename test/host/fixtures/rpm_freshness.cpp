#include <cassert>
#include <cstdio>
#include <deque>
#include <vector>
#include <string>
#include "state_types.h"
#include "thruster_link_proto.h"

SystemState g_state;
static int64_t esp_timer_get_time() { return (int64_t)host_millis*1000; }
namespace thruster_link {
static uint32_t s_last_byte_ms=0, s_last_tlm_ms=0, s_crc_errs=0, s_pico_uptime=0;
static uint32_t s_pico_reset_seq = 0;
static uint8_t s_rx_idx=0;
static tl_identity_t s_identity{};
static uint32_t s_identity_stamp_ms = 0;
static tl_rpm_evidence_t s_rpm_evidence{};
static uint64_t s_rpm_evidence_stamp_us = 0;
static uint16_t s_rpm_evidence_epoch = 1;
static struct {
    std::deque<uint8_t> bytes;
    bool refill = false;
    int available() const { return static_cast<int>(bytes.size()); }
    int read() { const auto value=bytes.front(); bytes.pop_front(); return value; }
    size_t read(uint8_t* destination, size_t capacity) {
        const size_t count = min(capacity, bytes.size());
        for (size_t i = 0; i < count; ++i) { destination[i] = bytes.front(); bytes.pop_front(); }
        if (refill) for (size_t i = 0; i < count; ++i) bytes.push_back(0);
        return count;
    }
} s_uart;
#include "rpm_poll.inc"
#include "rpm_resync.inc"
}

static const uint32_t __pico_build_note[] = {4,20,3,0x00554E47,1,2,3,4,5};
namespace pico_sender {
static int s_mtx=0;
static void mutex_enter_blocking(int* depth) { assert((*depth)++==0); }
static void mutex_exit(int* depth) { assert(--(*depth)==0); }
static uint64_t time_us_64() { return (uint64_t)host_millis*1000; }
static constexpr uint32_t RPM_FEEDBACK_TIMEOUT_US=50000;
#include "pico_counters.inc"
#include "pico_shared.inc"
static struct {
    int room = 1; // SerialUART exposes writability as 0/1.
    std::vector<uint8_t> bytes;
    int availableForWrite() const { return room; }
    bool refuse_write = false;
    size_t write(const uint8_t* data, size_t size) {
        if (refuse_write) return 0;
        bytes.insert(bytes.end(), data, data+size);
        return size;
    }
} Serial1;
#include "pico_identity_send.inc"
#include "pico_evidence_send.inc"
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

enum class BidirDshotTelemetryType { VOLTAGE, TEMPERATURE, STATUS, ERPM, NO_PACKET };
static constexpr int GPIO_OVERRIDE_LOW=2, GPIO_OVERRIDE_NORMAL=0;
static int oe[14]{};
static bool pullUp[14]{}, pullDown[14]{};
static void gpio_set_oeover(int pin, int state) { oe[pin]=state; }
static void gpio_set_pulls(int pin, bool up, bool down) { pullUp[pin]=up; pullDown[pin]=down; }
static void gpio_pull_down(int pin) { gpio_set_pulls(pin,false,true); }
static bool sioInput[14]{}, latch[14]{}, inputEnabled[14]{};
static void gpio_set_input_enabled(int pin,bool enabled) { inputEnabled[pin]=enabled; }
static void gpio_init(int pin) { sioInput[pin]=inputEnabled[pin]=true; oe[pin]=GPIO_OVERRIDE_NORMAL; latch[pin]=false; }
static void gpio_put(int pin, bool high) { latch[pin]=high; }
static constexpr uint8_t DSHOT_PIN[]={6,7,8,9,10,11,12,13};
static constexpr int pio0=0, pio1=1;
static void pio_gpio_init(int pio,int pin) {
    assert(pio==(pin-6)/4);
    sioInput[pin]=false; inputEnabled[pin]=true; oe[pin]=GPIO_OVERRIDE_NORMAL;
}
#include "pico_pad.inc"
namespace driver_test {
constexpr int DSHOT_SPEED_KBAUD=600;
static unsigned touched;
static void attach(int pin, int pio) {
    assert(pio==(pin-6)/4);
    // pio_gpio_init clears OEOVER, then the constructor sets output direction.
    touched |= 1u<<(pin-6);
    oe[pin]=GPIO_OVERRIDE_NORMAL;
    sioInput[pin]=latch[pin]=false; inputEnabled[pin]=true;
}
struct BidirDShotX1 { BidirDShotX1(int pin,int,int pio) { attach(pin,pio); } };
struct DShotX4 { DShotX4(int pin,int width,int,int pio) {
    assert(width>0 && width<=4);
    for(int j=0;j<width;j++) attach(pin+j,pio);
} };
static BidirDShotX1* s_esc[8]{};
static DShotX4* s_esc4[2]{};
static bool s_bidir,s_pins_configured;
static int s_rpm_sample_us[8],s_rpm_interval_us[8],s_raw_stamp_us[8],s_direction_cmd[8];
static bool s_rpm_new[8],s_rpm_known[8],s_rpm_reversing[8];
static float s_integ[8],s_prev_lvl[8],s_filt_rpm[8];
#include "pico_drivers.inc"
static void checkBoot() {
#include "pico_driver_boot.inc"
    assert(touched==0 && "PIO drove a pad before the first frame mask");
    for (int pin=6;pin<=13;pin++) assert(!inputEnabled[pin] && "RP2350-E9 at boot");
    for (bool bidir : {true,false}) {
        for (unsigned mask : {0x7f,0xff,0x7f,0x1f,0x00}) {
            touched=0;
            initDrivers(bidir,mask);
            assert(touched==mask && s_driver_mask==mask);
            for (int i=0;i<8;i++) {
                if (mask & (1u<<i)) continue;
                const int pin=6+i;
                assert(sioInput[pin] && latch[pin] && oe[pin]==GPIO_OVERRIDE_LOW);
                assert(pullDown[pin] && !pullUp[pin]);
                assert(!inputEnabled[pin]);
            }
        }
    }
}
}
static void checkPadMask() {
    driver_test::checkBoot();
    for (bool bidir : {true,false}) {
        for (unsigned mask : {0xff,0x7f,0x1f,0x00,0xff}) {
            for (unsigned i=0; i<8; ++i) {
                const bool active=mask & (1u<<i);
                const int pin=6+i;
                selectDshotPad(pin,active,bidir);
                assert(oe[pin]==(active ? GPIO_OVERRIDE_NORMAL : GPIO_OVERRIDE_LOW));
                assert(sioInput[pin]==!active && (active || latch[pin]));
                assert(inputEnabled[pin]==active);
                assert(pullDown[pin]==!active && pullUp[pin]==(active && bidir));
            }
        }
    }
}
static void checkEdtOutput() {
    using namespace pico_sender;
    struct Esc {
        int commands=0, consecutive=0, longest=0, reads=0, sends=0;
        BidirDshotTelemetryType getTelemetryPacket(uint32_t *value) {
            ++reads;
            *value=28;
            return BidirDshotTelemetryType::TEMPERATURE;
        }
        void sendRaw11Bit(int v) {
            assert(v==13); // Never save settings or send another command.
            ++commands;
            if (++consecutive > longest) longest = consecutive;
        }
        void sendThrottle(int v) { assert(v==0); consecutive=0; ++sends; }
    };
    constexpr uint32_t PRESENT_TIMEOUT_MS=500, BEACON_CMD=2;
    auto rawToThrottle=[](int v) { return v; };
    for (int scenario=0; scenario<6; ++scenario) {
        EdtEnable edt_enable[8]{};
        Esc drivers[8]{}, *s_esc[8]{};
        int dr[8]{}, s_prev_dir[8]{}, rpm[8]{}, status[8]{};
        uint32_t s_last_tlm_ms[8]{};
        const uint8_t active_mask=0x7f;
        uint8_t flags=scenario==1 ? 0 : TL_FLAG_EDT;
        if (scenario==2) flags|=TL_FLAG_ARMED;
        bool link_ok=scenario!=3, estop=scenario==4, beeping=scenario==5;
        s_edt_window={};
        for (unsigned tick=0; tick<2200; ++tick) {
            const uint32_t now=10+tick/2;
            int rv[8]{};
            for (int i=0; i<8; ++i) {
                s_esc[i]=&drivers[i];
                s_last_tlm_ms[i]=now;
                const uint8_t changed=tick==0 ? 0xff : 0;
#include "edt_observe.inc"
#include "edt_send.inc"
            }
        }
        for (int i=0; i<8; ++i) {
            const int expected = !scenario && i<7 ? 10 : 0;
            assert(drivers[i].commands==expected);
            assert(drivers[i].longest==expected);
            assert(drivers[i].reads==(i<7 ? 2200 : 0));
            assert(drivers[i].sends+expected==drivers[i].reads);
        }
        assert(s_edt_window.temperature_valid==((link_ok && flags) ? 0x7f : 0));
        assert(!s_edt_window.voltage_valid && !s_edt_window.status_valid);
        (void)s_prev_dir; (void)rpm; (void)status;
    }
}

static void checkEscReplies() {
    checkPadMask();
    checkEdtOutput();
    puts("EDT: ten consecutive command 13 frames per active ESC, none on M8 or inhibited paths PASS");
    using namespace pico_sender;
    EdtEnable enable;
    for (unsigned i=1; i<1500; ++i) assert(!enable.next(i, false, true));
    assert(!enable.next(1500, true, true));
    assert(!enable.next(2499, true, true));
    assert(enable.next(2500, true, true));
    assert(!enable.next(2501, true, false)); // interruption aborts the partial burst
    assert(!enable.next(2502, true, true));
    for (int i=0; i<10; ++i) assert(enable.next(3502+i/2, true, true));
    assert(!enable.next(3507, true, true));
    assert(!enable.next(3508, true, false));
    assert(!enable.next(6500, true, true));
    assert(!enable.next(6600, false, true));
    assert(!enable.next(6700, true, true));
    assert(enable.next(7700, true, true));

    host_millis = 10000;
    Serial1.bytes.clear();
    for (int i=0; i<8; ++i) { s_tc_erpm[i] = 65500; s_tc_none[i] = 0; }
    captureEscStats(9000, false);
    captureEscStats(9010, true);
    captureEscStats(10009, true);
    assert(!s_sh.esc_stats.window_ms);
    for (int i=0; i<8; ++i) {
        s_tc_erpm[i] += i*100;
        s_tc_edt[i] += i*10;
        s_tc_crc[i] += i;
        s_tc_none[i] += 2000-i*111;
    }
    s_edt_window.status_valid = 2; // zero is a valid enable acknowledgement
    s_edt_window.temperature_valid = 2;
    s_edt_window.temperature_c[1] = 31;
    captureEscStats(10010, true);
    assert(!s_edt_window.temperature_valid);
    auto edt = s_sh.edt;
    auto pending = s_sh.esc_stats;
    assert(pending.window_ms==1000 && pending.counts[0].none==2000);
    assert(pending.counts[7].erpm==700 && pending.counts[7].edt==70);
    assert(pending.counts[7].crc_error==7 && pending.counts[7].none==1223);
    Serial1.room=0;
    sendEscStats(10010, pending);
    assert(Serial1.bytes.empty() && pending.window_ms);
    Serial1.room=1;
    sendEscStats(10011, pending);
    assert(!pending.window_ms && Serial1.bytes.size()==sizeof(tl_esc_stats_t));
    pending=s_sh.esc_stats;
    sendEscStats(10010+TL_ESC_SEND_MS, pending);
    assert(!pending.window_ms && Serial1.bytes.size()==sizeof(tl_esc_stats_t));
    auto stale = edt;
    sendEdt(10060, stale);
    assert(!stale.temperature_valid && Serial1.bytes.size()==sizeof(tl_esc_stats_t));
    sendEdt(10012, edt);
    assert(!edt.temperature_valid && Serial1.bytes.size()==sizeof(tl_esc_stats_t)+sizeof(tl_edt_t));
    captureEscStats(10012, false);
    captureEscStats(15000, true);
    assert(!s_sh.esc_stats.window_ms);

    tl_tlm_t tlm{};
    tlm.uptime_ms=10011;
    int16_t rpm[8]{};
    uint8_t status[8]{}, fault=0;
    auto poll=[&]() { return thruster_link::poll(rpm,status,fault); };
    receive(tlm);
    assert(poll());
    for (auto byte : Serial1.bytes) {
        thruster_link::s_uart.bytes.push_back(byte);
        assert(!poll());
    }
    publish(false,rpm,status,fault);
    const auto& thr=g_state.thrusters;
    const auto accepted=thr.esc_stats_stamp_ms;
    assert(accepted==10000 && thr.esc_stats.counts[0].none==2000);
    assert(thr.esc_stats.counts[1].erpm==100 && thr.esc_stats.counts[1].crc_error==1);
    assert(thr.edt.temperature_valid==2 && thr.edt.temperature_c[1]==31);
    assert(thr.edt.status_valid==2 && !thr.edt.status[1] && !thr.edt.voltage_valid);
    auto inject=[&](tl_edt_t packet, bool corrupt) {
        packet.crc = tl_edt_crc(&packet) ^ (corrupt ? 1 : 0);
        auto b = reinterpret_cast<const uint8_t*>(&packet);
        thruster_link::s_uart.bytes.insert(thruster_link::s_uart.bytes.end(),b,b+sizeof(packet));
        assert(!poll());
        publish(false,rpm,status,fault);
    };
    auto duplicate=thr.edt;
    duplicate.temperature_c[1]=99;
    inject(duplicate,false);
    assert(thr.edt.temperature_c[1]==31);
    const auto original=thr.esc_stats;
    auto push=[&](tl_esc_stats_t packet, bool corrupt=false) {
        packet.crc=tl_esc_stats_crc(&packet) ^ (corrupt ? 1 : 0);
        const auto* bytes=reinterpret_cast<const uint8_t*>(&packet);
        for (size_t i=0;i<sizeof(packet);++i) thruster_link::s_uart.bytes.push_back(bytes[i]);
        assert(!poll());
        publish(false,rpm,status,fault);
    };
    host_millis+=20;
    push(original); // replay
    assert(thr.esc_stats_stamp_ms==accepted);
    auto bad=original;
    bad.uptime_ms++;
    push(bad,true);
    ++bad.schema;
    push(bad);
    bad=original; ++bad.uptime_ms; ++bad.counts[1].edt;
    push(bad);
    bad=original; ++bad.uptime_ms; bad.window_ms=0;
    push(bad);
    bad=original; bad.uptime_ms+=200;
    push(bad);
    assert(thr.esc_stats_stamp_ms==accepted);
    assert(thruster_link::s_last_tlm_ms==accepted); // diagnostics cannot keep the link alive
    host_millis=accepted+PICO_LINK_TIMEOUT_MS;
    push(original);
    assert(!thr.esc_stats_stamp_ms && !thruster_link::linkOk());
    receive(tlm); assert(poll());
    push(original);
    assert(thr.esc_stats_stamp_ms==host_millis && !thr.edt.schema);
    duplicate.uptime_ms=thr.esc_stats.uptime_ms-1;
    inject(duplicate,false);
    assert(!thr.edt.schema);
    ++duplicate.uptime_ms;
    inject(duplicate,true);
    assert(!thr.edt.schema);
    inject(duplicate,false);
    assert(thr.edt.temperature_c[1]==99);
    tlm.uptime_ms=5; receive(tlm); assert(poll());
    publish(true,rpm,status,fault);
    assert(!thr.esc_stats_stamp_ms && !thr.esc_present);
    puts("ESC replies: eight pins, rollover, silence, UART pressure, CRC, replay, link loss and reboot PASS");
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
    assert(g_state.thrusters.rpm_magnitude_ms[0]==100);
    assert(g_state.thrusters.rpm_magnitude[0]==1000);
    host_millis=120;
    receive(held);
    assert(thruster_link::poll(rpm,st,fault));
    assert(!(st[0]&TL_ST_RPM_VALID) && !(st[1]&TL_ST_RPM_VALID));
    publish(true,rpm,st,fault);
    assert(g_state.thrusters.rpm_stamp_ms[0]==100 && g_state.thrusters.rpm_stamp_ms[1]==100);
    // EDT can keep presence alive, but cannot turn an absent sample into zero.
    auto placeholder = held;
    placeholder.rpm[0] = 0;
    receive(placeholder);
    assert(thruster_link::poll(rpm,st,fault));
    publish(true,rpm,st,fault);
    assert(g_state.thrusters.rpm_magnitude[0]==1000 && g_state.thrusters.rpm_magnitude_ms[0]==100);
    placeholder.status[0] = TL_ST_PRESENT | TL_ST_RPM_VALID;
    receive(placeholder);
    assert(thruster_link::poll(rpm,st,fault));
    publish(true,rpm,st,fault);
    assert(g_state.thrusters.rpm_magnitude[0]==0 && g_state.thrusters.rpm_magnitude_ms[0]==120);
    assert(!g_state.thrusters.rpm_stamp_ms[0]); // direction unknown
    placeholder.status[0] = 0;
    receive(first); receive(placeholder);
    assert(thruster_link::poll(rpm,st,fault) && !(st[0]&TL_ST_RPM_VALID));
    publish(true,rpm,st,fault);
    assert(!g_state.thrusters.rpm_magnitude_ms[0]);
    placeholder.status[0] = TL_ST_PRESENT;
    receive(first); receive(placeholder);
    assert(thruster_link::poll(rpm,st,fault) && !(st[0]&TL_ST_RPM_VALID));
    receive(first,true);
    assert(!thruster_link::poll(rpm,st,fault) && thruster_link::s_crc_errs==1);
    assert(!thruster_link::poll(rpm,st,fault));
    host_millis = 1000;
    receive(held);
    assert(thruster_link::poll(rpm,st,fault));
    pico_sender::Serial1.room = 0;
    pico_sender::sendBuildIdentity(host_millis);
    assert(pico_sender::Serial1.bytes.empty());
    pico_sender::Serial1.room = 1;
    pico_sender::Serial1.refuse_write = true;
    pico_sender::sendBuildIdentity(host_millis);
    assert(pico_sender::Serial1.bytes.empty());
    pico_sender::Serial1.refuse_write = false;
    pico_sender::sendBuildIdentity(host_millis);
    assert(pico_sender::Serial1.bytes.size() == sizeof(tl_identity_t));
    const auto wire = pico_sender::Serial1.bytes;
    pico_sender::Serial1.bytes.clear();
    pico_sender::sendBuildIdentity(host_millis+199, true);
    assert(pico_sender::Serial1.bytes.empty());
    pico_sender::sendBuildIdentity(host_millis+200, true);
    assert(pico_sender::Serial1.bytes.size() == sizeof(tl_identity_t));
    pico_sender::Serial1.bytes.clear();
    pico_sender::sendBuildIdentity(host_millis+400, false);
    assert(pico_sender::Serial1.bytes.empty());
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
    // The MAV task's cycle timestamp can precede the output task's fresh snapshot.
    sendPicoBuildIdentity(host_millis - 1);
    assert(named.size() == 12 && named[0].value == 1);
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
    // Truncation must not discard an immediately following valid identity.
    const auto errors_before = thruster_link::s_crc_errs;
    receive(held);
    assert(thruster_link::s_uart.bytes.back() != TL_MAGIC_TLM_0);
    thruster_link::s_uart.bytes.pop_back();
    for (uint8_t byte : wire) thruster_link::s_uart.bytes.push_back(byte);
    assert(!thruster_link::poll(rpm,st,fault));
    assert(thruster_link::s_crc_errs == errors_before + 1);
    assert(thruster_link::buildIdentity(identity,stamp));
    held.uptime_ms = 1;
    receive(held); assert(thruster_link::poll(rpm,st,fault));
    assert(!thruster_link::buildIdentity(identity,stamp));
    assert(!thruster_link::continuousIdentity()); // uptime regression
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
    for (unsigned i=0; i<30; ++i) {
        host_millis += 100;
        held.uptime_ms += 100;
        receive(held); assert(thruster_link::poll(rpm,st,fault));
    }
    assert(!thruster_link::buildIdentity(identity,stamp)); // pre-arm still requires a recent report
    assert(thruster_link::continuousIdentity()); // live session, uninterrupted primary telemetry
    receive_identity(99);
    assert(!thruster_link::continuousIdentity());
    // A false long packet with a complete valid identity inside it.
    thruster_link::s_uart.bytes.push_back(TL_MAGIC_TLM_0);
    thruster_link::s_uart.bytes.push_back(TL_MAGIC_RPM_1);
    receive_identity(TL_ID_SCHEMA);
    assert(!thruster_link::continuousIdentity());
    for (unsigned i=0; i<sizeof(tl_rpm_evidence_t); ++i) thruster_link::s_uart.bytes.push_back(0);
    assert(!thruster_link::poll(rpm,st,fault));
    assert(thruster_link::continuousIdentity());
    host_millis += PICO_LINK_TIMEOUT_MS;
    held.uptime_ms += PICO_LINK_TIMEOUT_MS;
    assert(!thruster_link::continuousIdentity());
    receive(held); assert(thruster_link::poll(rpm,st,fault));
    assert(!thruster_link::buildIdentity(identity,stamp));
    assert(!thruster_link::continuousIdentity()); // link returned, no new identity yet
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
    host_millis = 50000;
    held.uptime_ms = host_millis;
    receive(held); assert(thruster_link::poll(rpm,st,fault));
    // The active mask can change after the previous core-0 publication.
    // A fresh, CRC-valid inactive reply must never reach the evidence wire.
    pico_sender::s_sh.active_mask = 0x7f;
    pico_sender::s_sh.raw_magnitude[7] = 5200;
    pico_sender::s_sh.raw_sequence[7] = 123;
    pico_sender::s_sh.raw_stamp_us[7] = (uint64_t)host_millis*1000 - 500;
    pico_sender::s_sh.direction[7] = 1;
    pico_sender::s_sh.status[7] = TL_ST_DIR_TRACKED | TL_ST_DIR_KNOWN | TL_ST_PRESENT;
    pico_sender::s_sh.raw_magnitude[0] = 1200;
    pico_sender::s_sh.raw_sequence[0] = 65535;
    pico_sender::s_sh.raw_stamp_us[0] = (uint64_t)host_millis*1000 - 1000;
    pico_sender::s_sh.direction[0] = -1;
    pico_sender::s_sh.status[0] = TL_ST_DIR_TRACKED | TL_ST_DIR_KNOWN;
    pico_sender::Serial1.bytes.clear();
    pico_sender::Serial1.room = 0;
    pico_sender::sendRpmEvidence(host_millis);
    assert(pico_sender::Serial1.bytes.empty());
    pico_sender::Serial1.room = 1;
    pico_sender::Serial1.refuse_write = true;
    pico_sender::sendRpmEvidence(host_millis);
    assert(pico_sender::Serial1.bytes.empty());
    pico_sender::Serial1.refuse_write = false;
    pico_sender::sendRpmEvidence(host_millis);
    assert(pico_sender::Serial1.bytes.size() == sizeof(tl_rpm_evidence_t));
    tl_rpm_evidence_t evidence;
    memcpy(&evidence,pico_sender::Serial1.bytes.data(),sizeof(evidence));
    assert(evidence.sample[0].magnitude == 1200 && evidence.sample[0].sequence == 65535);
    assert(evidence.sample[0].age_us == 1000 && evidence.sample[0].direction == -1);
    assert(evidence.sample[1].age_us == UINT32_MAX && !(evidence.sample[1].flags & TL_ST_RPM_VALID));
    const auto& masked = evidence.sample[7];
    assert(!masked.flags && !masked.magnitude && !masked.direction && !masked.sequence);
    assert(masked.age_us == UINT32_MAX);
    const auto original = evidence;
    auto push_evidence = [&](tl_rpm_evidence_t frame, bool corrupt=false) {
        frame.crc = tl_rpm_evidence_crc(&frame);
        if (corrupt) frame.crc ^= 1;
        const auto* bytes = reinterpret_cast<const uint8_t*>(&frame);
        for (size_t i=0;i<sizeof(frame);++i) thruster_link::s_uart.bytes.push_back(bytes[i]);
        assert(!thruster_link::poll(rpm,st,fault)); // metadata cannot refresh RPM-link liveness
    };
    const auto wire_evidence = pico_sender::Serial1.bytes;
    for (size_t i=0;i<wire_evidence.size()/2;++i) thruster_link::s_uart.bytes.push_back(wire_evidence[i]);
    assert(!thruster_link::poll(rpm,st,fault));
    uint64_t receipt=0;
    uint16_t epoch=0;
    assert(!thruster_link::rpmEvidence(evidence,receipt,epoch));
    for (size_t i=wire_evidence.size()/2;i<wire_evidence.size();++i) thruster_link::s_uart.bytes.push_back(wire_evidence[i]);
    assert(!thruster_link::poll(rpm,st,fault));
    assert(thruster_link::rpmEvidence(evidence,receipt,epoch) && receipt == (uint64_t)host_millis*1000);
    const auto original_receipt = receipt;
    const auto original_epoch = epoch;
    host_millis += 10;
    push_evidence(original);
    assert(thruster_link::rpmEvidence(evidence,receipt,epoch) && receipt == original_receipt);
    host_millis += 10;
    pico_sender::Serial1.bytes.clear();
    pico_sender::sendRpmEvidence(host_millis);
    tl_rpm_evidence_t next;
    memcpy(&next,pico_sender::Serial1.bytes.data(),sizeof(next));
    assert(next.sample[0].sequence == 65535 && next.sample[0].age_us == 21000);
    assert(next.boot_us-next.sample[0].age_us == original.boot_us-original.sample[0].age_us);
    push_evidence(next);
    assert(thruster_link::rpmEvidence(evidence,receipt,epoch) && receipt > original_receipt);
    const auto latest_receipt = receipt;
    push_evidence(original); // reordered earlier metadata cannot replace newer evidence
    push_evidence(next,true);
    assert(thruster_link::rpmEvidence(evidence,receipt,epoch) && receipt == latest_receipt);
    auto malformed_evidence = next;
    malformed_evidence.boot_us += 1000; malformed_evidence.sample[0].direction = 2;
    push_evidence(malformed_evidence);
    assert(thruster_link::rpmEvidence(evidence,receipt,epoch) && receipt == latest_receipt);
    host_millis += PICO_LINK_TIMEOUT_MS;
    assert(!thruster_link::rpmEvidence(evidence,receipt,epoch) && epoch != original_epoch);
    held.uptime_ms = 1;
    receive(held); assert(thruster_link::poll(rpm,st,fault));
    next.boot_us = 1000; next.sample[0].age_us = 500; next.sample[0].sequence = 0;
    push_evidence(next);
    assert(thruster_link::rpmEvidence(evidence,receipt,epoch) && evidence.sample[0].sequence == 0);
    next.schema = 99; next.boot_us += 1000;
    push_evidence(next);
    assert(!thruster_link::rpmEvidence(evidence,receipt,epoch));
    held.uptime_ms = 100;
    receive(held); assert(thruster_link::poll(rpm, st, fault));
    const uint32_t reset_before = thruster_link::s_pico_reset_seq;
    held.uptime_ms = 99; // a reboot within the first second is still a reboot
    receive(held); assert(thruster_link::poll(rpm, st, fault));
    assert(thruster_link::s_pico_reset_seq == reset_before + 1);
    thruster_link::s_pico_uptime = UINT32_MAX - 10;
    held.uptime_ms = 10;
    receive(held); assert(thruster_link::poll(rpm, st, fault));
    assert(thruster_link::s_pico_reset_seq == reset_before + 1);
    // Large bursts retain partial frame parsing across bounded receive batches.
    thruster_link::s_uart.bytes.clear();
    for (unsigned i = 0; i < 100; ++i) receive(held);
    const size_t queued = thruster_link::s_uart.bytes.size();
    assert(thruster_link::poll(rpm, st, fault));
    assert(queued - thruster_link::s_uart.bytes.size() == 256);
    while (!thruster_link::s_uart.bytes.empty()) thruster_link::poll(rpm, st, fault);
    assert(thruster_link::s_rx_idx == 0);
    thruster_link::s_uart.bytes.resize(1024);
    thruster_link::s_uart.refill = true;
    thruster_link::resyncRx();
    assert(thruster_link::s_uart.bytes.size() == 1024);
    assert(thruster_link::s_rx_idx == 0);
    thruster_link::s_uart.refill = false;
    thruster_link::resyncRx();
    assert(thruster_link::s_uart.bytes.empty());
    checkEscReplies();
    puts("RPM freshness: burst updates, held data, direction gates, CRC refusal, early reboot and uptime rollover PASS");
}
