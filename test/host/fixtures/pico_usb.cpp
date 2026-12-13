#include "Arduino.h"
#include "thruster_link_proto.h"

struct UsbBoundary {
    int room = 0;
    size_t short_write = 1024;
    unsigned calls = 0;
    std::string bytes;
    int availableForWrite() { return room; }
    size_t write(const uint8_t* data, size_t length) {
        assert(length <= static_cast<size_t>(room));
        const size_t sent = min(length, short_write);
        bytes.append(reinterpret_cast<const char*>(data), sent);
        room -= sent;
        ++calls;
        return sent;
    }
} pico_usb;

#define Serial pico_usb
#include "pico_counters.inc"
static uint32_t s_config_rejected = UINT32_MAX;
static void tick(uint32_t now) {
    bool link_ok = true, armed = false, s_bidir = true, rpm_mode = false;
    int g_rpm_loop = 1;
    int16_t cmd[TL_NUM_THRUSTERS], rv[TL_NUM_THRUSTERS], rpm[TL_NUM_THRUSTERS];
    uint8_t status[TL_NUM_THRUSTERS];
    for (int i = 0; i < TL_NUM_THRUSTERS; ++i) {
        cmd[i] = rv[i] = rpm[i] = -32768;
        status[i] = TL_ST_PRESENT;
    }
#include "pico_usb.inc"
}

int main() {
    for (int i = 0; i < TL_NUM_THRUSTERS; ++i)
        s_tc_erpm[i] = s_tc_edt[i] = s_tc_crc[i] = s_tc_none[i] = 65535;
    tick(500);
    // USB must not consume the counters exported independently over UART.
    assert(s_tc_erpm[0] == 65535 && s_tc_edt[1] == 65535);
    assert(s_tc_crc[2] == 65535 && s_tc_none[3] == 65535);
    for (int i = 0; i < 2000; ++i) tick(501 + i);
    assert(pico_usb.calls == 0 && pico_usb.bytes.empty());

    pico_usb.short_write = 3;
    for (int i = 0; i < 400 && pico_usb.bytes.find('\n') == std::string::npos; ++i) {
        pico_usb.room = 7;
        tick(2500);
    }
    assert(pico_usb.bytes.find("link=1 armed=0 bidir=1") == 0);
    assert(pico_usb.bytes.find("cfg_bad=4294967295") != std::string::npos);
    assert(pico_usb.bytes.find("M8[cmd=-32768 out=-32768 rpm=-32768 pres=1 e=65535") != std::string::npos);
    assert(pico_usb.bytes.back() == '\n');
    const auto completed = pico_usb.bytes;
    pico_usb.room = 0;
    tick(2501);
    assert(pico_usb.bytes == completed);
    puts("Pico USB: no writes into a full FIFO, bounded chunks, short-write retry and intact diagnostics PASS");
}
