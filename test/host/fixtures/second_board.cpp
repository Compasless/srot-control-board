#include <cassert>
#include <cstdio>
#include "second_board/main.cpp"
static bool powered() { return host_pin[SWITCH_PIN] == (SECOND_KILL_ACTIVE_LOW ? LOW : HIGH); }
static void tick() { host_millis+=250; loop(); }
static void good(int angle) { Wire.tx_error=0; Wire.requested=2; Wire.available_bytes=2; Wire.angle=angle; tick(); }
int main(int argc,char**) {
    for (int* error : {&host_wifi_channel_error, &host_wifi_ps_error,
                      &host_esp_init_error, &host_esp_callback_error, &host_esp_peer_error}) {
        *error = 1;
        assert(!espnowBegin());
        *error = 0;
    }
    assert(host_esp_deinit_count == 2);
    host_wifi_mode_ok = false;
    assert(!espnowBegin());
    host_wifi_mode_ok = true;
    if (argc>1) {
        Wire.requested=0; Wire.available_bytes=0; setup();
        assert(!powered()); good(1024); assert(!powered());
        assert(host_esp_packet[1]==2);
        good(0); assert(!powered()); good(1024); assert(powered());
    } else {
        setup(); assert(powered());
    }
    WiFi.finishStationStart();
    assert(!WiFi.sleep && host_wifi_effective_sleep == WIFI_PS_NONE);
    for (int fault=0;fault<4;++fault) {
        if (fault==0) Wire.tx_error=2;              // address/write failure
        if (fault==1) Wire.requested=1;             // short request
        if (fault==2) Wire.available_bytes=1;       // short buffer
        if (fault==3) Wire.angle=0xF123;            // impossible 12-bit register
        tick(); assert(!powered()); assert(host_esp_packet[1]==2);
        assert(host_esp_packet[1]!=0);              // shipped legacy receiver semantics
        good(1024); assert(!powered()); assert(host_esp_packet[1]==2);
        good(on_angle_raw2); assert(!powered()); assert(host_esp_packet[1]==2);
        good(0); assert(!powered()); assert(host_esp_packet[1]==1);
        good(on_angle_raw2); assert(!powered());    // hysteresis retained
        good(1024); assert(powered()); assert(host_esp_packet[1]==0);
    }
    puts("second board: failed/short/invalid reads cut; ON recovery latched; OFF then ON resets");
}
