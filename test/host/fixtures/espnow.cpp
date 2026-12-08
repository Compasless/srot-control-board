#include <cassert>
#include <cstdio>
#include "drivers/espnow_link.h"
#include "esp_now.h"
#include "config.h"
#include "WiFi.h"
int main() {
    assert(espnow_link::begin() && host_esp_rx);
    WiFi.finishStationStart();
    assert(!WiFi.sleep && host_wifi_effective_sleep == WIFI_PS_NONE);
    for (int* error : {&host_wifi_channel_error, &host_wifi_ps_error,
                      &host_esp_init_error, &host_esp_callback_error}) {
        *error = 1;
        assert(!espnow_link::begin());
        *error = 0;
    }
    assert(host_esp_deinit_count == 1);
    host_wifi_mode_ok = false;
    assert(!espnow_link::begin());
    host_wifi_mode_ok = true;
    assert(espnow_link::begin() && host_esp_rx);
    assert(espnow_link::begin()); // An already-disabled sleep preference is valid.
    for (uint8_t code: {0,1,2,255}) {
        espnow_from_second_t packet{0x53,code,16.0f};
        host_millis+=10;
        host_esp_rx(nullptr,(const uint8_t*)&packet,sizeof(packet));
        bool kill=false,fresh=false,fault=false; float volts=0;
        espnow_link::poll(kill,volts,fresh,fault);
        assert(fresh && volts==16.0f);
        assert(kill==(code!=0)); assert(fault==(code==2));
        host_millis+=ESPNOW_STALE_MS;
        espnow_link::poll(kill,volts,fresh,fault);
        assert(!fresh && !kill && !fault);
    }
    puts("ESP-NOW: startup errors, delayed STA sleep, kill reasons and link expiry");
}
