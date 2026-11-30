#include <cassert>
#include <cstdio>
#include "drivers/espnow_link.h"
#include "esp_now.h"
#include "config.h"
int main() {
    assert(espnow_link::begin() && host_esp_rx);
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
    puts("ESP-NOW: 0/1/2/unknown preserve boolean kill; explicit fault and stale indication");
}
