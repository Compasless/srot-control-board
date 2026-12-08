#pragma once
#include "esp_wifi.h"
#define WIFI_STA 1
inline bool host_wifi_mode_ok = true;
struct HostWiFi {
    bool sleep = true;
    bool mode(int) { return host_wifi_mode_ok; }
    bool setSleep(bool enabled) { sleep = enabled; return true; }
    void finishStationStart() { esp_wifi_set_ps(sleep ? 1 : WIFI_PS_NONE); }
    const char* macAddress() { return "offline"; }
};
inline HostWiFi WiFi;
