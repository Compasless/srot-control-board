#pragma once
#define WIFI_STA 1
struct HostWiFi { void mode(int) {} const char* macAddress() { return "offline"; } };
inline HostWiFi WiFi;
