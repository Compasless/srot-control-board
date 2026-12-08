#pragma once
#define WIFI_SECOND_CHAN_NONE 0
#define WIFI_PS_NONE 0
inline int host_wifi_channel_error = 0;
inline int host_wifi_ps_error = 0;
inline int host_wifi_effective_sleep = 1;
inline int esp_wifi_set_channel(int,int) { return host_wifi_channel_error; }
inline int esp_wifi_set_ps(int mode) {
    if (host_wifi_ps_error) return host_wifi_ps_error;
    host_wifi_effective_sleep = mode;
    return 0;
}
