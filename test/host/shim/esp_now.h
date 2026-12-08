#pragma once
#include <cstdint>
#include <cstring>
#define ESP_OK 0
#define ESP_NOW_SEND_SUCCESS 0
using esp_now_send_status_t = int;
struct esp_now_peer_info_t { uint8_t peer_addr[6]; int channel; bool encrypt; };
inline uint8_t host_esp_packet[6]{};
inline void (*host_esp_rx)(const uint8_t*, const uint8_t*, int) = nullptr;
inline int host_esp_init_error = 0;
inline int host_esp_callback_error = 0;
inline int host_esp_peer_error = 0;
inline unsigned host_esp_deinit_count = 0;
inline int esp_now_init() { return host_esp_init_error; }
inline int esp_now_deinit() { ++host_esp_deinit_count; host_esp_rx = nullptr; return 0; }
inline int esp_now_register_send_cb(void(*)(const uint8_t*,esp_now_send_status_t)) { return host_esp_callback_error; }
inline int esp_now_register_recv_cb(void(*fn)(const uint8_t*,const uint8_t*,int)) {
    if (host_esp_callback_error) return host_esp_callback_error;
    host_esp_rx=fn;
    return 0;
}
inline int esp_now_add_peer(esp_now_peer_info_t*) { return host_esp_peer_error; }
inline int esp_now_send(const uint8_t*,const uint8_t* data,int len) {
    if (len==6) std::memcpy(host_esp_packet,data,6); return 0;
}
