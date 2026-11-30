#pragma once
#include <cstdint>
#include <cstring>
#define ESP_OK 0
#define ESP_NOW_SEND_SUCCESS 0
using esp_now_send_status_t = int;
struct esp_now_peer_info_t { uint8_t peer_addr[6]; int channel; bool encrypt; };
inline uint8_t host_esp_packet[6]{};
inline void (*host_esp_rx)(const uint8_t*, const uint8_t*, int) = nullptr;
inline int esp_now_init() { return 0; }
inline void esp_now_register_send_cb(void(*)(const uint8_t*,esp_now_send_status_t)) {}
inline void esp_now_register_recv_cb(void(*fn)(const uint8_t*,const uint8_t*,int)) { host_esp_rx=fn; }
inline int esp_now_add_peer(esp_now_peer_info_t*) { return 0; }
inline int esp_now_send(const uint8_t*,const uint8_t* data,int len) {
    if (len==6) std::memcpy(host_esp_packet,data,6); return 0;
}
