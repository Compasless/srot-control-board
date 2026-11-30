#pragma once
#include <cstdint>
using gpio_num_t = int;
using rmt_channel_t = int;
struct rmt_item32_t { uint32_t level0=0, duration0=0, level1=0, duration1=0; };
struct rmt_config_t { int channel, clk_div; };
#define RMT_DEFAULT_CONFIG_TX(pin,ch) rmt_config_t{ch,0}
#define ESP_OK 0
inline rmt_item32_t host_frames[8][16];
inline int rmt_config(rmt_config_t*) { return 0; }
inline int rmt_driver_install(int, int, int) { return 0; }
inline int rmt_wait_tx_done(int, uint32_t wait) { return wait == 0 ? ESP_OK : -1; }
inline int rmt_write_items(int ch, const rmt_item32_t* items, int n, bool) {
    for (int j=0; j<n; ++j) host_frames[ch][j] = items[j];
    return 0;
}
