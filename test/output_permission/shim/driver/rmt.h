#pragma once
#include <cassert>
#include <cstdint>
using gpio_num_t = int;
using rmt_channel_t = int;
struct rmt_item32_t { uint32_t level0=0, duration0=0, level1=0, duration1=0; };
struct rmt_config_t { int channel, clk_div; };
#define RMT_DEFAULT_CONFIG_TX(pin,ch) rmt_config_t{ch,0}
#define ESP_OK 0
inline bool host_rmt_busy[8]{};
inline int host_rmt_config_error = -1;
inline int host_rmt_write_error = -1;
inline unsigned host_rmt_polls = 0;
inline unsigned host_rmt_submitted = 0;
inline unsigned host_rmt_attempted = 0;
inline rmt_item32_t host_rmt_frames[8][16];
inline int rmt_config(rmt_config_t* config) { return config->channel == host_rmt_config_error ? -1 : ESP_OK; }
inline int rmt_driver_install(int, int, int) { return ESP_OK; }
inline int rmt_wait_tx_done(int channel, uint32_t wait) {
    assert(wait == 0);
    ++host_rmt_polls;
    return host_rmt_busy[channel] ? -1 : ESP_OK;
}
inline int rmt_write_items(int channel, const rmt_item32_t* items, int count, bool wait) {
    assert(!wait && host_rmt_polls == 8);
    ++host_rmt_attempted;
    if (channel == host_rmt_write_error) return -1;
    assert(!host_rmt_busy[channel]);
    ++host_rmt_submitted;
    for (int i = 0; i < count; ++i) host_rmt_frames[channel][i] = items[i];
    return ESP_OK;
}
