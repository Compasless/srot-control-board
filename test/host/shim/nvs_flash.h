#pragma once
#include <cstddef>
using esp_err_t = int;
#define ESP_OK 0
#define ESP_ERR_NVS_NO_FREE_PAGES 1
#define ESP_ERR_NVS_NEW_VERSION_FOUND 2
struct nvs_stats_t { size_t used_entries, free_entries, total_entries, namespace_count; };
esp_err_t nvs_get_stats(const char*,nvs_stats_t*);
esp_err_t nvs_flash_init();
esp_err_t nvs_flash_erase();
