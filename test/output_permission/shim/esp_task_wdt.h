#pragma once
// The task watchdog, as a host stub: subscribing and feeding succeed.
inline int esp_task_wdt_add(void*) { return 0; }
inline int esp_task_wdt_reset() { return 0; }
