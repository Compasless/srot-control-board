#pragma once
// The task watchdog over the tasks the vehicle flies on.
//
// The framework starts it with a 5 s limit and a panic, but nothing on the flight core was
// subscribed: a control loop that never came back was caught by nothing on this board. The
// Pico stops the motors after 150 ms without a frame, and the vehicle then stayed there,
// reporting ARMED, until someone cut the power. Now it restarts, disarmed, and the boot
// reason says TASK_WDT.
//
// Watch at the top of a task's loop, after any wait for hardware, and feed once a cycle.
#include <esp_task_wdt.h>

namespace flight_watchdog {

inline void watch() { esp_task_wdt_add(nullptr); }     // the calling task
inline void feed() { esp_task_wdt_reset(); }

}  // namespace flight_watchdog
