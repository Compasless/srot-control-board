#define SROT_ICM42605
#include <cassert>
#include <initializer_list>
#include "tasks/flight_schedule.h"
#include "Arduino.h"
#include "config.h"
#include "drivers/nav_timing.h"
#include "state_types.h"

static_assert(TASK_SENSOR_PRIO == TASK_CONTROL_PRIO && TASK_SENSOR_PRIO == TASK_DSHOT_PRIO,
              "SensorRead must run even when both flight loops are ready");
static_assert(TASK_ICM_PRIO > TASK_SENSOR_PRIO, "preserve data-ready priority");
static_assert(TASK_DSHOT_HZ == 500 && CONTROL_LOOP_HZ == 500, "2 ms flight schedule");

static uint32_t nowTick;
static nav_timing::Window counts;
void nav_timing::lockWait(uint8_t site, uint32_t elapsedUs, bool acquired) {
    counts.lockWait(site, elapsedUs, acquired);
}
void nav_timing::tick(Task task, bool late) { counts.tick(task, late); }
#define xTaskGetTickCount() nowTick
void vTaskDelayUntil(uint32_t* last, uint32_t period) { *last += period; }

static uint32_t next(nav_timing::Task task, uint32_t last, uint32_t now) {
    nowTick = now;
    const uint32_t period = 2;
    if (task == nav_timing::Control) {
#include "control_loop.inc"
    } else {
#include "dshot_rmt.inc"
    }
    return last;
}

int main() {
    host_millis = 1;
    HostMutex mutex;
    {
        StateLock acquired(&mutex, 2, 29, UINT32_MAX-999);
        assert(acquired.ok() && mutex.held);
    }
    assert(!mutex.held);
    mutex.fail_next = 1;
    {
        StateLock missed(&mutex, 2, 29, 500);
        assert(!missed.ok());
    }
    assert(!mutex.held && counts.locks[28].misses == 1 && counts.locks[28].worstUs == 2000);
    assert(host_max_lock_wait_ticks == 2);
    for (auto task : {nav_timing::Control, nav_timing::Dshot}) {
        for (uint32_t start : {0u, 100u, UINT32_MAX-1u}) {
            counts = {};
            assert(next(task, start, start) == start+2);
            assert(next(task, start, start+1) == start+2);
            assert(next(task, start, start+2) == start+2); // just due
            for (uint32_t lag : {3u, 4u, 19u, 31642u}) {
                uint32_t wake = next(task, start, start+lag);
                assert(wake == start+lag+1);
                assert(next(task, wake, wake+1) == wake+2);
            }
            assert(counts.loops[task].count == 11 && counts.loops[task].overrun == 4);
        }
    }
}
