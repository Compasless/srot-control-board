#define SROT_ICM42605
#include <cassert>
#include <initializer_list>
#include "tasks/flight_schedule.h"
#include "Arduino.h"
#include "config.h"
#include "drivers/nav_timing.h"
#include "state_types.h"

// Control above the output, the output above SensorRead: at an equal priority the sensor
// task's slice delayed DShot past its 2 ms release (DSH_SKIP 8/s at a 500 Hz ICM).
static_assert(TASK_CONTROL_PRIO > TASK_DSHOT_PRIO && TASK_DSHOT_PRIO > TASK_SENSOR_PRIO,
              "Control runs above DShot, DShot above SensorRead, and each blocks after every pass");
static_assert(TASK_ICM_PRIO > TASK_CONTROL_PRIO, "preserve data-ready priority");
static_assert(TASK_DSHOT_HZ == 500 && CONTROL_LOOP_HZ == 500, "2 ms flight schedule");

static uint32_t nowTick;
static nav_timing::Window counts;
void nav_timing::lockWait(uint8_t site, uint32_t elapsedUs, bool acquired) {
    counts.lockWait(site, elapsedUs, acquired);
}
void nav_timing::tick(Task task, bool late, bool skipped) { counts.tick(task, late, skipped); }
static unsigned sleeps, tickRace;
TickType_t xTaskGetTickCount() { return nowTick; }
BaseType_t xTaskDelayUntil(TickType_t* last, TickType_t period) {
    nowTick += tickRace;
    *last += period;
    if ((int32_t)(*last-nowTick) <= 0) return pdFALSE;
    nowTick = *last;
    ++sleeps;
    return pdTRUE;
}
void vTaskDelay(TickType_t ticks) {
    assert(ticks == 1);
    nowTick += ticks;
    ++sleeps;
}

static uint32_t next(nav_timing::Task task, uint32_t last, uint32_t now) {
    nowTick = now;
    sleeps = 0;
    const uint32_t period = 2;
    if (task == nav_timing::Control) {
#include "control_loop.inc"
    } else {
#include "dshot_rmt.inc"
    }
    assert(sleeps == 1 && nowTick == last);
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
            assert(next(task, start, start+2) == start+3); // due, must still block
            tickRace = 1; // preempted between clock sample and kernel call
            assert(next(task, start, start+1) == start+3);
            tickRace = 0;
            for (uint32_t lag : {3u, 4u, 19u, 31642u}) {
                uint32_t wake = next(task, start, start+lag);
                assert(wake == start+lag+1);
                assert(next(task, wake, wake+1) == wake+2);
            }
            assert(counts.loops[task].count == 12 && counts.loops[task].overrun == 4);
            assert(counts.skips[task] == 6);
        }
    }
}
