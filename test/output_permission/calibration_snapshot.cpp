// Execute unchanged production readInputs/publication excerpts and real mixer.
#include <cassert>
#include <cstdio>
#include "state_types.h"
#include "comms/params.h"
#include "control/mixer.h"
#include "control/output_permission.h"
#include "loop_input_snapshot.inc"

SystemState g_state;
Params g_params{};
namespace mav_stream { void queueStatusText(uint8_t, const char*) {} }

static void publish(const LoopIn& in) {
    bool armed = in.armed;
    bool test_active = false;
    bool kill_inhibit = false, s_fs_surface = false;
    uint32_t pico_recovery_ack = 0;
    float norm[NUM_THRUSTERS]{};
    int16_t dshot[NUM_THRUSTERS]{};
    mixer::toDshot(norm, in.dir, armed, dshot);
#include "loop_publish_output.inc"
}

int main() {
    g_state.initMutexes();
    g_state.control.armed = true;
    g_params.mot_spin_arm = 0.1f;
    for (int i = 0; i < NUM_THRUSTERS; ++i) g_params.mot_dir[i] = 1;

    // A first lock miss must remain unqualified, including with armed idle set.
    LoopIn cold{};
    g_state.mtx_cal->fail_next = 1;
    readInputs(cold);
    assert(!cold.direction_snapshot_valid);
    publish(cold);
    assert(!g_state.thrusters.output_valid);
    OutputPermission gate(CTRL_OUTPUT_MAX_AGE_MS);
    gate.observeAuthority(true, host_millis);
    assert(!gate.allow(g_state.thrusters.output_valid, g_state.thrusters.output_stamp_ms,
                       g_state.thrusters.armed, host_millis));

    unsigned combinations = 0;
    for (unsigned signs = 0; signs < 256; ++signs) {
        for (int parameter_sign : {-1, 1}) {
            LoopIn input{};
            for (int i = 0; i < NUM_THRUSTERS; ++i) {
                g_state.cal.motor_dir[i] = (signs & (1u << i)) ? -1 : 1;
                g_params.mot_dir[i] = parameter_sign;
            }
            readInputs(input);
            assert(input.direction_snapshot_valid);
            int8_t previous[NUM_THRUSTERS];
            int16_t dshot_before[NUM_THRUSTERS];
            for (int i = 0; i < NUM_THRUSTERS; ++i) {
                previous[i] = input.dir[i];
                assert(previous[i] == g_state.cal.motor_dir[i] * parameter_sign);
                dshot_before[i] = mixer::oneToDshot(0.2f, input.dir[i]);
                // Simulate a writer owning the calibration lock. Readers must
                // retain the prior complete snapshot, even while data changes.
                g_state.cal.motor_dir[i] *= -1;
            }
            g_state.mtx_cal->held = true;
            for (int miss = 0; miss < 10; ++miss) {
                readInputs(input);
                assert(input.direction_snapshot_valid);
                for (int i = 0; i < NUM_THRUSTERS; ++i) {
                    assert(input.dir[i] == previous[i]);
                    assert(mixer::oneToDshot(0.2f, input.dir[i]) == dshot_before[i]);
                }
            }
            g_state.mtx_cal->held = false;
            readInputs(input);
            for (int i = 0; i < NUM_THRUSTERS; ++i) assert(input.dir[i] == -previous[i]);
            ++combinations;
        }
    }

    // Invalid data rejects the whole new snapshot instead of inventing polarity.
    LoopIn invalid{};
    readInputs(invalid);
    g_state.cal.motor_dir[3] = 0;
    readInputs(invalid);
    assert(!invalid.direction_snapshot_valid);
    publish(invalid);
    assert(!g_state.thrusters.output_valid);
    g_state.cal.motor_dir[3] = 2;
    readInputs(invalid);
    assert(!invalid.direction_snapshot_valid);
    g_state.cal.motor_dir[3] = -1;
    readInputs(invalid);
    assert(invalid.direction_snapshot_valid);
    publish(invalid);
    assert(g_state.thrusters.output_valid);
    printf("512 direction combinations, 5120 repeated mutex misses, cold/invalid publication: PASS (%u)\n",
           combinations);
}
