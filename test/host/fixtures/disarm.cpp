#include <cassert>
#include <cstdio>
#include "state_types.h"
#include "comms/params.h"
#include "control/mixer.h"
#include "comms/mavlink_bridge.h"
SystemState g_state;
Params g_params{};
namespace mav_stream { void queueStatusText(uint8_t,const char*) {} }
namespace calibration { void cancelMotorDetect() {} }
namespace motor_tune { void abort() {} }
namespace autotune { void abort() {} }
namespace movement { void abort(float=NAN,bool=false) {} }
namespace stunt { void abort() {} }
namespace pattern { void abort() {} }
#include "loop_input.inc"
static void disarm(bool miss) {
    LoopIn in{}; bool prev_armed=true;
    in.armed=false; in.test_override=true; in.test_motor=0;
    in.test_throttle=.15f; in.test_expire=host_millis+3000;
    g_state.thrusters.test_override=true;
    for (int i=0;i<NUM_THRUSTERS;++i) in.dir[i]=1;
    g_state.mtx_thrusters->fail_next=miss ? 1 : 0;
#include "disarm_edge.inc"
    assert(!in.test_override && in.test_motor==-1 && in.test_throttle==0);
    if (!miss) assert(!g_state.thrusters.test_override);
    bool armed=in.armed;
    int16_t dshot[NUM_THRUSTERS]{};
    const bool kill_inhibit=false;
#include "motor_test.inc"
    assert(!test_active);
    for (int value:dshot) assert(value==DSHOT_DISARMED);
}
static void gates() {
    bool armed=false,testing=true;
    int16_t out[NUM_THRUSTERS],dshot[NUM_THRUSTERS];
    float nrm[NUM_THRUSTERS],norm[NUM_THRUSTERS];
    for (int i=0;i<NUM_THRUSTERS;++i) { out[i]=dshot[i]=1500; nrm[i]=norm[i]=.6f; }
#include "backend_gate.inc"
#include "publisher_gate.inc"
    assert(!testing);
    for (int i=0;i<NUM_THRUSTERS;++i)
        assert(out[i]==0 && dshot[i]==0 && nrm[i]==0 && norm[i]==0);
}
int main() {
    g_state.initMutexes(); host_millis=100;
    disarm(false); disarm(true); gates();
    // The armed service path still works, including a deadline across wrap.
    LoopIn in{}; in.test_override=true; in.test_motor=0; in.test_throttle=.15f;
    for (int i=0;i<NUM_THRUSTERS;++i) in.dir[i]=1;
    host_millis=UINT32_MAX-50; in.test_expire=host_millis+200;
    bool armed=true; int16_t dshot[NUM_THRUSTERS]{};
    const bool kill_inhibit=false;
#include "motor_test.inc"
    assert(test_active && dshot[0]>1048);
    puts("disarm: active override cleared, lock-miss local stop, both output gates, armed deadline wrap");
}
