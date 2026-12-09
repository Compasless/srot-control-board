#include <cassert>
#include <cstdio>
#include "state_types.h"
#include "comms/params.h"
#include "comms/mavlink_bridge.h"
SystemState g_state;
Params g_params{};
static uint8_t output_mask = 0xff;
namespace mixer { uint8_t activeOutputMask() { return output_mask; } }
namespace mav_stream { void sendStatusText(uint8_t,const char*) {} }
#include "selector_helper.inc"
static uint8_t dispatch(uint16_t command,const float p[7]) {
    switch (command) {
#include "selector_cases.inc"
    default: return MAV_RESULT_UNSUPPORTED;
    }
}
static void clean() { g_state.aux=AuxState{}; g_state.thrusters=ThrusterState{}; }
static void rejected(uint16_t command,float id) {
    clean(); float p[7]={id,1600,10,1,0,0,0};
    if (command==MAV_CMD_DO_MOTOR_TEST) p[1]=0;
    if (command==MAV_CMD_DO_SET_RELAY) p[1]=1;
    assert(dispatch(command,p)==MAV_RESULT_DENIED);
    assert(!g_state.aux.dirty && !g_state.thrusters.test_override);
}
int main() {
    g_state.initMutexes(); g_state.control.armed=true;
    for (uint16_t command: {MAV_CMD_DO_MOTOR_TEST,MAV_CMD_DO_SET_SERVO,MAV_CMD_DO_SET_RELAY}) {
        for (float id: {-1e30f,1e30f,NAN,INFINITY,-INFINITY,.9f,1.9f}) rejected(command,id);
    }
    for (float id: {0.0f,8.1f,9.0f}) rejected(MAV_CMD_DO_MOTOR_TEST,id);
    for (float id: {0.0f,9.9f,16.1f,17.0f}) rejected(MAV_CMD_DO_SET_SERVO,id);
    for (float id: {-8.0f,-.1f,7.1f,8.0f}) rejected(MAV_CMD_DO_SET_RELAY,id);
    clean();
    float test[7] = {1, 0, 10, 1, 0, 0, 0};
    for (const auto mode : {FlightMode::SURFACE, FlightMode::AUTO, FlightMode::DEPTH_HOLD}) {
        g_state.control.mode = mode;
        assert(dispatch(MAV_CMD_DO_MOTOR_TEST, test) == MAV_RESULT_DENIED);
        assert(!g_state.thrusters.test_override);
    }
    g_state.control.mode = FlightMode::MANUAL;
    g_state.mtx_thrusters->fail_next = 1;
    assert(dispatch(MAV_CMD_DO_MOTOR_TEST, test) == MAV_RESULT_TEMPORARILY_REJECTED);
    assert(!g_state.thrusters.test_override);
    for (int id: {1,NUM_THRUSTERS}) {
        clean(); float p[7]={(float)id,0,10,1,0,0,0};
        assert(dispatch(MAV_CMD_DO_MOTOR_TEST,p)==MAV_RESULT_ACCEPTED);
        assert(g_state.thrusters.test_override && g_state.thrusters.test_motor==id-1);
    }
    output_mask = 0x7f;
    rejected(MAV_CMD_DO_MOTOR_TEST, 8);
    output_mask = 0xff;
    for (int id: {1,9,PCA9685_NUM_CH}) {
        clean(); g_params.servo_role[id-1]=(id==1 ? 1 : 2);
        float p[7]={(float)id,1600,0,0,0,0,0};
        assert(dispatch(MAV_CMD_DO_SET_SERVO,p)==MAV_RESULT_ACCEPTED && g_state.aux.dirty);
        if (id==1) assert(g_state.aux.servo_us[0]==1600);
        else assert(g_state.aux.switch_on[id-1]);
    }
    for (int id: {0,PCA9685_NUM_CH-PCA_RELAY_BASE_CH-1}) {
        clean(); float p[7]={(float)id,1,0,0,0,0,0};
        assert(dispatch(MAV_CMD_DO_SET_RELAY,p)==MAV_RESULT_ACCEPTED);
        assert(g_state.aux.switch_on[PCA_RELAY_BASE_CH+id]);
    }
    puts("selectors: fractional/huge/nonfinite/negative/out-of-range denied before casts; valid edge outputs retained");
}
