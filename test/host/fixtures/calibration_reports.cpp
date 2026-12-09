#include <vector>
#include <string>
#include <cassert>
#include <cstdio>
#include "state_types.h"
#include "comms/params.h"
#include "comms/mavlink_bridge.h"
#include "control/calibration.h"
#include "control/mixer.h"
#include "control/frames.h"
SystemState g_state;
Params g_params{};
namespace params {
#include "persistence_gate.inc"
}
static std::vector<std::string> status;
static bool accept_tx=true;
namespace ui_log { void set(const char*) {} }
namespace mav {
bool tx(const mavlink_message_t&) { return true; }
bool txReliable(const mavlink_message_t& m,uint32_t) {
    if (!accept_tx) return false;
    if (m.msgid==MAVLINK_MSG_ID_STATUSTEXT) {
        mavlink_statustext_t text; mavlink_msg_statustext_decode(&m,&text);
        status.emplace_back(text.text,strnlen(text.text,sizeof(text.text)));
    }
    return true;
}
}
// The runner extracts the unchanged complete reporting block from mav_stream.cpp.
// This compiles its actual reporting/TX/marker-clearing code, without UART hardware.
#include "calibration_reporting.inc"
namespace mav_stream {
using ::sendStatusText;
void queueStatusText(uint8_t severity,const char* text) { ::queueStatusText(severity,text); }
}
static void sendAccelPrompt(int) {}
#include "sensor_calibration_admission.inc"
static int motor_count=NUM_THRUSTERS;
static void step(float x=0,float y=0,float z=0) {
    host_millis+=20;
    host_max_lock_wait_ticks=0;
    calibration::update(0,0,0,x,y,z,0,0,9.80665f,0,0,0,1013.25f,host_millis,true,true,true,true);
    assert(host_max_lock_wait_ticks<=pdMS_TO_TICKS(2));
    assert(g_state.thrusters.test_motor<motor_count);
}
static void run(uint8_t valid) {
    g_state.cal.routine=CalRoutine::MOTOR_DETECT;
    g_state.cal.persist_pending=false;
    for (int n=0;n<1500 && g_state.cal.routine!=CalRoutine::NONE;++n) {
        float x=0,y=0,z=0;
        const int motor=g_state.thrusters.test_motor;
        if (motor>=0 && (valid&(1<<motor)) && g_state.thrusters.test_throttle>0) {
            mixer::motorAngular(motor,x,y,z);
            const float magnitude=sqrtf(x*x+y*y+z*z);
            if (magnitude>0.1f) {
                const float scale=(motor==0 ? -0.20f : 0.20f)/magnitude;
                x*=scale; y*=scale; z*=scale;
            }
        }
        step(x,y,z);
    }
    assert(g_state.cal.routine==CalRoutine::NONE);
}
static void check(const char* result,unsigned mask,uint32_t id) {
    updateCalReports(host_millis);
    assert(status.size()==4);
    assert(status[0]=="MotorDetect start: "+std::to_string(id));
    char want[80]; snprintf(want,sizeof(want),"MotorDetect result: %lu %s valid=%02X",
        (unsigned long)id,result,mask);
    assert(status[1]==want);
    for (const auto& text:status) assert(text.size()<50);
    assert(status[2].find("MotorDetect:")==0 && status[3].find("MotorDetect eff:")==0);
    assert(!g_state.cal.motor_detect.start_pending && !g_state.cal.motor_detect.terminal_pending);
    status.clear();
}
int main() {
    g_state.initMutexes();
#ifdef SROT_TEST_GEOMETRIC_DEFAULT
    static_assert(SROT_ENABLE_GEOMETRIC_FRAMES==1, "Production geometry selector must be enabled");
    mixer::selectFrame(frames::CLASS_MONGLA7);
    motor_count=7;
#endif
    // Fast abort before any telemetry snapshot: both markers must survive.
    g_state.cal.routine=CalRoutine::MOTOR_DETECT; step();
    assert(g_state.cal.motor_detect.start_pending && g_state.cal.motor_detect.run_id==1);
    g_state.mtx_cal->fail_next=1; // completion lock failure must not lose ABORT
    calibration::cancelMotorDetect();
    assert(!g_state.cal.motor_detect.terminal_pending);
    step(); assert(g_state.cal.motor_detect.terminal_pending);
    accept_tx=false; updateCalReports(host_millis); assert(status.empty());
    assert(g_state.cal.motor_detect.start_pending && g_state.cal.motor_detect.terminal_pending);
    accept_tx=true; check("ABORT",0,1);
    // Start already sent; terminal-only backpressure and an independent output
    // clear lock miss must retain both pieces of pending work.
    g_state.cal.routine=CalRoutine::MOTOR_DETECT; step();
    updateCalReports(host_millis);
    assert(status.size()==1 && !g_state.cal.motor_detect.start_pending);
    g_state.thrusters.test_override=true;
    g_state.mtx_thrusters->fail_next=1;
    calibration::cancelMotorDetect();
    assert(g_state.thrusters.test_override && g_state.cal.motor_detect.terminal_pending);
    step(); assert(!g_state.thrusters.test_override);
    accept_tx=false; updateCalReports(host_millis);
    assert(status.size()==1 && g_state.cal.motor_detect.terminal_pending);
    accept_tx=true; check("ABORT",0,2);
    // Complete real detect with synthetic response for every actual mixer axis.
    g_state.cal.motor_detect.run_id=UINT32_MAX-1;
    run(0xFF);
    const uint8_t observable=motor_count==7 ? 0x6F : 0xFF;
    const bool complete=observable==((1u<<motor_count)-1u);
    assert(g_state.cal.result==(complete ? CalResult::SUCCESS : CalResult::FAIL));
    assert(g_state.cal.persist_pending==complete);
    assert(g_state.cal.motor_detect.valid_mask==observable);
    assert(!g_state.thrusters.test_override);
    check(complete ? "SUCCESS" : "FAIL",observable,UINT32_MAX);
    // Mixed conclusive/inconclusive run: accepted corrections survive, outcome fails.
    run(0x01);
    assert(g_state.cal.result==CalResult::FAIL && !g_state.cal.persist_pending);
    assert(g_state.cal.motor_detect.valid_mask==1 && g_state.cal.motor_detect.run_id==1);
    // An unreported pair cannot be overwritten by another start request.
    g_state.cal.routine=CalRoutine::MOTOR_DETECT;
    step(); assert(g_state.cal.motor_detect.run_id==1);
    assert(g_state.cal.motor_detect.result==CalResult::FAIL);
    g_state.cal.routine=CalRoutine::NONE;
    check("FAIL",1,1);

    g_state.control.armed = true;
    assert(startSensorCalibration(CalRoutine::MAG) == MAV_RESULT_TEMPORARILY_REJECTED);
    g_state.control.armed = false;
    g_state.mtx_cal->fail_next = 1;
    assert(startSensorCalibration(CalRoutine::GYRO) == MAV_RESULT_TEMPORARILY_REJECTED);
    assert(g_state.cal.routine == CalRoutine::NONE);
    assert(startSensorCalibration(CalRoutine::GYRO) == MAV_RESULT_ACCEPTED);
    step(0.15f, 0, 0);
    assert(g_state.cal.result == CalResult::FAIL && !g_state.cal.persist_pending);
    assert(g_state.cal.gyro_offset.x == 0);
    updateCalReports(host_millis);
    assert(status.back() == "Gyro calibration failed");
    assert(startSensorCalibration(CalRoutine::GYRO) == MAV_RESULT_ACCEPTED);
    for (int i=0; i<80 && g_state.cal.routine!=CalRoutine::NONE; ++i) step(.02f, 0, 0);
    assert(g_state.cal.result == CalResult::SUCCESS && g_state.cal.persist_pending);
    assert(fabsf(g_state.cal.gyro_offset.x - .02f) < 1e-6f);

    updateCalReports(host_millis);
    g_state.cal.persist_pending = false;
    assert(startSensorCalibration(CalRoutine::LEVEL) == MAV_RESULT_ACCEPTED);
    step();
    host_millis += 20;
    calibration::update(.06f,0,0,0,0,0,0,0,9.80665f,0,0,0,1013.25f,host_millis,true,true,true,true);
    assert(g_state.cal.result == CalResult::FAIL && !g_state.cal.persist_pending);
    assert(g_state.cal.level_roll_off == 0);
    updateCalReports(host_millis);
    assert(startSensorCalibration(CalRoutine::BARO_ZERO) == MAV_RESULT_ACCEPTED);
    calibration::update(0,0,0,0,0,0,0,0,9.80665f,0,0,0,1013.25f,host_millis,true,false,true,true);
    assert(g_state.cal.result == CalResult::FAIL && !g_state.cal.persist_pending);
    // A completed result cannot be overwritten while the UART is backpressured.
    const uint32_t baro_run = g_state.cal.sensor_report.run_id;
    assert(g_state.cal.sensor_report.start_pending && g_state.cal.sensor_report.terminal_pending);
    assert(g_state.cal.sensor_report.reason == CalFailure::PRESSURE);
    assert(startSensorCalibration(CalRoutine::GYRO) == MAV_RESULT_TEMPORARILY_REJECTED);
    status.clear();
    accept_tx = false;
    updateCalReports(host_millis);
    assert(status.empty());
    assert(g_state.cal.sensor_report.start_pending && g_state.cal.sensor_report.terminal_pending);
    accept_tx = true;
    updateCalReports(host_millis);
    assert(status.size() == 2);
    assert(status[0] == "Cal start: " + std::to_string(baro_run) + " type=4");
    assert(status[1] == "Cal result: " + std::to_string(baro_run) + " FAIL pressure");
    assert(!g_state.cal.sensor_report.start_pending && !g_state.cal.sensor_report.terminal_pending);

    // Abort between comms snapshots, retaining a nonzero identity over wrap.
    g_state.cal.sensor_report.run_id = UINT32_MAX;
    assert(startSensorCalibration(CalRoutine::GYRO) == MAV_RESULT_ACCEPTED);
    step();
    assert(g_state.cal.sensor_report.run_id == 1);
    g_state.cal.routine = CalRoutine::NONE;
    step();
    assert(g_state.cal.sensor_report.result == CalResult::ABORT);
    assert(g_state.cal.sensor_report.reason == CalFailure::CANCELLED);
    status.clear();
    updateCalReports(host_millis);
    assert(status[0] == "Cal start: 1 type=1");
    assert(status[1] == "Cal result: 1 ABORT cancelled");

    // After the start is sent, a terminal-only TX failure retains the result.
    assert(startSensorCalibration(CalRoutine::GYRO) == MAV_RESULT_ACCEPTED);
    step();
    updateCalReports(host_millis);
    assert(!g_state.cal.sensor_report.start_pending);
    step(.15f, 0, 0);
    accept_tx = false;
    updateCalReports(host_millis);
    assert(g_state.cal.sensor_report.terminal_pending);
    accept_tx = true;
    status.clear();
    updateCalReports(host_millis);
    assert(status.size() == 1 && status[0] == "Cal result: 2 FAIL motion");
    for (const auto& line : status) assert(line.size() < 50);

    auto sample = [](float x, float y, float z, bool gravity_fresh, bool mag_fresh) {
        host_millis += 20;
        calibration::update(0,0,0,0,0,0,x,y,z,10,20,30,1013.25f,host_millis,
                            true,true,gravity_fresh,mag_fresh);
    };
    assert(startSensorCalibration(CalRoutine::ACCEL_6PT) == MAV_RESULT_ACCEPTED);
    g_state.cal.step = 0;
    sample(0,0,9.80665f,false,true);
    assert(g_state.cal.sensor_report.result == CalResult::FAIL);
    assert(g_state.cal.sensor_report.reason == CalFailure::IMU);
    assert(!g_state.cal.persist_pending);
    updateCalReports(host_millis);

    assert(startSensorCalibration(CalRoutine::ACCEL_6PT) == MAV_RESULT_ACCEPTED);
    g_state.cal.step = 0;
    sample(NAN,0,9.80665f,true,true);
    assert(g_state.cal.sensor_report.reason == CalFailure::IMU);
    updateCalReports(host_millis);
#if BNO_USE_MAG
    assert(startSensorCalibration(CalRoutine::MAG) == MAV_RESULT_ACCEPTED);
    sample(0,0,9.80665f,true,false);
    assert(g_state.cal.sensor_report.result == CalResult::FAIL);
    assert(g_state.cal.sensor_report.reason == CalFailure::IMU);
    updateCalReports(host_millis);
#endif
    // Six operator confirmations of one held pose cannot produce calibration.
    assert(startSensorCalibration(CalRoutine::ACCEL_6PT) == MAV_RESULT_ACCEPTED);
    for (int face = 0; face < 6; ++face) {
        g_state.cal.step = face;
        sample(0,0,9.80665f,true,true);
    }
    assert(g_state.cal.sensor_report.result == CalResult::FAIL);
    assert(g_state.cal.sensor_report.reason == CalFailure::RANGE);
    assert(!g_state.cal.persist_pending);
    updateCalReports(host_millis);

    assert(startSensorCalibration(CalRoutine::ACCEL_6PT) == MAV_RESULT_ACCEPTED);
    const float faces[6][3] = {{9.80665f,0,0},{-9.80665f,0,0},
        {0,9.80665f,0},{0,-9.80665f,0},{0,0,9.80665f},{0,0,-9.80665f}};
    for (int face = 0; face < 6; ++face) {
        g_state.cal.step = face;
        sample(faces[face][0],faces[face][1],faces[face][2],true,true);
    }
    assert(g_state.cal.sensor_report.result == CalResult::SUCCESS && g_state.cal.persist_pending);
    assert(fabsf(g_state.cal.accel_scale.x - 1) < 1e-5f);
    assert(fabsf(g_state.cal.accel_scale.y - 1) < 1e-5f);
    assert(fabsf(g_state.cal.accel_scale.z - 1) < 1e-5f);
    updateCalReports(host_millis);
    g_state.cal.persist_pending = false;
    g_state.cal.routine = CalRoutine::MOTOR_DETECT;
    step();
    assert(g_state.thrusters.test_override);
    g_state.mtx_thrusters->fail_next = 1;
    calibration::update(0,0,0,0,0,0,0,0,9.80665f,0,0,0,1013.25f,host_millis,
                        false,true,true,true);
    assert(g_state.cal.motor_detect.result == CalResult::FAIL);
    assert(!g_state.cal.persist_pending);
    step();
    assert(!g_state.thrusters.test_override);
    updateCalReports(host_millis);
    status.clear();
    g_state.cal.routine=CalRoutine::MOTOR_DETECT;
    g_state.mtx_thrusters->fail_next=1;
    step();
    assert(g_state.cal.motor_detect.result==CalResult::FAIL);
    assert(g_state.cal.motor_detect.valid_mask==0 && !g_state.cal.persist_pending);
    assert(!g_state.thrusters.test_override);
    updateCalReports(host_millis);
    // A pulse write miss must also fail before using the next gyro sample.
    g_state.cal.routine=CalRoutine::MOTOR_DETECT;
    for (int i=0;i<26;++i) step();
    g_state.mtx_thrusters->fail_next=1;
    step(.2f,0,0);
    assert(g_state.cal.motor_detect.result==CalResult::FAIL && g_state.cal.motor_detect.valid_mask==0);
    assert(!g_state.thrusters.test_override && !g_state.cal.persist_pending);
    updateCalReports(host_millis);
    // The simple motor sequence respects the active count and clears its last output.
    g_state.cal.routine=CalRoutine::MOTOR_TEST;
    step();
    for (int i=0;i<motor_count*50-1;++i) step();
    g_state.mtx_thrusters->fail_next=1;
    step();
    assert(g_state.cal.routine==CalRoutine::MOTOR_TEST && !g_state.cal.sensor_report.terminal_pending);
    assert(g_state.thrusters.test_override);
    step();
    assert(g_state.cal.routine==CalRoutine::NONE && g_state.cal.result==CalResult::SUCCESS);
    assert(!g_state.thrusters.test_override);
    updateCalReports(host_millis);
    g_state.cal.persist_pending=false;
    g_state.cal.routine=CalRoutine::MOTOR_TEST;
    g_state.mtx_thrusters->fail_next=1;
    step();
    assert(g_state.cal.sensor_report.result==CalResult::FAIL);
    assert(g_state.cal.sensor_report.reason==CalFailure::OUTPUT_BUSY);
    assert(!g_state.thrusters.test_override && !g_state.cal.persist_pending);
    updateCalReports(host_millis);
    g_state.cal.routine = CalRoutine::MOTOR_TEST;
    step();
    assert(g_state.thrusters.test_override);
    g_state.mtx_cal->fail_next = 1;
    calibration::cancelMotorTests();
    assert(!g_state.thrusters.test_override);
    step();
    assert(g_state.cal.routine == CalRoutine::NONE);
    assert(g_state.cal.sensor_report.result == CalResult::ABORT);
    assert(g_state.cal.sensor_report.reason == CalFailure::CANCELLED);
    assert(!g_state.cal.persist_pending);
    updateCalReports(host_millis);
    g_state.thrusters.pico_recovery_pending = true;
    g_state.cal.routine = CalRoutine::MOTOR_TEST;
    step();
    assert(g_state.cal.sensor_report.result == CalResult::FAIL);
    assert(!g_state.thrusters.test_override && !g_state.cal.persist_pending);
    puts("motor detect: sticky start/ABORT, TX backpressure, success/partial FAIL, mask and uint32 wrap");
}
