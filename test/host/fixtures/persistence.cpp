#include <cassert>
#include <cstdio>
#include <string>
#include <vector>
#include "Preferences.h"
#include "state_types.h"
#include "comms/params.h"
#include "comms/mavlink_bridge.h"
#include "control/calibration.h"
#include "control/frames.h"
#include "rpm_config_validation.h"
#include "drivers/hull_pressure_gauge.h"

SystemState g_state;
Params g_params{};

namespace params {
static float first = 1, second = 2;
struct Desc { const char* name; const char* nvskey; float* ptr; float def; uint8_t cal_id; };
static Desc s_table[] = {{"A", "A", &first, 1, 0}, {"B", "B", &second, 2, 0},
                         {"CAL", "CAL", nullptr, 0, 1},
#include "depth_params.inc"
#ifdef SROT_ICM_CONTROL
#include "icm_accel_params.inc"
#endif
};
static constexpr uint16_t s_n = sizeof(s_table) / sizeof(s_table[0]);
static constexpr uint8_t CALP_NONE = 0;
static Preferences s_prefs;
int indexOf(const char* name) {
    for (uint16_t i = 0; i < s_n; ++i)
        if (!strcmp(name, s_table[i].name)) return i;
    return -1;
}
static bool calSet(uint8_t, float value) {
    StateLock lock(g_state.mtx_cal);
    if (!lock.ok()) return false;
    g_state.cal.level_roll_off = value;
    g_state.cal.persist_pending = true;
    return true;
}
#include "params_pending.inc"
#include "param_value_valid.inc"
#include "params_stored.inc"
#include "params_reset.inc"
#include "params_set.inc"
#include "params_save.inc"
}

static std::vector<std::string> status;
namespace mav_stream {
void queueStatusText(uint8_t, const char* text) { status.emplace_back(text); }
void sendStatusText(uint8_t, const char* text) { status.emplace_back(text); }
}
#include "persistence_service.inc"
static uint8_t disarmedGate(const char*) {
    return params::persistenceAllowed() ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED;
}
static uint8_t storage(float action) {
    const float p[] = {action};
    switch (MAV_CMD_PREFLIGHT_STORAGE) {
#include "storage_command.inc"
        default: return MAV_RESULT_UNSUPPORTED;
    }
}

int main() {
    g_state.initMutexes();
    for (float mask : {0.f, -1.f, 16.f, 1.5f, NAN, INFINITY})
        assert(!params::paramValueValid("ATUNE_AXES", mask));
    for (int mask = 1; mask <= 15; ++mask)
        assert(params::paramValueValid("ATUNE_AXES", mask));
    const char* hull_reference = hull_pressure_gauge::PARAM_NAME;
    assert(params::paramValueValid(hull_reference, 0.0f));
    assert(params::paramValueValid(hull_reference, 101.02f));
    assert(!params::paramValueValid(hull_reference, -1.0f));
    assert(!params::paramValueValid(hull_reference, 110.1f));
    {   // First column flew (read from the 2026-12-14 and 15 pool logs); the second cannot.
        const struct { const char* name; float flew; float bad[3]; } rows[] = {
            {"FRAME_REVERSE", 0, {-1, .5f, 2}},        {"MOT_1_DIRECTION", -1, {0, .5f, -2}},
            {"MOT_8_DIRECTION", 1, {0, 2, NAN}},       {"MOVE_BRAKE_GAIN", .55f, {-.1f, 1.1f, NAN}},
            {"DEPTH_P", 1.2f, {-1.2f, NAN, INFINITY}}, {"ATC_RAT_YAW_D", 0, {-.01f, NAN, -INFINITY}},
            {"SERVO16_TRIM", 1500, {0, 499, 70000}},   {"SERVO1_MIN", 1100, {-1100, 1.1f, NAN}},
        };
        for (const auto& row : rows) {
            assert(params::paramValueValid(row.name, row.flew));
            for (float bad : row.bad) assert(!params::paramValueValid(row.name, bad));
        }
        assert(params::paramValueValid("SERVO1_ROLE", 0) && params::paramValueValid("SERVO1_FUNCTION", 0));
        assert(params::paramValueValid("CAL_MAG_OZ", -10.75f));   // an offset may be negative
    }
    Preferences::on_begin = [] {
        assert(!g_state.control.armed);
        assert(!g_state.mtx_control->held && !g_state.mtx_cal->held);
    };
    bool saved = false, deferred = false;
    g_state.control.armed = true;
    assert(params::set("A", 3, &saved, &deferred) && !saved && deferred);
    assert(params::set("A", 4, &saved, &deferred));
    assert(params::set("B", 5, &saved, &deferred));
    assert(params::set("CAL", 0.25f, &saved, &deferred) && !saved && deferred);
    servicePersistence();
    assert(!params::servicePendingWrites() && params::writesPending());
    assert(!calibration::saveToNVS() && g_state.cal.persist_pending);
    assert(Preferences::begins == 0 && Preferences::writes == 0);

    // A tuner may change live RAM after a PARAM_SET. Persist only the queued intent.
    params::first = 99;
    g_state.control.armed = false;
    g_state.mtx_control->fail_next = 1;
    assert(!params::servicePendingWrites() && params::writesPending());
    assert(Preferences::begins == 0);
    g_state.mtx_cal->fail_next = 1;
    assert(!calibration::saveToNVS() && g_state.cal.persist_pending);
    assert(Preferences::begins == 0);
    servicePersistence();
    assert(Preferences::data["A"] == 4 && Preferences::data["B"] == 5);
    assert(params::first == 99 && !params::writesPending());
    assert(!g_state.cal.persist_pending && calibration::nvsFailCount() == 0);
    assert(Preferences::data["lvl_r"] == 0.25f);
    g_state.mtx_cal->fail_next = 1;
    assert(storage(1) == MAV_RESULT_TEMPORARILY_REJECTED);
    assert(!params::saveAllPending() && !g_state.cal.persist_pending);

    // A newer disarmed write replaces its older pending request.
    g_state.control.armed = true;
    assert(params::set("A", 6));
    g_state.control.armed = false;
    assert(params::set("A", 7, &saved, &deferred) && saved && !deferred);
    assert(!params::writesPending() && Preferences::data["A"] == 7);
    const unsigned unchanged = Preferences::writes;
    assert(params::set("A", 7, &saved) && saved && Preferences::writes == unchanged);

    // Queued bulk saves remain pending and truthful until disarm.
    g_state.control.armed = true;
    const unsigned beforeBulk = Preferences::begins;
    assert(storage(1) == MAV_RESULT_ACCEPTED);
    assert(status.back() == "Params save queued until disarmed");
    assert(!params::serviceSaveAll() && params::saveAllPending());
    servicePersistence();
    assert(Preferences::begins == beforeBulk);
    g_state.control.armed = false;
    g_state.mtx_cal->fail_next = 1;
    servicePersistence();
    assert(params::saveAllPending() && g_state.cal.persist_pending);
    assert(Preferences::begins == beforeBulk);
    servicePersistence();
    assert(!params::saveAllPending() && status.back() == "Params saved to flash");

    // A busy calibration snapshot retains its request without claiming success.
    g_state.cal.persist_pending = true;
    g_state.mtx_cal->fail_next = 1;
    assert(!calibration::saveToNVS() && g_state.cal.persist_pending);
    assert(calibration::saveToNVS() && !g_state.cal.persist_pending);

    g_state.control.armed = true;
    assert(params::set("A", 8));
    g_state.control.armed = false;
    Preferences::fail_write = true;
    status.clear();
    servicePersistence();
    assert(!params::writesPending() && Preferences::data["A"] == 7);
    assert(status.back() == "PARAM SAVE FAILED - queued changes lost");
    const unsigned failed = Preferences::begins;
    servicePersistence();
    assert(Preferences::begins == failed);
    params::requestSaveAll();
    servicePersistence();
    assert(!params::saveAllPending() && status.back().find("SAVE FAILED") == 0);
    Preferences::fail_write = false;

    Preferences::fail_open = true;
    assert(params::set("A", 9, &saved, &deferred) && !saved && !deferred);
    g_state.cal.persist_pending = true;
    assert(calibration::saveToNVS() && calibration::nvsFailCount() == 1);
    Preferences::fail_open = false;

    // Reset supersedes queued values, so a later flush cannot undo the reset.
    g_state.control.armed = true;
    assert(params::set("A", 10));
    g_state.control.armed = false;
    assert(storage(2) == MAV_RESULT_ACCEPTED);
    assert(!params::writesPending() && Preferences::data["A"] == 1);
    // The production reset must update RAM and the next boot's stored gains.
    assert(g_params.depth_p == DEF_DEPTH_P && Preferences::data.at("DEPTH_P") == DEF_DEPTH_P);
    assert(g_params.depth_i == DEF_DEPTH_I && Preferences::data.at("DEPTH_I") == DEF_DEPTH_I);
    assert(g_params.depth_d == DEF_DEPTH_D && Preferences::data.at("DEPTH_D") == DEF_DEPTH_D);
    assert(g_params.atune_axes == 15 && Preferences::data.at("ATUNE_AXES") == 15);
    assert(params::set("ATUNE_AXES", 9) && Preferences::data.at("ATUNE_AXES") == 9);
    assert(!params::set("ATUNE_AXES", 1.5f) && g_params.atune_axes == 9);
    const unsigned writes_before_invalid = Preferences::writes;
    assert(!params::set("A", NAN) && !params::set("A", INFINITY));
    params::s_table[0].name = "RPM_KP";
    assert(!params::set("RPM_KP", 5.1f));
    assert(!params::set("RPM_KP", -1));
    assert(params::first == 1 && Preferences::writes == writes_before_invalid);
    assert(params::set("RPM_KP", .7f));
    assert(params::first == .7f);
    params::s_table[0].name = "A";
    assert(params::storedValue("RPM_MAX", 0, 3600) == 3600);
    assert(params::storedValue("RPM_FILT", NAN, .3f) == .3f);
    assert(params::storedValue("RPM_KP", .8f, .6f) == .8f);
    assert(params::invalidStoredCount() == 2);
#ifdef SROT_ICM_CONTROL
    assert(g_params.ctrl_trace == 0 && !params::set("CTRL_TRACE", .5f));
    assert(params::set("CTRL_TRACE", 1) && Preferences::data.at("CTRL_TRACE") == 1);
    assert(g_params.atc_acc_roll == DEF_ATC_ACC_R_MAX);
    assert(!params::set("ATC_ACC_R_MAX", 0) && !params::set("ATC_ACC_P_MAX", 721));
    assert(!params::set("ATC_ACC_Y_MAX", NAN));
    assert(params::set("ATC_ACC_R_MAX", 45, &saved, &deferred) && saved && !deferred);
    assert(g_params.atc_acc_roll == 45 && Preferences::data["ATC_ACC_R_MAX"] == 45);
    assert(g_params.atc_acc_yaw == DEF_ATC_ACC_Y_MAX);
    assert(params::storedValue("ATC_ACC_P_MAX", NAN, DEF_ATC_ACC_MAX) == DEF_ATC_ACC_MAX);
    assert(params::storedValue("ATC_ACC_Y_MAX", 90, DEF_ATC_ACC_MAX) == 90);
    assert(g_params.rat_rll_smax == DEF_ICM_RATE_SMAX && g_params.rat_pit_smax == DEF_ICM_RATE_SMAX &&
           g_params.rat_yaw_smax == DEF_ICM_RATE_SMAX);
    assert(g_params.rat_rll_pdmx == DEF_ICM_RATE_PDMX && g_params.rat_pit_pdmx == DEF_ICM_RATE_PDMX &&
           g_params.rat_yaw_pdmx == DEF_ICM_RATE_YAW_PDMX);
    assert(!params::set("ATC_RAT_RLL_SMAX",-1) && !params::set("ATC_RAT_PIT_SMAX",201));
    assert(!params::set("ATC_RAT_YAW_PDMX",1.1f) && !params::set("ATC_RAT_RLL_PDMX",NAN));
    assert(params::set("ATC_RAT_YAW_SMAX",12.5f,&saved,&deferred) && saved && !deferred);
    assert(g_params.rat_yaw_smax == 12.5f && Preferences::data["atc_yaw_smax"] == 12.5f);
    assert(params::set("ATC_RAT_RLL_PDMX",.4f,&saved,&deferred) && saved && !deferred);
    assert(g_params.rat_rll_pdmx == .4f && Preferences::data["atc_rll_pdmx"] == .4f);
    assert(params::storedValue("ATC_RAT_RLL_PDMX",INFINITY,0) == 0);
#endif
    puts("persistence: armed deferral, exact/latest values, unlocked saves, lock retries and failures PASS");
}
