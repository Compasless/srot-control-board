#include <cassert>
#include <cstdio>
#include "Preferences.h"
#include "state_types.h"
#include "control/allocator.h"
#include "control/mixer.h"
#include "control/calibration.h"
#include "comms/params.h"
#include "thruster_link_proto.h"
#include "lora_telem_proto.h"
#include "drivers/thruster_link.h"
SystemState g_state;
Params g_params{};
namespace mav_stream { void queueStatusText(uint8_t, const char*) {} }
namespace params { bool persistenceAllowed() { return !g_state.control.armed; } }
namespace thruster_link {
static uint8_t s_seq = 0;
static struct {
    int room = 100;
    std::vector<uint8_t> bytes;
    int availableForWrite() const { return room; }
    void write(const uint8_t* data, size_t count) { bytes.assign(data, data + count); }
} s_uart;
#include "torpedo_send.inc"
}
static uint32_t s_nospin_ms[8]{};
static float s_integ[8]{}, s_prev_lvl[8]{};
static bool s_rpm_new[8]{};
static const float g_rpm_min_target = 30, g_rpm_idle = 900;
static uint32_t micros() { return 1000000; }
static float rpmLevel(int, int16_t, uint32_t) { return .2f; }
static int16_t levelToDshotRaw(float) { return 1249; }

static bool radioRpm() {
    LoraTelem t{};
    LoraSlow slow{};
    const bool slow_slot = true;
#include "torpedo_radio.inc"
    assert(slow.rpm[7] == 0);
    return (t.flags & LT_FLAG_THR_LINK) != 0;
}

static void picoOutput(bool armed, bool rpm_mode, bool beeping, bool starting, uint8_t active_mask) {
    int16_t cmd[8] = {1500,1048,1500,1500,1500,1500,1500,0};
    for (int m = 0; m < 8; ++m) { s_integ[m] = .4f; s_prev_lvl[m] = .3f; }
#include "torpedo_pico.inc"
    assert(rv[7] == 0 && dr[7] == 0 && s_integ[7] == 0 && s_prev_lvl[7] == 0);
    if (active_mask == 0) for (int v : rv) assert(v == 0);
    else {
        assert(rv[0] == (beeping ? -1 : !armed ? 0 : starting ? 0 : rpm_mode ? 1249 : 1500));
        if (armed && !beeping && !rpm_mode) assert(rv[1] == 0 && dr[1] == 0);
    }
}

int main() {
    g_state.initMutexes();
    mixer::selectFrame(frames::CLASS_TORPEDO7);
    assert(mixer::activeFrameClass() == 4 && mixer::activeOutputMask() == 0x7f);
    host_millis = 100;
    auto& thr = g_state.thrusters;
    thr.link_ok = true;
    thr.pico_tlm_stamp_ms = 100;
    for (int i = 0; i < 7; ++i) {
        thr.esc_status[i] = TL_ST_DIR_TRACKED | TL_ST_DIR_KNOWN;
        thr.rpm_stamp_ms[i] = 100;
        thr.rpm[i] = -100;
    }
    assert(radioRpm());
    thr.esc_status[0] = TL_ST_DIR_TRACKED;
    assert(!radioRpm());
    thr.esc_status[0] |= TL_ST_DIR_KNOWN;
    host_millis = 150;
    assert(!radioRpm());
    host_millis = 100;
    thr.link_ok = false;
    assert(!radioRpm());
    thr.link_ok = true;
    float u[8], w[6];
    for (int axis = 0; axis < 6; ++axis) for (float sign : {-1.f, 1.f}) {
        float demand[6]{}; demand[axis] = .5f * sign;
        mixer::mix(demand[0], demand[1], demand[2], demand[3], demand[4], demand[5], u);
        allocator::achieved(u, w);
        const int ax[] = {allocator::AX_ROLL, allocator::AX_PITCH, allocator::AX_YAW,
                          allocator::AX_HEAVE, allocator::AX_SURGE, allocator::AX_SWAY};
        for (int k = 0; k < 6; ++k) {
            const float expected = k == ax[axis] ? .5f*sign*allocator::authority(k)*(axis == 2 ? -1 : 1) : 0;
            assert(fabsf(w[k] - expected) < 2e-5f);
        }
        assert(u[7] == 0);
        if (axis == 2) assert(u[1]*sign > 0 && u[2]*sign < 0);
        if (axis == 0) assert(u[5]*sign < 0 && u[6]*sign > 0);
        if (axis == 1) assert(u[0]*sign > 0 && u[3]*sign < 0);
        if (axis == 4) assert(u[4]*sign > 0);
    }
    float roll, pitch, yaw;
    mixer::motorAngular(1, roll, pitch, yaw); assert(yaw > 0);
    mixer::motorAngular(2, roll, pitch, yaw); assert(yaw < 0);
    mixer::motorAngular(4, roll, pitch, yaw); assert(roll == 0 && pitch == 0 && yaw == 0);
    int8_t dir[8] = {1,1,1,1,1,1,1,1}; int16_t out[8];
    g_params.mot_spin_arm = .6f;
    for (float& value : u) value = 0;
    mixer::toDshot(u, dir, true, out);
    assert(out[0] > 1048 && out[7] == 0);
    mixer::toDshot(u, dir, false, out);
    for (int value : out) assert(value == 0);
    {
        const bool armed = true;
        bool testing = true;
        float nrm[8];
        for (int m = 0; m < 8; ++m) { out[m] = 1500; nrm[m] = .5f; }
#include "torpedo_backend.inc"
        assert(testing && out[0] == 1500 && out[7] == 0 && nrm[7] == 0);
    }
    for (bool armed : {false,true}) for (bool rpm : {false,true})
    for (bool beep : {false,true}) for (bool starting : {false,true}) {
        picoOutput(armed, rpm, beep, starting, 0x7f);
        picoOutput(armed, rpm, beep, starting, 0);
    }
    tl_cmd_t command{}; command.active_mask = 0x7f; command.crc = tl_cmd_crc(&command);
    command.active_mask = 0xff; assert(command.crc != tl_cmd_crc(&command));
    assert(TL_PROTOCOL_REV == 3 && sizeof(command) == 23);
    thruster_link::send(out, true, false, true, false, mixer::activeOutputMask(), false);
    assert(thruster_link::s_uart.bytes.size() == sizeof(tl_cmd_t));
    memcpy(&command, thruster_link::s_uart.bytes.data(), sizeof(command));
    assert(command.active_mask == 0x7f && command.crc == tl_cmd_crc(&command));
    // The optional reply counters must be requested without changing protocol 3.
    assert(TL_FLAG_ESC_STATS == 0x10);
    assert(command.flags == (TL_FLAG_ARMED | TL_FLAG_MODE_RPM | TL_FLAG_ESC_STATS | TL_FLAG_EDT));
    thruster_link::s_uart.room = sizeof(tl_cmd_t) - 1;
    thruster_link::s_uart.bytes.clear();
    thruster_link::send(out, true, false, false, false, 0x7f, true);
    assert(thruster_link::s_uart.bytes.empty());
    thruster_link::s_uart.room = sizeof(tl_cmd_t);
    thruster_link::send(out, false, false, false, false, 0x7f, true);
    memcpy(&command, thruster_link::s_uart.bytes.data(), sizeof(command));
    assert(command.flags == (TL_FLAG_ESC_STATS | TL_FLAG_EDT | TL_FLAG_ID_REQUEST));
    assert(command.crc == tl_cmd_crc(&command));
    // An old numbering's learned polarity cannot enter the new frame's direction bank.
    Preferences::data["mdir0"] = -1;
    g_params.frame_class = 4; calibration::loadFromNVS();
    assert(g_state.cal.motor_dir_frame == 4 && g_state.cal.motor_dir[0] == 1);
    g_state.cal.motor_dir[0] = -1; assert(calibration::saveToNVS());
    assert(Preferences::data["f4dir0"] == -1);
    Preferences::data["mdir0"] = 1;
    calibration::loadFromNVS(); assert(g_state.cal.motor_dir[0] == -1);
    g_params.frame_class = 3; calibration::loadFromNVS(); assert(g_state.cal.motor_dir[0] == 1);
    mixer::selectFrame(0); assert(mixer::activeOutputMask() == 0xff);
    puts("torpedo7: actual mixer signs, DShot idle exclusion, Pico raw/RPM/beep/startup mask, CRC, frame-scoped NVS PASS");
}
