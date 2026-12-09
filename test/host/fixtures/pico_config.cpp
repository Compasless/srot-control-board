#include <cassert>
#include <cstdio>
#include <cstddef>
#include "rpm_config_validation.h"

static int s_mtx = 0;
static void mutex_enter_blocking(int* depth) { assert((*depth)++ == 0); }
static void mutex_exit(int* depth) { assert(--(*depth) == 0); }
static float g_rpm_kp=0, g_rpm_ki=0, g_rpm_ff_a=0, g_rpm_idle=0, g_rpm_filt=0;
static float g_rpm_slew=0, g_rpm_max=1, g_rpm_spin_min=0, g_rpm_min_target=0;
static uint8_t g_rpm_loop=0, s_desired_bidir=0;
#include "pico_config_accept.inc"

static void apply() {
    mutex_enter_blocking(&s_mtx);
#include "pico_config_apply.inc"
    mutex_exit(&s_mtx);
}

int main() {
    tl_cfg_t cfg{};
    cfg.magic0=TL_MAGIC_CFG_0; cfg.magic1=TL_MAGIC_CFG_1;
    cfg.kp=.6f; cfg.ki=.02f; cfg.ff_a=.000278f; cfg.max_rpm=3600;
    cfg.filt=.3f; cfg.slew=.1f; cfg.loop_mode=1; cfg.dshot_bidir=1;
    cfg.spin_min=.15f; cfg.min_target_rpm=30;
    cfg.crc=tl_cfg_crc(&cfg);
    assert(rpm_config_valid(cfg));
    acceptConfig(cfg);
    assert(s_config_pending && g_rpm_kp==0 && g_rpm_loop==0);
    apply();
    assert(!s_config_pending && g_rpm_kp==cfg.kp && g_rpm_ki==cfg.ki);
    assert(g_rpm_max==cfg.max_rpm && g_rpm_ff_a==cfg.ff_a && g_rpm_idle==cfg.idle_rpm);
    assert(g_rpm_filt==cfg.filt && g_rpm_slew==cfg.slew && g_rpm_loop==1 && s_desired_bidir==1);
    assert(g_rpm_spin_min==cfg.spin_min && g_rpm_min_target==cfg.min_target_rpm);

    const size_t offsets[] = {offsetof(tl_cfg_t,kp),offsetof(tl_cfg_t,ki),offsetof(tl_cfg_t,ff_a),
        offsetof(tl_cfg_t,idle_rpm),offsetof(tl_cfg_t,max_rpm),offsetof(tl_cfg_t,filt),
        offsetof(tl_cfg_t,slew),offsetof(tl_cfg_t,spin_min),offsetof(tl_cfg_t,min_target_rpm)};
    unsigned rejected=0;
    for (size_t offset : offsets) {
        for (float value : {NAN, INFINITY, -INFINITY, -1.0f, 100000.0f}) {
            auto invalid=cfg;
            memcpy(reinterpret_cast<uint8_t*>(&invalid)+offset,&value,sizeof(value));
            invalid.crc=tl_cfg_crc(&invalid);
            acceptConfig(invalid);
            assert(s_config_rejected==++rejected && !s_config_pending);
            apply();
            assert(g_rpm_kp==cfg.kp && g_rpm_max==cfg.max_rpm);
        }
    }
    for (const char* name : {"RPM_LOOP","DSHOT_BIDIR"}) {
        assert(rpm_parameter_valid(name,0) && rpm_parameter_valid(name,1));
        assert(!rpm_parameter_valid(name,.5f) && !rpm_parameter_valid(name,2));
    }
    auto invalid=cfg;
    invalid.loop_mode=2; invalid.crc=tl_cfg_crc(&invalid);
    acceptConfig(invalid); assert(s_config_rejected==++rejected);
    invalid=cfg; invalid.dshot_bidir=2; invalid.crc=tl_cfg_crc(&invalid);
    acceptConfig(invalid); assert(s_config_rejected==++rejected);
    invalid=cfg; invalid.crc^=1;
    acceptConfig(invalid); assert(s_config_rejected==++rejected);
    // A rejected packet cannot overwrite a valid pending snapshot.
    cfg.kp=.8f; cfg.crc=tl_cfg_crc(&cfg);
    acceptConfig(cfg); acceptConfig(invalid);
    assert(s_config_rejected==++rejected);
    apply(); assert(g_rpm_kp==.8f);
    cfg.kp=.9f; cfg.crc=tl_cfg_crc(&cfg); acceptConfig(cfg);
    cfg.kp=1.0f; cfg.crc=tl_cfg_crc(&cfg); acceptConfig(cfg);
    apply(); assert(g_rpm_kp==1.0f && s_mtx==0);
    puts("Pico config: finite bounds, CRC rejection, coherent apply and newest valid pending snapshot PASS");
}
