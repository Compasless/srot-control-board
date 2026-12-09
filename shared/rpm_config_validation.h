#pragma once
#include <math.h>
#include <string.h>
#include "thruster_link_proto.h"

static inline bool rpm_parameter_valid(const char* name, float value) {
    if (!isfinite(value)) return false;
    static const struct { const char* name; float low, high; bool integer; } limits[] = {
        {"RPM_KP", 0, 5, false}, {"RPM_KI", 0, 1, false},
        {"RPM_FF_A", 0, 0.001f, false}, {"RPM_IDLE", 0, 1500, false},
        {"RPM_MAX", 1, 32000, false}, {"RPM_FILT", 0, 1, false},
        {"RPM_SLEW", 0, 1, false}, {"RPM_MIN_TGT", 0, 1000, false},
        {"MOT_SPIN_MIN", 0, 0.5f, false},
        {"RPM_LOOP", 0, 1, true}, {"DSHOT_BIDIR", 0, 1, true}
    };
    for (const auto& limit : limits) {
        if (strcmp(name, limit.name) == 0)
            return value >= limit.low && value <= limit.high &&
                   (!limit.integer || value == floorf(value));
    }
    return true;
}

static inline bool rpm_config_valid(const tl_cfg_t& cfg) {
    return rpm_parameter_valid("RPM_KP", cfg.kp) && rpm_parameter_valid("RPM_KI", cfg.ki) &&
           rpm_parameter_valid("RPM_FF_A", cfg.ff_a) && rpm_parameter_valid("RPM_IDLE", cfg.idle_rpm) &&
           rpm_parameter_valid("RPM_MAX", cfg.max_rpm) && rpm_parameter_valid("RPM_FILT", cfg.filt) &&
           rpm_parameter_valid("RPM_SLEW", cfg.slew) && rpm_parameter_valid("RPM_LOOP", cfg.loop_mode) &&
           rpm_parameter_valid("DSHOT_BIDIR", cfg.dshot_bidir) &&
           rpm_parameter_valid("MOT_SPIN_MIN", cfg.spin_min) &&
           rpm_parameter_valid("RPM_MIN_TGT", cfg.min_target_rpm);
}
