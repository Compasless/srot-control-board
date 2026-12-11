#pragma once

#include "espnow_proto.h"

namespace hull_pressure_gauge {

constexpr char PARAM_NAME[] = "HULL_REF_KPA";
constexpr float CAPTURE_AMBIENT = -1.0f;

constexpr float absoluteKpa(uint16_t pressure_dhpa) {
    return pressure_dhpa / 100.0f;
}

constexpr bool validReference(float reference_kpa) {
    return reference_kpa >= absoluteKpa(ESPNOW_HULL_PRESSURE_MIN) &&
           reference_kpa <= absoluteKpa(ESPNOW_HULL_PRESSURE_MAX);
}

// Call with fresh pressure and a valid reference. Round the difference to
// 0.1 kPa symmetrically so small fluctuations about zero never read "-0.0".
inline int deltaTenthsKpa(uint16_t pressure_dhpa, float reference_kpa) {
    const int reference_dhpa = (int)(reference_kpa * 100.0f + 0.5f);
    const int delta_dhpa = (int)pressure_dhpa - reference_dhpa;
    return (delta_dhpa + (delta_dhpa < 0 ? -5 : 5)) / 10;
}

}  // namespace hull_pressure_gauge
