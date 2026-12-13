#pragma once
#include <stdint.h>

namespace inertial {
struct ReferenceCheck {
    enum Result : uint8_t { None, Old, History, Gravity, Rate, Error, Accepted };
    Result result = None;
    uint32_t ageUs = 0;
};
} // namespace inertial
