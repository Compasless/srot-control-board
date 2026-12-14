// Independent action-line check from the 2026-12-09 Assembly 1 native Z-up STEP.
// SHA256 f947be434bc84200dd214a625ea2cc0a1c96b466654cc0ec1afe4819da369d26.
#include "control/allocator.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <limits>
#include <initializer_list>

using namespace allocator;
static const double hubs[7][3] = {
    {-19.693, 256.678, 29.118}, {-11.343, 171.877, 20.607},
    {-11.343,-181.180, 20.607}, {-19.693,-262.322, 29.118},
    {-19.693,-327.372, 21.668}, { 95.878,  -6.044, 27.470},
    {-135.634, -5.205, 27.150}
};
static const double datum[3] = {-19.693, -3.822, 21.668};
static const int force_axis[7] = {2, 0, 0, 2, 1, 2, 2};

int main() {
    static_assert(frames::CLASS_MONGLA == 4 && frames::CLASS_MONGLA7 == 3, "stable frame IDs");
    assert(std::strcmp(frames::get(4)->name, "mongla") == 0);
    assert(std::strcmp(frames::get(3)->name, "mongla7") == 0);
    assert(begin(frames::CLASS_MONGLA));
    assert(thrusterCount() == 7 && unactuatedMask() == 0);
    for (int j = 0; j < AX_COUNT; ++j)
        std::printf("%s authority %.6f\n", AXIS_NAME[j], (double)authority(j));
    assert(frames::get(4)->yaw_sign == -1);
    for (float invalid : {NAN, INFINITY, -INFINITY, 1e30f, -1.f, 3.5f, 5.f})
        assert(!frames::selectable(invalid));
    for (int m = 0; m < 7; ++m) {
        double r[3], a[3] = {};
        for (int j = 0; j < 3; ++j) r[j] = (hubs[m][j] - datum[j]) / 1000.0;
        a[force_axis[m]] = 1;
        const double expected[6] = {a[0], a[1], a[2],
            r[1]*a[2] - r[2]*a[1], r[2]*a[0] - r[0]*a[2], r[0]*a[1] - r[1]*a[0]};
        float w[6]; thrusterWrench(m, w);
        for (int j = 0; j < 6; ++j) assert(std::fabs(w[j] - expected[j]) < 2e-7);
    }
    // Both policies must preserve their declared group scaling over mixed demands.
    const float grid[] = {-1.f, -.5f, 0.f, .5f, 1.f};
    unsigned cases = 0;
    for (int policy : {PRIO_UNIFORM, PRIO_ATTITUDE})
    for (float sw : grid) for (float su : grid) for (float h : grid)
    for (float p : grid) for (float r : grid) for (float y : grid) {
        const float d[6] = {sw, su, h, p, r, y};
        float u[8], w[6];
        const auto result = allocate(d, policy, u);
        assert(result.ok && !result.refused_mask && u[7] == 0);
        for (float v : u) assert(std::isfinite(v) && std::fabs(v) <= 1.000001f);
        achieved(u, w);
        for (int j = 0; j < 6; ++j) {
            const float scale = j < 3 ? result.scale_translation : result.scale_attitude;
            assert(std::fabs(w[j] - d[j]*authority(j)*scale) < 5e-5f);
        }
        ++cases;
    }
    float d[6] = {0,0,1,0,0,0}, u[8];
    assert(allocate(d, PRIO_UNIFORM, u).ok);
    for (int m : {0,3,5,6}) assert(u[m] > 0);
    assert(std::fabs(authority(AX_SURGE) - 1) < 1e-6);
    d[0] = std::numeric_limits<float>::quiet_NaN();
    const auto invalid = allocate(d, PRIO_UNIFORM, u);
    assert(invalid.ok && invalid.refused_mask == (1u << AX_SWAY));
    float w[6]; achieved(u, w);
    for (float v : u) assert(std::isfinite(v));
    assert(std::fabs(w[AX_SWAY]) < 1e-6f);
    assert(std::fabs(w[AX_HEAVE] - authority(AX_HEAVE)) < 2e-5f);
    std::printf("mongla: CAD hub/action lines, six axes, roll-pair heave, %u mixed allocations, invalid inputs PASS\n", cases);
}
