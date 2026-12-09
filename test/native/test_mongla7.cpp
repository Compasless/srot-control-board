// FRAME 3, the seven-thruster hull, against the CAD numbers it was written from.
//
// frames.h holds the geometry in the firmware's body frame. This file holds the
// same seven action lines as the STEP exported them (x across, y up, z along)
// and the map between the two frames, and requires the two to produce the same
// wrench matrix. A transcription slip or a wrong sign in the map fails here,
// before it is a hull that rolls when asked to sway.
#include "control/allocator.h"
#include <cmath>
#include <cstdio>

using namespace allocator;

static int g_fail = 0;
static void check(bool ok, const char* what) {
    std::printf("  %s  %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) g_fail = 1;
}

// Mongla.step, sha256 8ca3353b...30275b0, metres from the hull axis at
// mid-length, in the STEP's own axes. Order: this frame's output order.
// `flip` is -1 where frames.h states the thrust axis opposite to the STEP's
// positive direction (the laterals: +X starboard here is -x there).
struct Step { const char* name; double p[3]; double a[3]; double flip; };
static const Step STEP[7] = {
    { "lateral_b",  {  0.008350, -0.001061, -0.175699 }, { 1, 0, 0 }, -1 },
    { "lateral_a",  {  0.008350, -0.001061,  0.177358 }, { 1, 0, 0 }, -1 },
    { "vertical_b", {  0.0,       0.007450, -0.260500 }, { 0, 1, 0 },  1 },
    { "vertical_a", {  0.0,       0.007450,  0.258500 }, { 0, 1, 0 },  1 },
    { "axial",      {  0.0,       0.0,       0.323550 }, { 0, 0, 1 },  1 },
    { "roll_a",     { -0.115941,  0.005482,  0.001383 }, { 0, 1, 0 },  1 },
    { "roll_b",     {  0.115571,  0.005802,  0.002222 }, { 0, 1, 0 },  1 },
};

// X = -x, Y = z, Z = y. A rotation (determinant +1), so a moment maps as a vector.
static void toBody(const double s[3], double b[3]) { b[0] = -s[0]; b[1] = s[2]; b[2] = s[1]; }

static void expectedColumn(int j, double w[AX_COUNT]) {
    const Step& t = STEP[j];
    const double m[3] = { t.p[1]*t.a[2] - t.p[2]*t.a[1],
                          t.p[2]*t.a[0] - t.p[0]*t.a[2],
                          t.p[0]*t.a[1] - t.p[1]*t.a[0] };
    double f[3], mb[3];
    toBody(t.a, f); toBody(m, mb);
    w[AX_SWAY] = t.flip*f[0];  w[AX_SURGE] = t.flip*f[1]; w[AX_HEAVE] = t.flip*f[2];
    w[AX_PITCH] = t.flip*mb[0]; w[AX_ROLL] = t.flip*mb[1]; w[AX_YAW] = t.flip*mb[2];
}

static int rankOf(double a[AX_COUNT][8], int cols) {
    int rank = 0;
    for (int c = 0; c < cols && rank < AX_COUNT; ++c) {
        int piv = rank;
        for (int r = rank; r < AX_COUNT; ++r) if (std::fabs(a[r][c]) > std::fabs(a[piv][c])) piv = r;
        if (std::fabs(a[piv][c]) < 1e-9) continue;
        for (int k = 0; k < cols; ++k) std::swap(a[rank][k], a[piv][k]);
        for (int r = 0; r < AX_COUNT; ++r) {
            if (r == rank) continue;
            const double f = a[r][c] / a[rank][c];
            for (int k = 0; k < cols; ++k) a[r][k] -= f * a[rank][k];
        }
        ++rank;
    }
    return rank;
}

static int rankWithout(int skip) {
    double a[AX_COUNT][8] = {};
    int nc = 0;
    for (int j = 0; j < 7; ++j) {
        if (j == skip) continue;
        float w[AX_COUNT];
        thrusterWrench(j, w);
        for (int i = 0; i < AX_COUNT; ++i) a[i][nc] = w[i];
        ++nc;
    }
    return rankOf(a, nc);
}

int main() {
    std::printf("FRAME 3 (mongla7): the final hull\n");
    check(begin(frames::CLASS_MONGLA7), "begin(CLASS_MONGLA7) succeeds");
    check(thrusterCount() == 7, "seven thrusters");
    check(unactuatedMask() == 0, "all six axes actuated");
    check(frames::selectable(3.0f) && !frames::selectable(3.5f) && frames::selectable(4.0f)
          && !frames::selectable(5.0f) && !frames::selectable(0.0f), "FRAME_CLASS 3 and 4 are selectable");

    bool same = true;
    for (int j = 0; j < 7; ++j) {
        float w[AX_COUNT]; double e[AX_COUNT];
        thrusterWrench(j, w); expectedColumn(j, e);
        for (int i = 0; i < AX_COUNT; ++i)
            if (std::fabs(w[i] - e[i]) > 2e-6) {
                std::printf("        %s %s: table %.6f, STEP %.6f\n",
                            STEP[j].name, AXIS_NAME[i], (double)w[i], e[i]);
                same = false;
            }
    }
    check(same, "every column equals the STEP action line mapped X=-x, Y=z, Z=y");

    std::printf("        authority: sway %.4f surge %.4f heave %.4f pitch %.4f roll %.4f yaw %.4f\n",
                (double)authority(AX_SWAY), (double)authority(AX_SURGE), (double)authority(AX_HEAVE),
                (double)authority(AX_PITCH), (double)authority(AX_ROLL), (double)authority(AX_YAW));
    check(std::fabs(authority(AX_SURGE) - 1.0f) < 1e-5f, "surge is the axial unit alone: authority 1");

    // One axis asked, one axis produced. The lateral hubs' 1.061 mm drop makes
    // sway carry roll; the allocation must cancel it with the roll pair.
    bool pure = true;
    for (int k = 0; k < AX_COUNT; ++k) {
        float d[AX_COUNT] = {0}, u[ALLOC_MAX_THRUSTERS], w[AX_COUNT];
        d[k] = 1.0f;
        const Result r = allocate(d, PRIO_UNIFORM, u);
        achieved(u, w);
        if (!r.ok || r.refused_mask) pure = false;
        for (int i = 0; i < AX_COUNT; ++i) {
            const float want = (i == k) ? authority(k) : 0.0f;
            if (std::fabs(w[i] - want) > 2e-5f) {
                std::printf("        demand %s leaks %.6f into %s\n", AXIS_NAME[k], (double)(w[i]-want), AXIS_NAME[i]);
                pure = false;
            }
        }
    }
    check(pure, "a full demand on one axis produces that axis and nothing else");

    // Any demand: within the outputs' range, and the wrench keeps its direction.
    const float grid[] = { -1.f, -.5f, 0.f, .5f, 1.f };
    int count = 0; bool bounded = true, straight = true, noworse = true;
    for (float sw : grid) for (float su : grid) for (float h : grid)
    for (float p : grid) for (float ro : grid) for (float y : grid) {
        const float d[AX_COUNT] = { sw, su, h, p, ro, y };
        float u[ALLOC_MAX_THRUSTERS], w[AX_COUNT];
        const Result r = allocate(d, PRIO_UNIFORM, u);
        if (!r.ok || r.refused_mask || u[7] != 0.f) bounded = false;
        float peak = 0, mn = 0;
        for (int j = 0; j < 7; ++j) { if (!(std::fabs(u[j]) <= 1.0f)) bounded = false; peak = std::fmax(peak, std::fabs(u[j])); }
        achieved(u, w);
        for (int k = 0; k < AX_COUNT; ++k)
            if (std::fabs(w[k] - r.scale_attitude * authority(k) * d[k]) > 5e-5f) straight = false;
        // Scaled down only when something is at its limit.
        (void)mn;
        if (r.scale_attitude < 0.9999f && peak < 0.999f) noworse = false;
        ++count;
    }
    std::printf("        %d demands swept\n", count);
    check(bounded, "every output stays within -1..1, and output 8 stays at zero");
    check(straight, "the achieved wrench is the demand scaled, never turned");
    check(noworse, "a demand is scaled down only when a thruster is at its limit");

    check(rankWithout(-1) == 6, "seven thrusters -> rank 6");
    const int lose[7] = { 5, 5, 6, 6, 5, 6, 6 };
    bool losses = true;
    for (int j = 0; j < 7; ++j) {
        const int r = rankWithout(j);
        std::printf("        drop %-10s -> rank %d%s\n", STEP[j].name, r, r < 6 ? "  <- an axis is lost" : "");
        if (r != lose[j]) losses = false;
    }
    check(losses, "any one vertical or roll unit can be lost; a lateral or the axial costs an axis");

    std::printf(g_fail ? "FAIL\n" : "PASS\n");
    return g_fail;
}
