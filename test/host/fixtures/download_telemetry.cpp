// The stream scheduler during a parameter download (issue #53).
//
// The production block is extracted from comms/mav_stream.cpp at build time (the runner
// writes download_telemetry_block.inc). Every send it calls is a recorder here, so the test
// reads which messages leave while a GCS is downloading the parameter list.
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace mav_commands {
static bool g_download = false;
bool paramDownloadActive() { return g_download; }
}  // namespace mav_commands

static std::vector<std::string> g_sent;

struct Snap {
    bool  pm1_present = true, pm2_present = true;
    float pm1 = 14.7f, pm2 = 1.35f, curr = 0.0f;
};

static bool sendHeartbeat(const Snap&) { g_sent.push_back("HB"); return true; }
static void sendEscStatus(const Snap&, uint32_t) { g_sent.push_back("ESC"); }
static bool sendAttitude(const Snap&, uint32_t) { g_sent.push_back("ATT"); return true; }
static bool sendSysStatus(const Snap&) { g_sent.push_back("SYS"); return true; }
static bool sendVfrHud(const Snap&) { g_sent.push_back("HUD"); return true; }
static void sendBattery(uint8_t, float, float) { g_sent.push_back("BAT"); }
static void sendBatteries(const Snap&) { g_sent.push_back("BAT"); }
static void sendScaledImu(const Snap&, uint32_t) { g_sent.push_back("IMU"); }
static void servicePressure(const Snap&, uint32_t now, uint16_t interval, uint32_t& last) {
    if (interval && now - last >= interval) { g_sent.push_back("PRS"); last = now; }
}

// One scheduler pass. The intervals are the mission-relevant rates the firmware uses.
static void schedule(Snap& s, uint32_t now) {
    static uint32_t t_hb = 0, t_sys = 0, t_att = 0, t_imu = 0, t_prs = 0, t_hud = 0,
                    t_bat = 0, t_esc = 0;
    const uint16_t iv_hb = 1000, iv_sys = 1000, iv_att = 100, iv_imu = 100, iv_prs = 1000,
                   iv_hud = 200, iv_bat = 1000, iv_esc = 200;
#include "download_telemetry_block.inc"
}

static int failures = 0;
static void expect(bool ok, const char* what) {
    if (!ok) { std::printf("  missing during download: %s\n", what); ++failures; }
}
static bool sentDuring(const char* tag) {
    for (const auto& m : g_sent) if (m == tag) return true;
    return false;
}

int main() {
    Snap s;
    // A download in progress: the mission inputs must still leave on their own rates.
    mav_commands::g_download = true;
    uint32_t t_hb_unused = 0; (void)t_hb_unused;
    for (uint32_t now = 0; now <= 3000; now += 10) schedule(s, now);
    expect(sentDuring("SYS"), "SYS_STATUS (baro and leak health)");
    expect(sentDuring("HUD"), "VFR_HUD (depth)");
    expect(sentDuring("BAT"), "BATTERY_STATUS");
    expect(sentDuring("PRS"), "SCALED_PRESSURE2 (depth)");
    expect(sentDuring("ATT"), "ATTITUDE");
    expect(sentDuring("ESC"), "ESC_STATUS");
    // Not a mission input, and the one a download is allowed to hold back.
    if (sentDuring("IMU")) { std::printf("  SCALED_IMU2 sent during download\n"); ++failures; }

    // Without a download the same pass sends the same mission inputs.
    g_sent.clear();
    mav_commands::g_download = false;
    Snap s2;
    for (uint32_t now = 0; now <= 3000; now += 10) schedule(s2, now);
    expect(sentDuring("SYS") && sentDuring("PRS") && sentDuring("ATT"),
           "the normal path (SYS, pressure, attitude)");

    if (failures) { std::printf("download_telemetry: FAIL\n"); return 1; }
    std::printf("download_telemetry: PASS\n");
    return 0;
}
