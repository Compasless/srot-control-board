#include <atomic>
#include <cassert>
#include <cstdio>
#include "comms/params.h"
#include "config.h"
#include "comms/mav_commands.h"
Params g_params{};
namespace mav_commands {
#include "companion_link.inc"
}
int main() {
    using namespace mav_commands;
    g_params.fs_gcs_sysid = 255; g_params.fs_gcs_compid = 191;
    host_millis = 100;
    assert(!gcsLinkOk() && !companionLost() && !companionLinkOk());
    assert(companionSource(255, 191) && !companionSource(255, 190));
    stampLink(s_gcs_last_ms, s_gcs_seen, 100);
    stampLink(s_companion_last_ms, s_companion_seen, 100);
    host_millis += GCS_FAILSAFE_MS;
    stampLink(s_gcs_last_ms, s_gcs_seen, host_millis);
    assert(gcsLinkOk() && companionLost() && !companionLinkOk());
    stampLink(s_companion_last_ms, s_companion_seen, host_millis + 1);
    assert(!companionLost() && companionLinkOk());
    stampLink(s_companion_last_ms, s_companion_seen, 100);
    assert(s_companion_last_ms.load() == host_millis + 1);
    g_params.fs_gcs_compid = 0;
    assert(companionSource(255, 190) && !companionSource(254, 190));
    g_params.fs_gcs_sysid = 0;
    host_millis += GCS_FAILSAFE_MS + 1;
    assert(!companionConfigured() && !companionSource(255, 191) && !companionLost());
    g_params.fs_gcs_sysid = 255; g_params.fs_gcs_compid = 191;
    s_companion_seen.store(false);
    stampLink(s_companion_last_ms, s_companion_seen, UINT32_MAX - 100);
    host_millis = 100;
    assert(!companionLost());
    host_millis += GCS_FAILSAFE_MS;
    assert(companionLost());
    puts("companion_link: identity, wildcard, disabled tracking, seen/lost, receive ordering and clock wrap");
}
