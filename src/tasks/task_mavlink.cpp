// =============================================================================
//  Task_MAVLink (Core 0) — MAVLink telemetry + command handling
//  P2: SROT-identity telemetry out; params/commands/manual-control in.
// =============================================================================

#include "tasks.h"
#include <math.h>
#include <nvs_flash.h>   // nvs_get_stats — NVS free-entry report at boot
#include "config.h"
#include "state_types.h"
#include "comms/mavlink_bridge.h"
#include "comms/mav_stream.h"
#include "comms/mav_commands.h"
#include "comms/params.h"       // defaultsWereReset() / nvsWasReformatted() boot notices
#include "drivers/bno085.h"     // calConfigOk() — is dynamic cal actually running?
#include "drivers/analog_mon.h" // voltMultLooksStale() — PM1_VMULT units-change warning

#ifdef SROT_ICM_USB_LOG
#if !defined(SROT_ICM_CONTROL) || !defined(SROT_ICM_VIBRATION_LOG) || !defined(SROT_USB_1MBAUD)
#error "SROT_ICM_USB_LOG requires the ICM controller, vibration logging and 1 Mbaud USB"
#endif
#include "drivers/sd_log.h"

static void sendIcmUsbLog(uint32_t now) {
    static constexpr unsigned batchSize = 3;
    static uint8_t payload[MAVLINK_MSG_TUNNEL_FIELD_PAYLOAD_LEN]{};
    static unsigned pending = 0;
    static uint32_t lastRpmMs = 0;
    static_assert(sd_log::ICM_MAGIC_SIZE + batchSize * sizeof(sd_log::IcmRecord) == sizeof(payload),
                  "ICM batch must fit the MAVLink TUNNEL payload");

    // Keep this lower priority than command replies and normal telemetry.
    // On UART backpressure keep one pending packet, then stop for this tick.
    for (unsigned frame = 0; frame < 3; ++frame) {
        if (!pending) {
            sd_log::IcmRecord records[batchSize];
            if (now - lastRpmMs >= 50) {
                StateLock lock(g_state.mtx_thrusters, 0);
                if (lock.ok()) {
                    records[pending++] = sd_log::rpmSnapshot(g_state.thrusters);
                    lastRpmMs = now;
                }
            }
            pending += sd_log::drainIcmUsb(records + pending, batchSize - pending);
            if (!pending) return;
            memcpy(payload, sd_log::ICM_MAGIC, sd_log::ICM_MAGIC_SIZE);
            memcpy(payload + sd_log::ICM_MAGIC_SIZE, records, pending * sizeof(records[0]));
            memset(payload + sd_log::ICM_MAGIC_SIZE + pending * sizeof(records[0]), 0,
                   (batchSize - pending) * sizeof(records[0]));
        }
        mavlink_message_t msg;
        // TUNNEL is outside the LoRa tap's message allowlist.
        mavlink_msg_tunnel_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &msg, 0, 0,
                               MAV_TUNNEL_PAYLOAD_TYPE_UNKNOWN,
                               sd_log::ICM_MAGIC_SIZE + pending * sizeof(sd_log::IcmRecord), payload);
        if (!mav::tx(msg)) return;
        pending = 0;
    }
}
#endif

#ifdef SROT_VISION_SPEED_BENCH
#include "comms/vision_speed_bench.h"
#ifdef SROT_FUSED_DISTANCE
#include "comms/sightings.h"
#include "control/movement.h"
#endif
#include <esp_timer.h>

static vision_speed_bench::Receiver s_speed_bench;
#ifdef SROT_DISTANCE_CONTROL
#include "comms/velocity_delivery.h"
static velocity_delivery::Mailbox<vision_speed_bench::Receiver> s_velocity_mailbox;

// Every pass, before anything that may be skipped: the newest accepted sample
// to the control snapshot, or next pass if the lock is busy.
static void deliverBenchVelocity() {
    if (!s_velocity_mailbox.pending()) return;
    StateLock lk(g_state.mtx_control, 0);
    s_velocity_mailbox.deliver(lk.ok(), [](const vision_speed_bench::Receiver& r) {
        g_state.control.companion_velocity = r;
    });
}
#endif

static void inspectBenchVelocity(const mavlink_message_t& msg) {
    const uint64_t rx_us = esp_timer_get_time();
    const int companion_sysid = (int)g_params.fs_gcs_sysid;
#ifdef SROT_FUSED_DISTANCE
    // Independent downward-camera measurement. Reject the legacy companion
    // component's fused odometry, which can coast on the same IMU used here.
    const int companion_compid = MAV_COMP_ID_CAMERA;
#else
    const int companion_compid = (int)g_params.fs_gcs_compid;
#endif
#ifdef SROT_DISTANCE_CONTROL
    const bool permitted_state = true;
#else
    bool permitted_state = false;
    {
        StateLock lk(g_state.mtx_control, 0);
        if (lk.ok()) permitted_state = !g_state.control.armed;
    }
#endif

    mavlink_vision_speed_estimate_t velocity;
    mavlink_msg_vision_speed_estimate_decode(&msg, &velocity);
    const bool permitted = permitted_state && companion_sysid > 0 && companion_compid > 0 &&
        msg.sysid == companion_sysid && msg.compid == companion_compid;
    const bool accepted = s_speed_bench.observe(permitted, rx_us, velocity.usec, velocity.x,
                                                velocity.y, velocity.covariance[0], velocity.covariance[4]);
#ifdef SROT_DISTANCE_CONTROL
    if (accepted) {
        s_velocity_mailbox.offer(s_speed_bench);
        deliverBenchVelocity();
    }
#else
    (void)accepted;
#endif
}

#ifdef SROT_FUSED_DISTANCE
// What a camera sees, to the control loop (comms/sightings.h, control/target_track.h).
static void inspectTarget(const mavlink_message_t& msg) {
    if (g_params.fs_gcs_sysid <= 0 || msg.sysid != int(g_params.fs_gcs_sysid) || msg.compid != MAV_COMP_ID_CAMERA) return;
    mavlink_landing_target_t m;
    mavlink_msg_landing_target_decode(&msg, &m);
    float q[4];
    memcpy(q, m.q, sizeof q);
    target_track::Sighting s;
    if (sightings::read({m.time_usec, m.target_num, m.frame, m.position_valid, m.angle_x, m.distance, m.x, m.y, q},
                        esp_timer_get_time(), s))
        movement::offerSighting(s);
}
#endif

static void reportBenchVelocity(uint32_t now_ms) {
    static uint32_t last_report_ms = 0;
    static uint32_t last_reported_sample = 0;
    if ((s_speed_bench.accepted == 0 && s_speed_bench.rejected == 0) ||
        now_ms - last_report_ms < 200) return;
    last_report_ms = now_ms;
    static constexpr char ok_name[10] = "VEL_OK";
    static constexpr char reject_name[10] = "VEL_REJ";
    mavlink_message_t msg;
    mavlink_msg_named_value_int_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &msg,
                                     now_ms, ok_name, s_speed_bench.accepted);
    mav::tx(msg);
    mavlink_msg_named_value_int_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &msg,
                                     now_ms, reject_name, s_speed_bench.rejected);
    mav::tx(msg);
#ifdef SROT_DISTANCE_CONTROL
    // Accepted by the receiver is not delivered to control: these say which.
    static constexpr char delivered_name[10] = "VEL_DLV";
    static constexpr char replaced_name[10] = "VEL_RPL";
    mavlink_msg_named_value_int_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &msg,
                                     now_ms, delivered_name, s_velocity_mailbox.delivered());
    mav::tx(msg);
    mavlink_msg_named_value_int_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &msg,
                                     now_ms, replaced_name, s_velocity_mailbox.replaced());
    mav::tx(msg);
#endif
    // The classified record, once a second: which cause each rejection had and
    // which capture control last took (#226). One frame, not five named values.
    static uint32_t last_record_ms = 0;
    if (now_ms - last_record_ms >= 1000) {
        last_record_ms = now_ms;
        float data[58] = {};
#ifdef SROT_DISTANCE_CONTROL
        vision_speed_bench::packRecord(s_speed_bench, s_velocity_mailbox.delivered(),
                                       s_velocity_mailbox.replaced(), data);
#else
        vision_speed_bench::packRecord(s_speed_bench, 0, 0, data);
        data[2] = data[3] = NAN;                        // this build delivers nothing
#endif
        static uint16_t rec_seq = 0;
        mavlink_msg_debug_float_array_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &msg,
                                           uint64_t(now_ms) * 1000u, "VEL_REC", rec_seq++, data);
        mav::tx(msg);
    }
    if (s_speed_bench.accepted != last_reported_sample &&
        s_speed_bench.fresh(esp_timer_get_time())) {
        mavlink_msg_debug_vect_pack(MAV_SYSTEM_ID, MAV_COMPONENT_ID, &msg,
                                    "VEL_BENCH", s_speed_bench.capture_us,
                                    s_speed_bench.x, s_speed_bench.y,
                                    s_speed_bench.receive_age_us / 1000.0f);
        if (mav::tx(msg)) last_reported_sample = s_speed_bench.accepted;
    }
}
#endif

// Reset reason captured in main.cpp setup().
extern const char* g_reset_reason;

// The boot announcements: the reset reason first, then every notice that changes how the
// vehicle behaves (a defaults reset, an NVS reformat, the calibration state, the
// migrations). Sent once at boot and again on MAV_CMD_REQUEST_MESSAGE(STATUSTEXT), because
// a companion that connects after boot, on any link without the USB auto-reset, otherwise
// never learns that its parameters were reset. Both callers run on this task.
void announceBoot() {
    {
        char rst[40];
        snprintf(rst, sizeof(rst), "RST: %s", g_reset_reason);
        mav_stream::sendStatusText(MAV_SEVERITY_WARNING, rst);
    }
    // Never let a defaults reset be silent — it discards the user's saved tuning.
    if (params::defaultsWereReset()) {
        mav_stream::sendStatusText(MAV_SEVERITY_WARNING,
                                   "Params reset to build defaults");
    }
    if (params::invalidStoredCount()) {
        char message[50];
        snprintf(message, sizeof(message), "%u invalid stored params: defaults in RAM",
                 (unsigned)params::invalidStoredCount());
        mav_stream::sendStatusText(MAV_SEVERITY_WARNING, message);
    }
    // Louder than a defaults reset: this also wipes the sensor CALIBRATION, which lives in
    // the same NVS. Expected exactly once, after the partition was enlarged. Any other time
    // it means the flash storage itself failed.
    if (params::nvsWasReformatted()) {
        mav_stream::sendStatusText(MAV_SEVERITY_CRITICAL,
                                   "NVS reformatted - params AND calibration lost, re-import");
    }
    // PM1_VMULT changed units (volts-per-count -> divider ratio) when the battery reading
    // moved to the calibrated ADC path. A backup written before that change carries the old
    // value; applying it as a ratio reports ~0 V on a healthy pack. The value is APPLIED
    // either way (see analog_mon::read) — this is advice, not a rejection.
    if (analog_mon::voltMultLooksStale(g_params.pm1_vmult)) {
        mav_stream::sendStatusText(MAV_SEVERITY_WARNING,
                                   "PM1_VMULT looks stale (it is a divider ratio, ~11)");
    }
    // PM2_VMULT was rewritten from the old volts-per-count units to the new trim. Announced
    // because it silently changes a number the operator may have set by hand.
    if (params::pm2VmultMigrated()) {
        mav_stream::sendStatusText(MAV_SEVERITY_WARNING,
                                   "PM2_VMULT migrated to 1.0 (it is now an ESP-NOW trim)");
    }
    // The PM1 rework moved which physical PIN the pack voltage is read from. Announce it:
    // a silent pin change is indistinguishable from a wiring fault if the reading looks odd.
    if (params::pm1PinsMigrated()) {
        char b[64];
        snprintf(b, sizeof(b), "PM1 migrated: volt=GPIO%d curr=GPIO%d mult=%.1f",
                 (int)g_params.pin_battvolt, (int)g_params.pin_battcurr,
                 (double)g_params.pm1_vmult);
        mav_stream::sendStatusText(MAV_SEVERITY_WARNING, b);
    }
    // MAG_YAW_REF was switched on for a board that stored the old 0. Announce it, because
    // it changes what `yaw` MEANS -- absolute compass heading instead of relative-to-boot --
    // so a heading noted from an earlier run is no longer the same number.
    if (params::magYawRefMigrated()) {
        mav_stream::sendStatusText(MAV_SEVERITY_WARNING,
                                   "MAG_YAW_REF on: yaw is now ABSOLUTE, not boot-relative");
    }
    // If sh2_setCalConfig() failed the sensor is not running dynamic calibration at all, so
    // mag accuracy can never climb and no amount of figure-eights will help. That has to be
    // distinguishable from "you have not calibrated yet".
    // Deliberately NOT reported here any more. The first sh2_setCalConfig() is normally
    // rejected (the part needs ~90 ms after reset), so this fired on every healthy boot and
    // told the operator their mag would never converge when it was about to. poll() retries
    // it and announces the success; a genuine permanent failure shows up as the absence of
    // that message plus MAGACC never leaving 0.
    // Where did the calibration come from? "Is my cal actually loaded" should not require a
    // param download to answer -- and after a power-cycle complaint it is the first question.
    {
        bool from_nvs = false;
        { StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(10));
          if (lk.ok()) from_nvs = g_state.cal.loaded_from_nvs; }
        char b[64];
        nvs_stats_t st;
        if (nvs_get_stats(nullptr, &st) == ESP_OK) {
            snprintf(b, sizeof(b), "CAL %s | NVS %u/%u entries free",
                     from_nvs ? "loaded from NVS" : "DEFAULTS (not calibrated)",
                     (unsigned)st.free_entries, (unsigned)st.total_entries);
        } else {
            snprintf(b, sizeof(b), "CAL %s | NVS stats unavailable",
                     from_nvs ? "loaded from NVS" : "DEFAULTS (not calibrated)");
        }
        mav_stream::sendStatusText(from_nvs ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING, b);

        // Report the MAG calibration specifically, with its numbers. "is my compass
        // calibration actually saved" has been the operator's question for several rounds and
        // there was no way to answer it without a param download -- so a save that worked and
        // a save that silently did nothing looked identical from the console. The magnitude
        // of the offset vector is enough to tell "calibrated" from "all zeros" at a glance.
        float ox = 0, oy = 0, oz = 0, sx = 1;
        { StateLock lk(g_state.mtx_cal, pdMS_TO_TICKS(10));
          if (lk.ok()) { ox = g_state.cal.mag_offset.x; oy = g_state.cal.mag_offset.y;
                         oz = g_state.cal.mag_offset.z; sx = g_state.cal.mag_scale.x; } }
        const float omag = sqrtf(ox * ox + oy * oy + oz * oz);
        char mb[64];
        if (omag > 1e-6f) snprintf(mb, sizeof(mb), "MAG cal PRESENT |off|=%.1fuT sx=%.2f", omag, sx);
        else              snprintf(mb, sizeof(mb), "MAG cal MISSING - heading stays relative");
        mav_stream::sendStatusText(omag > 1e-6f ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING, mb);
    }
    // Same for PM1_VMULT — the migration R21 gave PM2 and forgot to give PM1.
    if (params::pm1VmultMigrated()) {
        mav_stream::sendStatusText(MAV_SEVERITY_WARNING,
                                   "PM1_VMULT migrated to 11.28 (divider ratio)");
    }
    // The thruster-pack voltage exists ONLY over ESP-NOW. With the link off the OLED shows
    // OFF, Battery 2 stays empty, and both the mixer's voltage linearisation and the
    // low-thruster-battery failsafe are inert — all of which look like faults if you do not
    // know the link was never switched on. Say so once at boot instead.
    if (!params::espnowWanted() && (int)g_params.pm2_src != 0) {
        mav_stream::sendStatusText(MAV_SEVERITY_WARNING,
                                   "ESPNOW_EN=-1 - no thruster voltage (set it to 0)");
    }
    // PM2_SRC = 1 meant "local ADC" in the header comment and NOTHING in the code: there is no
    // second voltage divider on this board, so the branch never existed and the value fell
    // through to "off" in silence. A board in the vehicle was found set to 1 on 2026-08-02 —
    // ESP-NOW was up and delivering 15.4 V the whole time and every consumer read zero.
    // It is now treated as ESP-NOW (the only source PM2 can physically have), and said out loud.
    if ((int)g_params.pm2_src == 1) {
        mav_stream::sendStatusText(MAV_SEVERITY_WARNING,
                                   "PM2_SRC=1 has no 2nd ADC - using ESP-NOW; set it to 2");
    }

}

void Task_MAVLink(void* pv) {
    const TickType_t period = pdMS_TO_TICKS(1000 / TASK_MAVLINK_HZ);
    TickType_t last = xTaskGetTickCount();

    // Emit a HEARTBEAT immediately so QGC detects the vehicle right after the
    // USB-DTR reset, then announce the SROT identity + the reset reason (this is
    // the key diagnostic: a "RST: TASK_WDT/BROWNOUT/PANIC" arriving on every
    // reconnect proves the board is rebooting, and says why).
    mav_stream::sendHeartbeatNow();
    mav_stream::sendBootIdentity();
    mav_stream::sendAutopilotVersion();
    announceBoot();
    for (;;) {
        // Bound USB dispatch per pass so a continuous RX stream cannot starve
        // the LoRa inbox, reporting or housekeeping on this single owner. The bound is
        // twice what the link can bring in one pass (20 bytes is a short message), so a
        // backlog always drains; below the line rate the RX buffer overflows in silence.
        constexpr unsigned maxPerPass = 2 * MAVLINK_USB_BAUD / 10 / TASK_MAVLINK_HZ / 20;
        static_assert(maxPerPass >= 8 && maxPerPass <= 100, "check the link's rate");
        mavlink_message_t msg;
        for (unsigned n=0; n<maxPerPass && mav::poll(msg); ++n) {
#ifdef SROT_VISION_SPEED_BENCH
            if (msg.msgid == MAVLINK_MSG_ID_VISION_SPEED_ESTIMATE) {
                inspectBenchVelocity(msg);
                continue;
            }
#ifdef SROT_FUSED_DISTANCE
            if (msg.msgid == MAVLINK_MSG_ID_LANDING_TARGET) {
                inspectTarget(msg);
                continue;
            }
#endif
#endif
            mav_commands::handle(msg);
        }

        uint32_t now = millis();
        mav_commands::update(now);
        mav_stream::update(now);
#ifdef SROT_VISION_SPEED_BENCH
#ifdef SROT_DISTANCE_CONTROL
        deliverBenchVelocity();            // delivery never waits on telemetry (#226)
#endif
        if (!mav_commands::paramDownloadActive()) reportBenchVelocity(now);
#endif
#ifdef SROT_ICM_USB_LOG
        sendIcmUsbLog(now);
#endif

        vTaskDelayUntil(&last, period);
    }
}
