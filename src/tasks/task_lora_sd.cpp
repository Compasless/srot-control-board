// =============================================================================
//  Task_LoRa_SD (Core 0) — LoRa mission receiver + SD binary logger
//  Both share VSPI (SCK/MISO/MOSI) with separate CS lines.
// =============================================================================

#include "tasks.h"
#include "config.h"
#include "state_types.h"
#include <SPI.h>
#include <esp_system.h>
#include "comms/params.h"
#include "comms/mavlink_bridge.h"
#include "comms/mav_stream.h"      // queueStatusText — thruster-pack link notices
#include "comms/mav_commands.h"
#include "control/mixer.h"
#include "drivers/lora_mission.h"
#include "drivers/sd_log.h"
#include "drivers/espnow_link.h"

extern volatile uint32_t g_stack_hw[6];   // [4] = this task

// MAVLink received over LoRa (uplink from the ground station): parse on a dedicated
// channel, then hand off to the sole dispatcher in Task_MAVLink. NVS and command
// session state must never be entered concurrently by these two tasks.
static uint32_t s_last_uplink_ms = 0;
static uint32_t s_peer = 0;
static uint16_t s_ul_slots = 0;
static uint16_t s_manual_slots = 0;
static uint16_t s_active_slot = 0;
static uint16_t s_uplink_ack = 0;
static uint16_t s_tx_skips = 0;
static int8_t s_ul_snr = 0;
static bool s_slot_open = false;
static bool s_slot_received = false;

static uint8_t s_reply[UINT8_MAX];
static uint8_t s_reply_size = 0;
static uint8_t s_reply_offset = 0;
static uint16_t s_reply_id = 1;
static bool s_reply_sent = false;

static void nextReplyFragment() {
    if (++s_reply_id == 0) ++s_reply_id;
    s_reply_sent = false;
}

static void clearReply() {
    mav::loraTapEnable(false);
    s_reply_size = s_reply_offset = 0;
    nextReplyFragment();
}

static void onLoraUplink(const uint8_t* buf, int len, float snr) {
    if (len < static_cast<int>(sizeof(LoraUplink)) || !s_slot_open || s_slot_received) return;
    LoraUplink frame;
    memcpy(&frame, buf, sizeof(frame));
    if (frame.slot != s_active_slot || !frame.peer_id) return;

    mavlink_message_t scratch{}, msg{};
    mavlink_status_t parser{}, result{};
    const bool has_message = len > static_cast<int>(sizeof(frame));
    if (has_message) {
        if (buf[sizeof(frame)] != MAVLINK_STX) return;
        uint8_t framing = MAVLINK_FRAMING_INCOMPLETE;
        for (int i = sizeof(frame); i < len; ++i) {
            framing = mavlink_frame_char_buffer(&scratch, &parser, buf[i], &msg, &result);
            if (framing != MAVLINK_FRAMING_INCOMPLETE && i != len - 1) return;
        }
        if (framing != MAVLINK_FRAMING_OK) return;
    } else if (frame.transaction) {
        return;
    }

    const uint32_t now = millis();
    s_slot_received = true;
    ++s_ul_slots;
    s_ul_snr = static_cast<int8_t>(snr * 4);
    s_last_uplink_ms = now;
    if (s_peer != frame.peer_id) {
        if (s_peer) clearReply();
        s_peer = frame.peer_id;
        s_uplink_ack = 0;
    }
    mav::loraTapEnable(true);
    if (s_reply_sent && frame.reply_ack == s_reply_id) {
        const uint16_t offset = s_reply_offset + LORA_REPLY_CHUNK;
        if (offset >= s_reply_size) s_reply_offset = s_reply_size = 0;
        else s_reply_offset = offset;
        nextReplyFragment();
    }
    if (!has_message) return;
    if (frame.transaction) {
        // A retry can use a new slot while keeping the same transaction.
        if (s_uplink_ack && static_cast<int16_t>(frame.transaction - s_uplink_ack) <= 0) return;
        if (mav_commands::enqueueLoRa(msg, now)) s_uplink_ack = frame.transaction;
    } else if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT || msg.msgid == MAVLINK_MSG_ID_MANUAL_CONTROL) {
        if (mav_commands::enqueueLoRa(msg, now) && msg.msgid == MAVLINK_MSG_ID_MANUAL_CONTROL)
            ++s_manual_slots;
    }
}

static bool beacon(uint16_t sequence, uint32_t boot_id, uint32_t deadline) {
    LoraTelem t{};
    LoraSlow slow{};
    t.magic0 = LORA_TELEM_MAGIC0;
    t.magic1 = LORA_TELEM_MAGIC1;
    t.seq = sequence;
    const bool slow_slot = (sequence & 3u) == 0;
    {
        StateLock lock(g_state.mtx_control, pdMS_TO_TICKS(1));
        if (!lock.ok()) return false;  // a missed slot is observable; a fabricated state is not
        t.mode = static_cast<uint8_t>(g_state.control.mode);
        if (g_state.control.armed) t.flags |= LT_FLAG_ARMED;
    }
    {
        StateLock lock(g_state.mtx_sensors, 0);
        if (lock.ok()) {
            const SensorState& x = g_state.sensors;
            t.roll_cd = static_cast<int16_t>(x.roll * 5729.578f);
            t.pitch_cd = static_cast<int16_t>(x.pitch * 5729.578f);
            t.yaw_cd = static_cast<int16_t>(x.yaw * 5729.578f);
            t.depth_cm = static_cast<int16_t>(x.depth_m * 100.0f);
            if (x.imuFresh(millis())) t.flags |= LT_FLAG_ATT_VALID;
            if (x.leak) t.flags |= LT_FLAG_LEAK;
            if (x.kill_switch) t.flags |= LT_FLAG_KILL;
            const bool fresh = x.baro_valid && x.baro_stamp_ms &&
                               millis() - x.baro_stamp_ms < DEPTH_STALE_MS;
            if (fresh) t.flags |= LT_FLAG_DEPTH_VALID;
            if (slow_slot) {
                slow.batt_mv = static_cast<uint16_t>(x.pm1_voltage * 1000.0f);
                const bool aux_fresh = x.aux_valid && x.aux_stamp_ms &&
                                       millis() - x.aux_stamp_ms < ESPNOW_STALE_MS;
                slow.aux_mv = x.pm2_present && aux_fresh && isfinite(x.pm2_voltage) &&
                              x.pm2_voltage > 0 && x.pm2_voltage < 65.535f
                                ? static_cast<uint16_t>(x.pm2_voltage * 1000.0f) : 0;
                slow.curr_ca = static_cast<int16_t>(x.curr_a * 100.0f);
                if (fresh && x.water_temp_c > -127.0f && x.water_temp_c < 127.0f) {
                    slow.wtemp_c = static_cast<int8_t>(x.water_temp_c);
                    t.flags |= LT_FLAG_TEMP_VALID;
                }
                t.flags |= LT_FLAG_SLOW;
            }
        }
    }
    if (slow_slot) {
        StateLock lock(g_state.mtx_thrusters, 0);
        if (lock.ok()) {
            const auto& thr = g_state.thrusters;
            const uint32_t now = millis();
            const uint8_t active = mixer::activeOutputMask();
            bool rpm_valid = thr.link_ok && thr.pico_tlm_stamp_ms &&
                             now - thr.pico_tlm_stamp_ms < PICO_LINK_TIMEOUT_MS;
            for (int i = 0; i < 8 && i < NUM_THRUSTERS; ++i) {
                if (!(active & (1u << i))) continue;
                slow.rpm[i] = thr.rpm[i];
                const uint8_t known = TL_ST_DIR_TRACKED | TL_ST_DIR_KNOWN;
                rpm_valid &= (thr.esc_status[i] & known) == known &&
                             thr.rpm_stamp_ms[i] && now - thr.rpm_stamp_ms[i] < 50;
            }
            // The bridge encodes signed ESC_STATUS, so stale or unknown signs must withdraw it.
            if (rpm_valid) t.flags |= LT_FLAG_THR_LINK;
        }
    }

    t.boot_id = boot_id;
    t.peer_id = s_peer;
    t.uplink_ack = s_uplink_ack;
    t.ul_slots = s_ul_slots;
    t.ul_snr_qdb = s_ul_snr;
    t.tx_skips = s_tx_skips;
    t.manual_slots = s_manual_slots;

    // Even slots reserve room for the largest uplink. Odd slots may carry one
    // reliable reply fragment alongside current state and a fresh joystick reply.
    uint8_t wire[sizeof(t) + LORA_REPLY_CHUNK];
    size_t extra = 0;
    if (t.flags & LT_FLAG_SLOW) {
        memcpy(wire + sizeof(t), &slow, sizeof(slow));
        extra = sizeof(slow);
    } else if ((sequence & 1u) && s_peer) {
        if (!s_reply_size) s_reply_size = mav::loraTapPop(s_reply, sizeof(s_reply));
        if (s_reply_size) {
            t.reply_id = s_reply_id;
            t.reply_offset = s_reply_offset;
            t.reply_size = s_reply_size;
            extra = min(static_cast<int>(LORA_REPLY_CHUNK), s_reply_size - s_reply_offset);
            memcpy(wire + sizeof(t), s_reply + s_reply_offset, extra);
        }
    }
    const uint32_t remaining = deadline - millis();
    if (remaining > LORA_SLOT_MS || remaining < LORA_SLOT_MS - 20u) return false;
    t.slot_budget_ms = remaining;
    t.crc = lora_telem_crc(&t);
    memcpy(wire, &t, sizeof(t));
    if (!lora_mission::sendRaw(wire, sizeof(t) + extra)) return false;
    if (t.reply_id) s_reply_sent = true;
    return true;
}

void Task_LoRa_SD(void* pv) {
    const TickType_t period = pdMS_TO_TICKS(1000 / TASK_LORA_SD_HZ);
    TickType_t maintenance_last = xTaskGetTickCount();

    // Shared VSPI bus for LoRa + SD.
    static SPIClass vspi(VSPI);
    vspi.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, -1);

    lora_mission::begin(&vspi);
    lora_mission::setUplinkHandler(onLoraUplink);
    sd_log::begin(&vspi);
#if defined(SROT_ICM_VIBRATION_LOG) && !defined(SROT_ICM_USB_LOG)
    if (!sd_log::icmHealthy())
        mav_stream::queueStatusText(MAV_SEVERITY_WARNING, "ICM high-rate SD log unavailable");
#endif

    // ESP-NOW / WiFi is started at runtime only when ESPNOW_EN=1 (keeps WiFi off
    // the MAVLink core until the user opts in).
    bool espnow_started = false;
    uint32_t espnow_try_ms = 0;   // backoff timer for espnow_link::begin() retries
    uint32_t espnow_fail_n = 0;   // consecutive failures (throttles the STATUSTEXT)

    uint32_t log_last = 0;
    uint32_t stk_cnt = 0;
    uint32_t next_slot = millis();
    const uint32_t boot_id = esp_random();
    uint16_t tlm_seq = 0;

    for (;;) {
        uint32_t now = millis();
        if (static_cast<int32_t>(now - next_slot) >= 0) s_slot_open = false;
        lora_mission::poll();
        now = millis();
        if (s_peer && now - s_last_uplink_ms >= LORA_USB_STALE_MS) {
            s_peer = 0;
            s_uplink_ack = 0;
            clearReply();
        }
        if (static_cast<int32_t>(now - next_slot) >= 0) {
            const uint32_t skipped = (now - next_slot) / LORA_SLOT_MS;
            tlm_seq += skipped;
            s_tx_skips += skipped;
            next_slot += (skipped + 1) * LORA_SLOT_MS;
            s_active_slot = tlm_seq++;
            s_slot_received = false;
            s_slot_open = beacon(s_active_slot, boot_id, next_slot);
            if (!s_slot_open) ++s_tx_skips;
        }

#ifdef SROT_ICM_CONTROL
        // Service at most one contiguous 1 KiB batch after polling the radio.
        // The 20 Hz maintenance gate below is too slow for 500 Hz samples.
        if (!sd_log::servicePid(now))
            mav_stream::queueStatusText(MAV_SEVERITY_WARNING, "PID SD write failed, trace stopped");
#endif
        const TickType_t tick = xTaskGetTickCount();
        if (tick - maintenance_last < period) { vTaskDelay(1); continue; }
        maintenance_last = tick;
        if (++stk_cnt >= TASK_LORA_SD_HZ) {
            stk_cnt = 0;
            g_stack_hw[4] = uxTaskGetStackHighWaterMark(nullptr);
        }

        // --- ESP-NOW: start on demand, then read thruster-kill + aux voltage. ---
        // begin() was retried every loop (20 Hz) and its failure never reported, so a radio
        // that could not initialise produced exactly the same symptom as one with nothing
        // transmitting to it: a permanent "--". Back off to 2 s and say so on the first
        // failure and every ~30 s after, so the OLED "--" always has an explanation.
        if (!espnow_started && params::espnowWanted() && (now - espnow_try_ms >= 2000)) {
            espnow_try_ms = now;
            espnow_started = espnow_link::begin();
            if (espnow_started) {
                mav_stream::queueStatusText(MAV_SEVERITY_INFO, "ESP-NOW started");
                espnow_fail_n = 0;
            } else if (espnow_fail_n++ % 15 == 0) {
                mav_stream::queueStatusText(MAV_SEVERITY_ERROR,
                                           "ESP-NOW init failed - retrying");
            }
        }
        if (espnow_started) {
            bool kill, fresh; float aux_v;
            bool encoder_fault = false;
            espnow_link::poll(kill, aux_v, fresh, encoder_fault);
            {
                StateLock lk(g_state.mtx_sensors, pdMS_TO_TICKS(2));
                if (lk.ok()) {
                    g_state.sensors.kill_switch = kill;
                    g_state.sensors.kill_encoder_fault = encoder_fault;
                    // Publish freshness, not just the value. This is the THRUSTER battery and
                    // it feeds the low-battery failsafe and the mixer's voltage compensation —
                    // consuming a silently-held stale reading would be unsafe.
                    if (fresh) {
                        // PM2_VMULT trims the 2nd board's reported volts (1.0 = take it as
                        // sent). Applied HERE, at the single ingest point, so the display,
                        // PM2, the low-thruster-battery failsafe, the mixer's voltage
                        // linearisation and the LoRa aux_mv field can never disagree about
                        // what the pack voltage is.
                        //
                        // Until this line existed PM2_VMULT was read by NOTHING — the
                        // parameter was in the table, echoed on set and stored in NVS, so it
                        // looked live while changing it could not affect any reading. That is
                        // the "I change it and see no effect" half of the report.
                        const float trim = (g_params.pm2_vmult > 0.0f) ? g_params.pm2_vmult : 1.0f;
                        g_state.sensors.aux_voltage  = aux_v * trim;
                        g_state.sensors.aux_stamp_ms = millis();
                    }
                    g_state.sensors.aux_valid = fresh;
                }
            }
            static bool had_encoder_fault = false;
            if (fresh && encoder_fault && !had_encoder_fault)
                mav_stream::queueStatusText(MAV_SEVERITY_ERROR,
                    "Power knob fault - power cut; turn OFF to reset");
            if (fresh) had_encoder_fault = encoder_fault;
            // Announce the link edges. Losing this link degrades SILENTLY and safely: the
            // mixer's voltage compensation stops and the low-battery failsafe goes inert
            // again, so nothing misbehaves — but the pilot has no way to know the
            // compensation they tuned around has switched itself off. Same edge-triggered
            // pattern as the IMU lost/recovered and Pico link-flap notices.
            // HYSTERESIS ON THE ANNOUNCEMENT ONLY -- deliberately not on the state.
            //
            // `fresh` is a bare `age < ESPNOW_STALE_MS` test against a 2 s timeout, while the
            // 2nd board transmits every 100 ms. So it takes 20 consecutive losses to fall,
            // but a SINGLE straggler raises it again -- and the next miss drops it. On a
            // marginal link that produces an endless LOST/up pair, which is exactly what the
            // operator saw. Same defect the LoRa link had, same shape of fix.
            //
            // Loss is announced promptly (you want to hear about it). "Up" must be EARNED:
            // continuously fresh for THR_LINK_UP_MS before it counts. Announcements are rate
            // limited, and the suppressed-transition count rides on the next message that
            // does get through -- on a flapping link that number IS the diagnosis.
            //
            // The SAFETY state above (`aux_valid` -> pm2_present -> voltage compensation and
            // the low-thruster-battery failsafe) is deliberately LEFT ALONE. Debouncing it
            // would extend the life of a stale pack voltage feeding a failsafe, which is the
            // precise hazard the freshness gate exists to prevent. Cosmetics get hysteresis;
            // safety keeps its prompt, pessimistic edge.
            static const uint32_t THR_LINK_UP_MS   = 1000;
            static const uint32_t THR_ANNOUNCE_GAP = 30000;
            static bool     s_thr_link_prev  = false;
            static uint32_t s_thr_fresh_since = 0;
            static uint32_t s_thr_last_ann   = 0;
            static uint16_t s_thr_flaps      = 0;

            if (fresh) { if (s_thr_fresh_since == 0) s_thr_fresh_since = now; }
            else       { s_thr_fresh_since = 0; }

            const bool stable_up = fresh && (now - s_thr_fresh_since >= THR_LINK_UP_MS);
            const bool want     = s_thr_link_prev ? fresh : stable_up;

            if (want != s_thr_link_prev) {
                s_thr_link_prev = want;
                const bool may_announce = (s_thr_last_ann == 0) ||
                                          (now - s_thr_last_ann >= THR_ANNOUNCE_GAP);
                if (!may_announce) { s_thr_flaps++; }
                else {
                s_thr_last_ann = now;
                char b[64];
                if (want) {
                    if (s_thr_flaps) snprintf(b, sizeof(b), "Thruster pack link up (%.1f V, %u flaps)",
                                              aux_v, (unsigned)s_thr_flaps);
                    else             snprintf(b, sizeof(b), "Thruster pack link up (%.1f V)", aux_v);
                    s_thr_flaps = 0;
                } else {
                    snprintf(b, sizeof(b), "Thruster pack link LOST - voltage comp off");
                }
                mav_stream::queueStatusText(want ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING, b);
                }   // may_announce
            }
        }

        // --- SD: append a flight-log record at ~20 Hz. ---
        if (sd_log::healthy() && now - log_last >= 50) {
            log_last = now;
            sd_log::Record rec{};
#if defined(SROT_ICM_VIBRATION_LOG) && !defined(SROT_ICM_USB_LOG)
            sd_log::IcmRecord rpm{};
#endif
            rec.t_ms = now;
            {
                StateLock lk(g_state.mtx_sensors, pdMS_TO_TICKS(2));
                if (lk.ok()) {
                    rec.qw = g_state.sensors.quat_w; rec.qx = g_state.sensors.quat_x;
                    rec.qy = g_state.sensors.quat_y; rec.qz = g_state.sensors.quat_z;
                    rec.gx = g_state.sensors.gyro.x; rec.gy = g_state.sensors.gyro.y; rec.gz = g_state.sensors.gyro.z;
                    rec.depth = g_state.sensors.depth_m;
                    rec.pm1 = g_state.sensors.pm1_voltage; rec.pm2 = g_state.sensors.pm2_voltage;
                }
            }
            {
                StateLock lk(g_state.mtx_thrusters, pdMS_TO_TICKS(2));
                if (lk.ok()) {
                    for (int i = 0; i < 8; ++i) rec.thr[i] = g_state.thrusters.throttle[i];
                    rec.armed = g_state.thrusters.armed ? 1 : 0;
#if defined(SROT_ICM_VIBRATION_LOG) && !defined(SROT_ICM_USB_LOG)
                    if (sd_log::icmHealthy()) rpm = sd_log::rpmSnapshot(g_state.thrusters);
#endif
                }
            }
            {
                StateLock lk(g_state.mtx_control, pdMS_TO_TICKS(2));
                if (lk.ok()) rec.mode = (uint8_t)g_state.control.mode;
            }
            sd_log::logRecord(rec);
            if (!sd_log::healthy())
                mav_stream::queueStatusText(MAV_SEVERITY_WARNING, "SD flight log write failed");
#if defined(SROT_ICM_VIBRATION_LOG) && !defined(SROT_ICM_USB_LOG)
            if (sd_log::icmHealthy() && !sd_log::writeIcmBatch(rpm))
                mav_stream::queueStatusText(MAV_SEVERITY_WARNING, "ICM high-rate SD log stopped");
#endif
        }

        vTaskDelay(1);
    }
}
