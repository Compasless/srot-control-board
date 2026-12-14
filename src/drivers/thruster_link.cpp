// =============================================================================
//  drivers/thruster_link — implementation (ESP32 UART2 <-> Pico 2)
// =============================================================================

#include "drivers/thruster_link.h"
#include "thruster_link_proto.h"
#include <esp_timer.h>
#ifdef SROT_ICM42605
#include "drivers/nav_timing.h"
#endif

namespace thruster_link {

static HardwareSerial& s_uart = Serial2;   // UART2 (remapped to PIN_PICO_TX/RX)
static uint8_t         s_seq = 0;
static uint32_t        s_last_tlm_ms  = 0;
static uint32_t        s_last_byte_ms = 0;   // last time ANY byte arrived (gap diagnosis)
static uint32_t        s_crc_errs     = 0;   // CRC failures (bytes arriving but corrupt)
static uint16_t        s_rx_idx       = 0;   // RX framing state (file scope so resyncRx can reset)
static uint32_t        s_flap_count   = 0;   // link-drop events (diagnostic)
static uint32_t        s_pico_uptime  = 0;   // last Pico uptime_ms from telemetry
static uint32_t        s_pico_reset_seq = 0;
static tl_identity_t   s_identity{};
static uint32_t        s_identity_stamp_ms = 0;
static tl_rpm_evidence_t s_rpm_evidence{};
static uint64_t s_rpm_evidence_stamp_us = 0;
static uint16_t s_rpm_evidence_epoch = 1;
static tl_esc_stats_t s_esc_stats{};
static tl_edt_t s_edt{};
static uint32_t s_esc_stats_stamp_ms = 0;

static void invalidateRpmEvidence() {
    if (s_rpm_evidence_stamp_us && ++s_rpm_evidence_epoch == 0) ++s_rpm_evidence_epoch;
    s_rpm_evidence_stamp_us = 0;
}

// Validate the new side channel independently. Each driver poll has exactly
// one outcome on each of the eight pins. A diagnostic never refreshes linkOk().
static void acceptEscStats(const tl_esc_stats_t& frame) {
    const uint32_t now = millis();
    const int32_t skew = (int32_t)(frame.uptime_ms - s_pico_uptime);
    if (frame.schema != TL_ESC_SCHEMA || frame.window_ms < TL_ESC_WINDOW_MS ||
        frame.window_ms > TL_ESC_MAX_WINDOW_MS || !s_last_tlm_ms ||
        now - s_last_tlm_ms >= PICO_LINK_TIMEOUT_MS ||
        skew <= -(int32_t)TL_ESC_SEND_MS || skew >= (int32_t)TL_ESC_SEND_MS ||
        (s_esc_stats_stamp_ms && (int32_t)(frame.uptime_ms - s_esc_stats.uptime_ms) <= 0)) return;
    uint32_t polls = 0;
    for (const auto& c : frame.counts) {
        const uint32_t total = c.erpm + c.edt + c.crc_error + c.none;
        if (!total || total > (frame.window_ms + 1u) * 1000u / TL_OUT_PERIOD_US ||
            (polls && polls != total)) return;
        polls = total;
    }
    s_esc_stats = frame;
    s_edt = {};
    s_esc_stats_stamp_ms = now;
}

void begin() {
#ifdef SROT_ICM_OUTPUT_ISOLATED
    digitalWrite(PIN_PICO_ESTOP, HIGH);
    pinMode(PIN_PICO_ESTOP, OUTPUT);
#else
    pinMode(PIN_PICO_ESTOP, OUTPUT);
    digitalWrite(PIN_PICO_ESTOP, LOW);     // LOW = run permit (HIGH asserts stop)
#endif
    // At 2 Mbaud a 256 B RX buffer fills in ~1.3 ms, so any brief poll() delay (e.g. a
    // BNO reset spike on Core 1) overflowed it → dropped frames → the Pico "link flap".
    // 1024 B ≈ 5 ms of headroom; larger TX buffer so send() never drops a command.
    s_uart.setRxBufferSize(1024);
    s_uart.setTxBufferSize(512);
    s_uart.begin(PICO_LINK_BAUD, SERIAL_8N1, PIN_PICO_RX, PIN_PICO_TX);
    // A telemetry + identity + RPM burst spans more than the 128-byte FIFO.
    // At 1 Mbaud, interrupting at 32 leaves ~960 us before overflow vs
    // ~80 us for the Arduino high-baud default (120). Keep RX timeout enabled.
    s_uart.setRxFIFOFull(32);
#ifdef SROT_ICM42605
    s_uart.onReceiveError([](hardwareSerial_error_t error) {
        if (error == UART_FIFO_OVF_ERROR || error == UART_BUFFER_FULL_ERROR)
            nav_timing::pico(nav_timing::Overflow);
    });
#endif
}

void send(const int16_t cmd[NUM_THRUSTERS], bool armed, bool estop, bool rpm_mode,
          bool beep, uint8_t active_mask, bool request_id) {
#ifdef SROT_ICM_OUTPUT_ISOLATED
    static constexpr int16_t stopped[NUM_THRUSTERS]{};
    cmd = stopped;
    armed = rpm_mode = beep = false;
    estop = true;
    active_mask = 0;
#endif
    digitalWrite(PIN_PICO_ESTOP, estop ? HIGH : LOW);

    tl_cmd_t c;
    c.magic0 = TL_MAGIC_CMD_0;
    c.magic1 = TL_MAGIC_CMD_1;
    c.seq    = s_seq++;
    c.flags  = (armed ? TL_FLAG_ARMED : 0) | (estop ? TL_FLAG_ESTOP : 0)
             | (rpm_mode ? TL_FLAG_MODE_RPM : 0) | (beep ? TL_FLAG_BEEP : 0)
             | (active_mask ? TL_FLAG_ESC_STATS | TL_FLAG_EDT : 0)
             | (active_mask && request_id ? TL_FLAG_ID_REQUEST : 0);
    for (int i = 0; i < TL_NUM_THRUSTERS; ++i) c.cmd[i] = cmd[i];
    c.active_mask = active_mask;
    c.crc = tl_cmd_crc(&c);

    // Non-blocking: only write if the whole frame fits, else drop (retry next cycle).
    if (s_uart.availableForWrite() >= (int)sizeof(c))
        s_uart.write((const uint8_t*)&c, sizeof(c));
}

void sendConfig(float kp, float ki, float ff_a, float idle_rpm, float max_rpm,
                float filt, float slew, uint8_t loop_mode, uint8_t dshot_bidir,
                float spin_min, float min_target_rpm) {
    tl_cfg_t c;
    c.magic0 = TL_MAGIC_CFG_0; c.magic1 = TL_MAGIC_CFG_1;
    c.kp = kp; c.ki = ki; c.ff_a = ff_a; c.idle_rpm = idle_rpm;
    c.max_rpm = max_rpm; c.filt = filt; c.slew = slew;
    c.loop_mode = loop_mode;
    c.dshot_bidir = dshot_bidir;
    c.spin_min = spin_min;
    c.min_target_rpm = min_target_rpm;
    c.crc = tl_cfg_crc(&c);
    if (s_uart.availableForWrite() >= (int)sizeof(c))
        s_uart.write((const uint8_t*)&c, sizeof(c));
}

bool poll(int16_t rpm[NUM_THRUSTERS], uint8_t status[NUM_THRUSTERS], uint8_t& fault) {
    static_assert(sizeof(tl_rpm_evidence_t) >= sizeof(tl_esc_stats_t), "RX carry size");
    static uint8_t batch[256 + sizeof(tl_rpm_evidence_t)];
    bool got = false;
    uint8_t rpm_updated = 0;
    if (!s_last_tlm_ms || millis() - s_last_tlm_ms >= PICO_LINK_TIMEOUT_MS) {
        s_identity_stamp_ms = 0;
        s_esc_stats_stamp_ms = 0;
        invalidateRpmEvidence();
    }

    // One bounded batch plus at most one partial packet from the previous poll.
    // CRC failure advances one byte so valid frames inside a false candidate
    // (including ones split between reads) are considered before discarding it.
    const size_t received = s_uart.read(batch + s_rx_idx, 256);
    if (received) s_last_byte_ms = millis();
    const size_t total = s_rx_idx + received;
    size_t cursor = 0;
    while (cursor + 1 < total) {
        const uint8_t* buf = batch + cursor;
        if (*buf != TL_MAGIC_TLM_0) { ++cursor; continue; }
        const size_t expected = buf[1] == TL_MAGIC_TLM_1 ? sizeof(tl_tlm_t) :
                                buf[1] == TL_MAGIC_ID_1 ? sizeof(tl_identity_t) :
                                buf[1] == TL_MAGIC_EDT_1 ? sizeof(tl_edt_t) :
                                buf[1] == TL_MAGIC_ESC_1 ? sizeof(tl_esc_stats_t) :
                                buf[1] == TL_MAGIC_RPM_1 ? sizeof(tl_rpm_evidence_t) : 0;
        if (!expected) { ++cursor; continue; }
        if (cursor + expected > total) break;
        cursor += expected;
        const auto corrupt = [&]() {
            ++s_crc_errs;
            cursor -= expected - 1;
#ifdef SROT_ICM42605
            nav_timing::pico(nav_timing::Rescan);
#endif
        };
        if (buf[1] == TL_MAGIC_EDT_1) {
            tl_edt_t frame;
            memcpy(&frame, buf, sizeof(frame));
            if (frame.crc != tl_edt_crc(&frame)) { corrupt(); continue; }
            // Only one optional extension of an already qualified observation.
            // It cannot refresh the counter timestamp, identity or link.
            if (frame.schema == TL_EDT_SCHEMA && !s_edt.schema && s_esc_stats_stamp_ms &&
                frame.uptime_ms == s_esc_stats.uptime_ms &&
                millis() - s_esc_stats_stamp_ms < TL_ESC_SEND_MS)
                s_edt = frame;
            continue;
        }
        if (buf[1] == TL_MAGIC_ESC_1) {
            tl_esc_stats_t frame;
            memcpy(&frame, buf, sizeof(frame));
            if (frame.crc != tl_esc_stats_crc(&frame)) { corrupt(); continue; }
            acceptEscStats(frame);
            continue;
        }
        if (buf[1] == TL_MAGIC_RPM_1) {
            tl_rpm_evidence_t frame;
            memcpy(&frame, buf, sizeof(frame));
            if (frame.crc != tl_rpm_evidence_crc(&frame)) {
                corrupt();
#ifdef SROT_ICM42605
                nav_timing::pico(nav_timing::RpmCrc);
#endif
                continue;
            }
            if (frame.schema != TL_RPM_SCHEMA) { invalidateRpmEvidence(); continue; }
            const int32_t ahead_ms = (int32_t)((uint32_t)(frame.boot_us / 1000) - s_pico_uptime);
            bool valid = s_last_tlm_ms && millis() - s_last_tlm_ms < PICO_LINK_TIMEOUT_MS &&
                         ahead_ms >= 0 && ahead_ms < (int32_t)PICO_LINK_TIMEOUT_MS;
            for (const auto& sample : frame.sample) {
                valid = valid && sample.magnitude <= 32000 && sample.direction >= -1 && sample.direction <= 1 &&
                    (!(sample.flags & TL_ST_RPM_VALID) || (sample.age_us < 50000 && sample.age_us <= frame.boot_us)) &&
                    (!(sample.flags & TL_ST_DIR_KNOWN) || (sample.flags & (TL_ST_RPM_VALID | TL_ST_DIR_TRACKED)) ==
                        (TL_ST_RPM_VALID | TL_ST_DIR_TRACKED)) &&
                    ((sample.flags & TL_ST_DIR_KNOWN) ? sample.direction != 0 : sample.direction == 0);
            }
            if (!valid || frame.boot_us <= s_rpm_evidence.boot_us) continue;
            s_rpm_evidence = frame;
            s_rpm_evidence_stamp_us = (uint64_t)esp_timer_get_time();
            continue;
        }
        if (buf[1] == TL_MAGIC_ID_1) {
            tl_identity_t identity;
            memcpy(&identity, buf, sizeof(identity));
            if (identity.crc != tl_identity_crc(&identity)) {
                corrupt();
#ifdef SROT_ICM42605
                nav_timing::pico(nav_timing::IdCrc);
#endif
                continue;
            }
            bool known = false;
            for (uint8_t byte : identity.build_id) known = known || byte != 0;
            s_identity = identity;
            s_identity_stamp_ms = identity.schema == TL_ID_SCHEMA && known && s_last_tlm_ms &&
                millis() - s_last_tlm_ms < PICO_LINK_TIMEOUT_MS &&
                (int32_t)(identity.uptime_ms - s_pico_uptime) >= 0 ? millis() : 0;
#ifdef SROT_ICM42605
            nav_timing::pico(s_identity_stamp_ms ? nav_timing::IdOk : nav_timing::IdInvalid);
#endif
            continue;
        }
        tl_tlm_t t;
        memcpy(&t, buf, sizeof(t));
        const bool validCrc = t.crc == tl_tlm_crc(&t);
#ifdef SROT_ICM42605
        nav_timing::pico(validCrc ? nav_timing::TlmOk : nav_timing::TlmCrc);
#endif
        if (!validCrc) { corrupt(); continue; }
        fault = t.fault_mask;
        if (s_last_tlm_ms && (int32_t)(t.uptime_ms - s_pico_uptime) < 0) {
            rpm_updated = 0; // Never carry samples across Pico boots in one batch.
            if (++s_pico_reset_seq == 0) ++s_pico_reset_seq;
            s_identity_stamp_ms = 0;
            s_esc_stats_stamp_ms = 0;
            invalidateRpmEvidence();
            s_rpm_evidence.boot_us = 0;
        }
        for (int i = 0; i < TL_NUM_THRUSTERS; ++i) {
            status[i] = t.status[i];
            if (!(status[i] & TL_ST_PRESENT)) {
                rpm_updated &= ~(1u << i);
                status[i] &= ~TL_ST_RPM_VALID;
            } else if (status[i] & TL_ST_RPM_VALID) {
                rpm_updated |= 1u << i;
            } else if ((rpm_updated & (1u << i)) && abs((int)rpm[i]) != abs((int)t.rpm[i])) {
                rpm_updated &= ~(1u << i); // A changed placeholder is not the measured sample.
            }
            rpm[i] = t.rpm[i];
        }
        s_pico_uptime = t.uptime_ms;
        s_last_tlm_ms = millis();
        got = true;
    }
    if (cursor + 1 == total && batch[cursor] != TL_MAGIC_TLM_0) ++cursor;
    s_rx_idx = total - cursor;
    if (s_rx_idx && cursor) memmove(batch, batch + cursor, s_rx_idx);
    if (got) {
        for (int i = 0; i < TL_NUM_THRUSTERS; ++i)
            if (rpm_updated & (1u << i)) status[i] |= TL_ST_RPM_VALID;
    }
    return got;
}

bool linkOk() { return s_last_tlm_ms != 0 && (millis() - s_last_tlm_ms) < PICO_LINK_TIMEOUT_MS; }

void escStats(tl_esc_stats_t& frame, tl_edt_t& edt, uint32_t& stamp_ms) {
    if (!linkOk() || !s_esc_stats_stamp_ms || millis() - s_esc_stats_stamp_ms >= TL_ESC_STALE_MS) {
        stamp_ms = 0;
        return;
    }
    if (stamp_ms != s_esc_stats_stamp_ms) frame = s_esc_stats;
    if (stamp_ms != s_esc_stats_stamp_ms || edt.schema != s_edt.schema) edt = s_edt;
    stamp_ms = s_esc_stats_stamp_ms;
}

// Only for an already qualified run. Never renew the actual identity timestamp
// or use this in pre-arm, telemetry publication or after a recovery boundary.
bool continuousIdentity() {
    return linkOk() && s_identity_stamp_ms && s_identity.protocol_rev == TL_PROTOCOL_REV;
}

bool buildIdentity(tl_identity_t& identity, uint32_t& stamp_ms) {
    const bool valid = linkOk() && s_identity_stamp_ms &&
                       millis() - s_identity_stamp_ms < TL_ID_TIMEOUT_MS;
    identity = valid ? s_identity : tl_identity_t{};
    stamp_ms = valid ? s_identity_stamp_ms : 0;
    return valid;
}

bool rpmEvidence(tl_rpm_evidence_t& frame, uint64_t& stamp_us, uint16_t& epoch) {
    const uint64_t now = (uint64_t)esp_timer_get_time();
    if (s_rpm_evidence_stamp_us && now - s_rpm_evidence_stamp_us >= (uint64_t)PICO_LINK_TIMEOUT_MS * 1000)
        invalidateRpmEvidence();
    const bool valid = linkOk() && s_rpm_evidence_stamp_us;
    frame = valid ? s_rpm_evidence : tl_rpm_evidence_t{};
    stamp_us = valid ? s_rpm_evidence_stamp_us : 0;
    epoch = s_rpm_evidence_epoch;
    return valid;
}

// "SILENT" = no bytes at all (Pico stopped/reset) vs "NOISE" = bytes arriving but CRC-failing.
bool bytesRecent() { return (millis() - s_last_byte_ms) <= 150; }

// Flush stale/partial RX and reset framing so re-lock after a gap is clean (no buffered junk).
void resyncRx() {
    // Discard only the queued snapshot so a live sender cannot prolong recovery.
    int remaining = s_uart.available();
    uint8_t discarded[256];
    while (remaining > 0) {
        const size_t count = s_uart.read(discarded, min((size_t)remaining, sizeof(discarded)));
        if (!count) break;
        remaining -= count;
    }
    s_rx_idx = 0;
    s_identity_stamp_ms = 0;
    s_esc_stats_stamp_ms = 0;
    invalidateRpmEvidence();
}

uint32_t flapCount() { return ++s_flap_count; }   // call once per drop; returns new count
uint32_t picoUptime() { return s_pico_uptime; }   // last Pico uptime_ms reported
uint32_t picoResetSequence() { return s_pico_reset_seq; }

}  // namespace thruster_link
