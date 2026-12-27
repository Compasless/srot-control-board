// =============================================================================
//  BNO085 I2C transport and CEVA SH-2 report dispatch
// =============================================================================

#include "drivers/bno085.h"
#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include <sh2.h>          // sh2_setCalConfig / sh2_saveDcdNow — see saveCalibration()
#include <sh2_err.h>
#include <sh2_SensorValue.h>
#include <esp_system.h>
#include <string.h>
#include "config.h"
#include "control/body_frame.h"

namespace bno085 {

// Adafruit's I2C transport does not use H_INTN. The sensor task checks the
// configured GPIO before draining SH-2 packets.
class BnoSession final : public Adafruit_BNO08x {
public:
    explicit BnoSession(int8_t resetPin) : Adafruit_BNO08x(resetPin) {}

    bool connect(uint8_t address) {
        close();
#ifdef SROT_ICM42605
        address_ = address;
#endif
        return begin_I2C(address, &Wire);
    }

protected:
    bool _init(int32_t sensorId) override {
        // Adafruit can return false after sh2_open allocated the SHTP session.
        // Its HAL open callback runs only once that allocation exists.
        transportOpen_ = _HAL.open;
        _HAL.open = recordOpen;
        transportWrite_ = _HAL.write;
        _HAL.write = writePacket;
#ifdef SROT_ICM42605
        _HAL.read = readPacket;
#endif
        const bool ready = Adafruit_BNO08x::_init(sensorId);
        _HAL.open = transportOpen_;
        if (!ready) close();
        return ready;
    }

private:
    static int recordOpen(sh2_Hal_t* hal) {
        sessionOpen_ = true;
        return transportOpen_(hal);
    }

#ifdef SROT_ICM42605
    // SHTP over I2C in short transactions, so the ICM is never locked off the shared
    // bus for longer than one of them. Adafruit's transport reads 128 bytes at a time:
    // nearly 3 ms at 400 kHz, longer than the ICM's 2 ms sample period at 500 Hz, so a
    // read in flight at an ICM edge cost that sample (ICM_MISS, measured-bars 127). The
    // BNO repeats the 4-byte SHTP header at the start of every read, so a packet can be
    // taken in pieces: the first holds the header and cargo, each later one 4 bytes of
    // repeated header and then the next cargo. The ICM task outranks this one, so it
    // takes the port between pieces.
    static constexpr size_t pieceBytes = 32;   // about 0.8 ms on the wire

    static bool readPiece(uint8_t* into, size_t count) {
        if (Wire.requestFrom(address_, count, true) != count) return false;
        for (size_t i = 0; i < count; ++i) into[i] = Wire.read();
        return true;
    }

    static int readPacket(sh2_Hal_t*, uint8_t* data, unsigned len, uint32_t*) {
        // Bus or scheduler delays can still stretch a piece. Only the sensor task uses
        // Wire's timeout, and the ICM submits its own transactions with a separate deadline.
        constexpr uint16_t bnoReadTimeoutMs = 8;
        const uint16_t previous = Wire.getTimeOut();
        const bool extend = previous < bnoReadTimeoutMs;
        if (extend) Wire.setTimeOut(bnoReadTimeoutMs);
        const int received = readPieces(data, len);
        if (extend) Wire.setTimeOut(previous);
        return received;
    }

    static int readPieces(uint8_t* data, unsigned len) {
        uint8_t header[4];
        if (!readPiece(header, sizeof header)) return 0;
        const size_t size = (header[0] | header[1] << 8) & 0x7fff;
        if (size > len) return 0;          // as Adafruit's transport: SH-2 reads again
        if (size < sizeof header) return 0;
        size_t done = size < pieceBytes ? size : pieceBytes;
        if (!readPiece(data, done)) return 0;
        uint8_t piece[pieceBytes];
        while (done < size) {
            const size_t cargo = size-done < pieceBytes-4 ? size-done : pieceBytes-4;
            if (!readPiece(piece, cargo+4)) return 0;
            memcpy(data+done, piece+4, cargo);
            done += cargo;
        }
        return static_cast<int>(size);
    }
    static uint8_t address_;
#endif

    static int writePacket(sh2_Hal_t* hal, uint8_t* data, unsigned len) {
        const int written = transportWrite_(hal, data, len);
        // The Adafruit I2C HAL has already attempted the synchronous transfer.
        // Returning zero to SHTP starts its indefinite backpressure retry.
        return (written >= 0 && static_cast<unsigned>(written) != len) ? SH2_ERR_IO : written;
    }

    void close() {
        if (sessionOpen_) sh2_close();
        sessionOpen_ = false;
    }

    // The SH-2 library owns a single global session. Only the sensor task calls it.
    static int (*transportOpen_)(sh2_Hal_t*);
    static int (*transportWrite_)(sh2_Hal_t*, uint8_t*, unsigned);
    static bool sessionOpen_;
};

int (*BnoSession::transportOpen_)(sh2_Hal_t*) = nullptr;
int (*BnoSession::transportWrite_)(sh2_Hal_t*, uint8_t*, unsigned) = nullptr;
bool BnoSession::sessionOpen_ = false;
#ifdef SROT_ICM42605
uint8_t BnoSession::address_ = I2C_ADDR_BNO085;
#endif

static BnoSession s_bno(PIN_BNO_RESET);
static bool s_ok = false;
static Sample* s_poll_sample = nullptr;
static bool s_poll_updated = false;
static void handleReport(void*, sh2_SensorEvent_t* event);

// Reset-recovery state: after a reset, ignore rotation vectors for a short window
// (the identity/converging garbage) and hold the last-good attitude. Kept short
// (150 ms) so any residual reset is a brief blip, not a multi-second freeze — the
// primary defence is now fewer reports + a quieter bus (below), which should make
// resets rare in the first place.
static const uint32_t RECOVERY_MS = 150;
static uint32_t s_recovery_until = 0;
static uint32_t s_reset_count = 0;
static uint32_t s_last_attitude_ms = 0;
static uint32_t s_session_start_ms = 0;
static bool     s_attitude_current = false;

// Report intervals. Attitude + rate run at the sensor's 400 Hz maximum, which the
// 500 Hz sensor task oversamples cleanly (the 500 Hz control loop is what consumes
// them). Gravity is only used by level/accel calibration and changes slowly, so it
// stays at 50 Hz to keep the SHTP link lightly loaded. 400 Hz is only safe because
// the INT pin IS wired (PIN_BNO_INT) and reads are INT-gated — without INT this rate
// pushes the polled link toward desync/resets, so drop to 200 Hz if INT is ever lost.
#ifdef SROT_ICM42605
static const uint32_t REPORT_FAST_US = 10000;   // 100 Hz reference and diagnostics on the shared bus
#else
static const uint32_t REPORT_FAST_US = 2500;    // 400 Hz — rotation + gyro (sensor max)
#endif
static const uint32_t REPORT_SLOW_US = 20000;   // 50 Hz  — gravity (cal only)

// INT pin (H_INTN, active-LOW). The Adafruit I2C driver ignores INT, so we gate our
// own polling on it: read only when the sensor asserts data-ready. -1 = poll blind.
static int s_int_pin = PIN_BNO_INT;
static uint32_t s_last_event_ms = 0;   // last time getSensorEvent() returned data

static uint32_t s_enable_fail = 0;     // enableReport() rejections (diagnostic)

// --- BNO085 Dynamic Calibration Data (DCD) -----------------------------------
//
// THE BUG THIS FIXES: the BNO085 keeps its own hard/soft-iron solution in ITS OWN flash,
// and it is only written when the host explicitly asks. We never asked. So every power
// cycle the part restarted with no magnetic calibration and `mag_accuracy` climbed from 0
// again -- which is exactly the operator's "after some power cycles the magnetometer
// calibration is lost", and also why the one-shot yaw reference (control/yaw_ref) could
// refuse: it requires accuracy >= 2 and accuracy was always 0 for the first minutes.
//
// Note this is a DIFFERENT thing from our CAL_MAG_* rows in NVS_NS_CAL. Those persist
// correctly and always did; they are OUR corrections, applied on top of whatever solution
// the BNO itself has converged to. Saving ours while never saving the sensor's is why the
// symptom looked like "calibration is there but useless".
static uint32_t s_dcd_saves = 0;
static uint32_t s_dcd_last_ms = 0;
static bool     s_dcd_saved_this_boot = false;
static bool     s_dcd_pending_announce = false;
static bool     s_dcd_pending_fail = false;
static bool     s_calcfg_ok = false;
static bool     s_calcfg_became_ok = false;   // announce the late success once
// Never write the part's flash more often than this. Flash has finite endurance and the
// accuracy flag can oscillate around a threshold; a save loop would wear it out.
static const uint32_t DCD_MIN_GAP_MS = 60000;
static uint32_t s_reinit_count = 0;    // full begin_I2C() recoveries
// SH-2 numbers each sensor's reports; a gap is a report the BNO made and the host never
// read (its queue overflowed while the bus or this task was busy). Rotation and gyro.
static uint32_t s_lost_reports = 0;
static uint8_t s_last_sequence[2];
static bool s_sequence_known[2];
static void countSequence(unsigned stream, uint8_t sequence) {
    if (s_sequence_known[stream]) s_lost_reports += static_cast<uint8_t>(sequence-s_last_sequence[stream]-1);
    s_last_sequence[stream] = sequence;
    s_sequence_known[stream] = true;
}
static uint32_t s_last_heal_ms = 0;    // rate-limit the self-heal attempts

// Re-issue the report set, checking every return. The BNO08x forgets its enabled
// reports on reset, and enableReport() CAN be rejected (it needs ~90 ms after a reset
// before it accepts sh2_setSensorConfig). wasReset() is a self-clearing latch, so a
// rejected re-enable used to mean the sensor went silent FOREVER with nothing left to
// retry it. Returns true only if every report was accepted.
static bool enableReportsChecked();

static void enableReports() {
    // Minimal report set. Polling BNO08x SHTP over I2C WITHOUT the INT line is
    // fragile — every enabled report multiplies the traffic that can desync and
    // reset the sensor (the "r8" freeze). We enable only what the firmware needs:
    //   GAME_ROTATION_VECTOR → attitude (roll/pitch/yaw)
    //   GYROSCOPE_CALIBRATED → rate control
    //   GRAVITY              → level / accel calibration (calibration::update)
    // Dropped vs. before: LINEAR_ACCELERATION (telemetry-only) and raw
    // ACCELEROMETER (only fed the accuracy flag, now taken from the rotation
    // vector status). This roughly halves the SHTP load.
    enableReportsChecked();
}

static bool enableReportsChecked() {
    bool ok = true;
    if (!s_bno.enableReport(SH2_GAME_ROTATION_VECTOR, REPORT_FAST_US)) ok = false;
    if (!s_bno.enableReport(SH2_GYROSCOPE_CALIBRATED, REPORT_FAST_US)) ok = false;
    if (!s_bno.enableReport(SH2_GRAVITY, REPORT_SLOW_US))              ok = false;
#ifdef SROT_FUSED_DISTANCE
    // Separate low-rate report, with independent freshness, for the bench estimator.
    if (!s_bno.enableReport(SH2_LINEAR_ACCELERATION, 40000))           ok = false;
#endif
#if BNO_USE_MAG
    if (!s_bno.enableReport(SH2_MAGNETIC_FIELD_CALIBRATED, REPORT_SLOW_US)) ok = false;
#endif
    if (!ok) s_enable_fail++;
    return ok;
}

static bool connect() {
    const bool connected = s_bno.connect(I2C_ADDR_BNO085) ||
                           (I2C_ADDR_BNO085 != 0x4B && s_bno.connect(0x4B));
    if (connected) sh2_setSensorCallback(handleReport, nullptr);
    return connected;
}

static bool restart(Sample& out) {
    ++s_reinit_count;
    out.invalidate();
    s_attitude_current = false;
    s_calcfg_ok = false;
    s_ok = connect();
    s_last_heal_ms = millis();
    if (s_ok) {
        enableReportsChecked();
        s_session_start_ms = millis();
        s_recovery_until = s_session_start_ms + RECOVERY_MS;
    }
    return s_ok;
}

// Express the relative game attitude in the same basis as the body gyro.
static bool decodeAttitude(float qr, float qi, float qj, float qk, Sample& out) {
    const float norm2 = qr * qr + qi * qi + qj * qj + qk * qk;
    if (!isfinite(norm2) || norm2 <= 0.0f) return false;
    const float inverse_norm = 1.0f / sqrtf(norm2);
    qr *= inverse_norm; qi *= inverse_norm; qj *= inverse_norm; qk *= inverse_norm;
#if BNO_SWAP_ROLL_PITCH
    // Conjugation by the mount rotation maps (x,y,z) to (y,x,-z).
    const float sensor_x = qi;
    qi = qj;
    qj = sensor_x;
    qk = -qk;
#endif
    const float sqr = qr * qr, sqi = qi * qi, sqj = qj * qj, sqk = qk * qk;
    float sarg = -2.0f * (qi * qk - qj * qr) / (sqi + sqj + sqk + sqr);
    out.roll = atan2f(2.0f * (qj * qk + qi * qr), (-sqi - sqj + sqk + sqr));
    out.pitch = asinf(constrain(sarg, -1.0f, 1.0f));
    out.yaw = atan2f(2.0f * (qi * qj + qk * qr), (sqi - sqj - sqk + sqr));
    out.qw = qr; out.qx = qi; out.qy = qj; out.qz = qk;
    return true;
}

bool begin() {
    // Let the BNO085's internal processor boot. Only a true power-on needs the full 3 s;
    // on a warm reset (EN button / brown-out) the sensor is already booted, so a short
    // settle is enough — this makes the board recover fast after a warm reset instead of
    // stalling the sensor task for 3 s.
    delay(esp_reset_reason() == ESP_RST_POWERON ? 3000 : 300);

    // INT (H_INTN) is an active-LOW push-pull output from the sensor, idle HIGH.
    if (s_int_pin >= 0) pinMode(s_int_pin, INPUT_PULLUP);

    // Wire is already begun by main.cpp on the I2C0 pins at I2C0_FREQ.
    s_ok = connect();
    s_session_start_ms = s_last_heal_ms = millis();
    if (!s_ok) return false;
    enableReports();

    // Ask the part to run dynamic calibration for accel + mag. Without this the DCD never
    // improves, so there would be nothing worth saving. Failure is non-fatal: the sensor
    // still works, it just will not self-calibrate, and saveCalibration() will report it.
    // Without this the DCD never improves, so there is nothing worth saving and mag
    // accuracy stays pinned at 0 for ever. Its result is REPORTED, not assumed: a silent
    // failure here looks exactly like "the calibration will not save".
    // First attempt. It USUALLY FAILS HERE and that is expected: the part needs ~90 ms
    // after a reset before it accepts a config command -- the same reason enableReport()
    // can be rejected right after begin() (see enableReportsChecked). Retried from poll()
    // until it takes; without it the sensor never runs dynamic calibration, mag accuracy is
    // pinned near 0 for ever, and every mag calibration the operator performs is discarded
    // on the next boot. That was the actual cause of "the compass calibration will not save".
    s_calcfg_ok = (sh2_setCalConfig(SH2_CAL_ACCEL | SH2_CAL_MAG) == SH2_OK);

    return true;
}

bool saveCalibration(bool force) {
    if (!s_ok) return false;
    const uint32_t now = millis();
    if (!force && s_dcd_last_ms != 0 && (now - s_dcd_last_ms) < DCD_MIN_GAP_MS) return false;
    // sh2_saveDcdNow() blocks on a command/response round trip; only ever call it from the
    // sensor task, disarmed, never from the flight loop.
    const int rc = sh2_saveDcdNow();
    s_dcd_last_ms = now;
    if (rc == SH2_OK) {
        s_dcd_saves++;
        s_dcd_saved_this_boot = true;
        s_dcd_pending_announce = true;
        return true;
    }
    s_dcd_pending_fail = true;
    return false;
}

bool takeDcdFailAnnounce() { bool a = s_dcd_pending_fail; s_dcd_pending_fail = false; return a; }
bool calConfigOk()         { return s_calcfg_ok; }
bool takeCalConfigAnnounce() { bool a = s_calcfg_became_ok; s_calcfg_became_ok = false; return a; }

bool dcdSavedThisBoot()   { return s_dcd_saved_this_boot; }
uint32_t dcdSaveCount()   { return s_dcd_saves; }
bool takeDcdAnnounce()    { bool a = s_dcd_pending_announce; s_dcd_pending_announce = false; return a; }

bool setMagReportEnabled(bool on) {
    if (!s_ok) return false;
    // interval 0 = disable, per the SH-2 sensor-config contract.
    return s_bno.enableReport(SH2_MAGNETIC_FIELD_CALIBRATED, on ? REPORT_SLOW_US : 0);
}

bool poll(Sample& out) {
    if (!s_ok) {
        // A failed re-open leaves SH-2 closed. Retry from this state without polling it.
        if (millis() - s_last_heal_ms >= 1000) restart(out);
        return false;
    }

    // Retry the calibration-config until the part accepts it. Cheap (a few bytes of SHTP
    // every 2 s, and only until it succeeds) and it is what makes the mag converge at all.
    if (!s_calcfg_ok) {
        static uint32_t s_calcfg_try_ms = 0;
        const uint32_t now = millis();
        if (now - s_calcfg_try_ms >= 2000) {
            s_calcfg_try_ms = now;
            s_calcfg_ok = (sh2_setCalConfig(SH2_CAL_ACCEL | SH2_CAL_MAG) == SH2_OK);
            if (s_calcfg_ok) s_calcfg_became_ok = true;
        }
    }

    if (s_bno.wasReset()) {
        s_sequence_known[0] = s_sequence_known[1] = false;
        out.invalidate();
        s_attitude_current = false;
        // The part needs ~90 ms after a reset before it accepts sh2_setSensorConfig, so
        // the immediate re-enable can be rejected. Don't rely on it: the watchdog below
        // re-issues if no attitude actually arrives. (wasReset() is a self-clearing
        // latch — once consumed there is no second chance from here.)
        enableReportsChecked();
        s_reset_count++;
        s_session_start_ms = millis();
        s_recovery_until = s_session_start_ms + RECOVERY_MS;   // ignore identity garbage
    }

    // --- Self-heal watchdog -------------------------------------------------------
    // Without this, a rejected re-enable (or a wedged SHTP link) leaves the sensor
    // silent forever with nothing to recover it. Escalate: re-issue the reports, then
    // after a couple of seconds re-open the whole SH-2 session. Rate-limited so a truly
    // dead sensor doesn't hammer the I2C bus the rest of the system shares.
    {
        uint32_t now_ms = millis();
        const uint32_t lastProgress = s_attitude_current ? s_last_attitude_ms : s_session_start_ms;
        const uint32_t starvedMs = now_ms - lastProgress;
        const bool starved = starvedMs > 250 && now_ms >= s_recovery_until;
        if (starved && now_ms - s_last_heal_ms > 200) {
            // The 200 ms is counted from the END of the attempt. Both attempts block on the
            // bus (an I2C re-enable or a whole session restart takes hundreds of ms), and a
            // gate stamped at the start re-fires on the very next pass (issue #51).
            if (starvedMs > 2000) {
                restart(out);
                s_last_heal_ms = millis();
                return false;
            }
            enableReportsChecked();
            s_last_heal_ms = millis();
        }
    }

    // A single SHTP packet can carry several reports. Let SH-2 deliver
    // each report before releasing the sample owned by this sensor task.
    s_poll_updated = false;
    s_poll_sample = &out;
    for (int packet = 0; packet < 4; ++packet) {
        if (s_int_pin >= 0 && digitalRead(s_int_pin) != LOW) {
            if (packet != 0 || millis()-s_last_event_ms < 100) break;
        }
        sh2_service();
    }
    s_poll_sample = nullptr;
    return s_poll_updated;
}

static void handleReport(void*, sh2_SensorEvent_t* event) {
    if (!s_poll_sample) return;  // Ignore reports consumed by synchronous commands.
    sh2_SensorValue_t value;
    if (sh2_decodeSensorEvent(&value, event) != SH2_OK) return;
    s_last_event_ms = millis();
    if (s_last_event_ms < s_recovery_until) return;
    auto& out = *s_poll_sample;
    if (value.sensorId == SH2_GAME_ROTATION_VECTOR) countSequence(0, value.sequence);
    else if (value.sensorId == SH2_GYROSCOPE_CALIBRATED) countSequence(1, value.sequence);
    switch (value.sensorId) {
        case SH2_GAME_ROTATION_VECTOR:
            if (!decodeAttitude(value.un.gameRotationVector.real,
                                value.un.gameRotationVector.i,
                                value.un.gameRotationVector.j,
                                value.un.gameRotationVector.k, out)) return;
            // Accel accuracy is taken from the rotation-vector status now that
            // the raw ACCELEROMETER report is disabled.
            out.acc_accuracy = value.status & 0x03;
            s_attitude_current = true;
            s_last_attitude_ms = millis();
            out.attitude_stamp_ms = s_last_attitude_ms;
#ifdef SROT_ICM_CONTROL
            // The I2C SH-2 HAL does not populate a host-clock IRQ timestamp.
            out.attitude_receipt_us = micros();
#endif
            break;
#ifdef SROT_FUSED_DISTANCE
        case SH2_LINEAR_ACCELERATION:
            if (!(value.status & 0x03) ||
                !isfinite(value.un.linearAcceleration.x) || !isfinite(value.un.linearAcceleration.y) ||
                !isfinite(value.un.linearAcceleration.z)) return;
            {
                const auto v = body_frame::fromBno(value.un.linearAcceleration.x,
                                                   value.un.linearAcceleration.y,
                                                   value.un.linearAcceleration.z);
                out.lin_x = v.x; out.lin_y = v.y; out.lin_z = v.z;
            }
            out.linear_stamp_ms = s_last_event_ms;
            break;
#endif
        case SH2_GRAVITY:
            if (!isfinite(value.un.gravity.x) || !isfinite(value.un.gravity.y) ||
                !isfinite(value.un.gravity.z)) return;
            out.gravity_stamp_ms = s_last_event_ms;
            out.grav_x = value.un.gravity.x;
            out.grav_y = value.un.gravity.y;
            out.grav_z = value.un.gravity.z;
            break;
        case SH2_GYROSCOPE_CALIBRATED:
            if (!isfinite(value.un.gyroscope.x) || !isfinite(value.un.gyroscope.y) ||
                !isfinite(value.un.gyroscope.z)) return;
            out.gyro_stamp_ms = s_last_event_ms;
            {
                // The same map as the attitude: a rate and an angle that disagree about
                // the sense of yaw make the inner and outer loops fight.
                const auto v = body_frame::fromBno(value.un.gyroscope.x, value.un.gyroscope.y,
                                                   value.un.gyroscope.z);
                out.gyro_x = v.x; out.gyro_y = v.y; out.gyro_z = v.z;
            }
            out.gyro_accuracy = value.status & 0x03;
            break;
        case SH2_MAGNETIC_FIELD_CALIBRATED:
            if (!isfinite(value.un.magneticField.x) || !isfinite(value.un.magneticField.y) ||
                !isfinite(value.un.magneticField.z)) return;
            out.mag_stamp_ms = s_last_event_ms;
            out.mag_x = value.un.magneticField.x;
            out.mag_y = value.un.magneticField.y;
            out.mag_z = value.un.magneticField.z;
            out.mag_accuracy = value.status & 0x03;
            break;
        default:
            return;
    }
    s_poll_updated = true;
}

bool healthy() { return s_ok; }

bool attitudeValid() {
    if (!s_attitude_current) return false;
    if (millis() < s_recovery_until) return false;      // mid-reset recovery
    return (millis() - s_last_attitude_ms) < IMU_STALE_MS;       // fresh fused sample
}

uint32_t resetCount()      { return s_reset_count; }
uint32_t enableFailCount() { return s_enable_fail; }
uint32_t reinitCount()     { return s_reinit_count; }
uint32_t lostReports()     { return s_lost_reports; }

}  // namespace bno085
