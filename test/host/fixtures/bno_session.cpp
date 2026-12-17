#define SROT_ICM42605
#include <cassert>
#include <cstdio>
#include <cstring>
#include "drivers/bno085.h"

struct sh2_Hal_t {
    int (*open)(sh2_Hal_t*);
    int (*write)(sh2_Hal_t*, uint8_t*, unsigned);
    int (*read)(sh2_Hal_t*, uint8_t*, unsigned, uint32_t*);
};

enum class Attempt { Ready, NoAck, NoSlot, ProductIdError };
static Attempt attempt = Attempt::Ready;
static bool allocated;
static unsigned opened, closed, probes, polls, reportWrites, transportWrites;
static int sendResult;
// The BNO's SHTP over I2C: every read starts with a 4-byte header for what remains,
// with the continuation bit set after the first; the cargo follows.
static struct MockWire {
    uint16_t timeout = 50;
    uint16_t getTimeOut() const { return timeout; }
    void setTimeOut(uint16_t value) { timeout = value; }
    uint8_t packet[200]{};
    size_t size = 0, consumed = 0, maxRequest = 0, requests = 0, shortAt = 0;
    uint8_t reply[64]{};
    size_t replyAt = 0;
    uint16_t timeoutSeen = 0;
    void load(size_t bytes) {
        size = bytes; consumed = requests = maxRequest = 0;
        for (size_t i = 4; i < size; ++i) packet[i] = uint8_t(i*7+3);
        packet[0] = size & 0xff; packet[1] = size >> 8;
    }
    size_t requestFrom(uint8_t, size_t count, bool) {
        assert(count <= sizeof reply);
        timeoutSeen = timeout;
        ++requests;
        if (count > maxRequest) maxRequest = count;
        if (shortAt && requests == shortAt) return count-1;
        const size_t remaining = size-4-consumed;
        const uint16_t header = consumed ? uint16_t((remaining+4) | 0x8000) : uint16_t(size);
        reply[0] = header & 0xff; reply[1] = header >> 8; reply[2] = packet[2]; reply[3] = packet[3];
        const size_t cargo = count > 4 ? count-4 : 0;
        for (size_t i = 0; i < cargo; ++i)
            reply[4+i] = consumed+i < size-4 ? packet[4+consumed+i] : 0;
        consumed += cargo < remaining ? cargo : remaining;
        replyAt = 0;
        return count;
    }
    uint8_t read() { return reply[replyAt++]; }
} Wire;
constexpr int I2C_ADDR_BNO085 = 0x4A;
constexpr int PIN_BNO_RESET = -1;
struct sh2_SensorEvent_t { unsigned family; };
static void (*reportCallback)(void*, sh2_SensorEvent_t*) = nullptr;
static int sh2_setSensorCallback(void (*callback)(void*, sh2_SensorEvent_t*), void*) {
    reportCallback = callback;
    return 0;
}
static void sh2_service() {
    assert(allocated && reportCallback);
    ++polls;
    sh2_SensorEvent_t attitude{0}, rate{1};
    reportCallback(nullptr, &attitude);
    reportCallback(nullptr, &rate);
}
constexpr uint8_t SH2_CAL_ACCEL = 1, SH2_CAL_MAG = 2;
constexpr int SH2_OK = 0, SH2_ERR_IO = -4;

static void sh2_close() {
    assert(allocated);
    allocated = false;
    ++closed;
}

static int sh2_setCalConfig(uint8_t) {
    assert(allocated);
    return SH2_OK;
}

class Adafruit_BNO08x {
public:
    explicit Adafruit_BNO08x(int8_t) {}
    bool begin_I2C(uint8_t, MockWire*) {
        ++probes;
        if (attempt == Attempt::NoAck) return false;
        _HAL.open = [](sh2_Hal_t*) { return 0; };
        _HAL.write = [](sh2_Hal_t*, uint8_t*, unsigned) {
            ++transportWrites;
            return sendResult;
        };
        _HAL.read = [](sh2_Hal_t*, uint8_t*, unsigned, uint32_t*) {
            assert(!"the ICM build replaces Adafruit's 128-byte transport");
            return 0;
        };
        return _init(0);
    }

    int mockRead(uint8_t* packet, unsigned len) {
        uint32_t time = 0;
        return _HAL.read(&_HAL, packet, len, &time);
    }

    int mockSend() {
        uint8_t packet[5]{};
        return _HAL.write(&_HAL, packet, sizeof(packet));
    }

    bool wasReset() {
        assert(allocated);
        return false;
    }

protected:
    virtual bool _init(int32_t) {
        assert(!allocated);
        if (attempt == Attempt::NoSlot) return false;
        allocated = true;
        ++opened;
        _HAL.open(&_HAL);
        return attempt != Attempt::ProductIdError;
    }

    sh2_Hal_t _HAL{};
};

namespace bno085 {
static bool s_ok = false, s_attitude_current = false;
static bool s_calcfg_ok = false, s_calcfg_became_ok = false;
static uint32_t s_reinit_count, s_reset_count, s_last_heal_ms, s_recovery_until;
static uint32_t s_session_start_ms, s_last_attitude_ms;
static constexpr uint32_t RECOVERY_MS = 150;
static Sample* s_poll_sample = nullptr;
static bool s_poll_updated = false;
static uint32_t s_last_event_ms;
static bool s_sequence_known[2];
static const int s_int_pin = 4;
static void handleReport(void*, sh2_SensorEvent_t* event) {
    assert(s_poll_sample);
    auto& stamp = event->family == 0 ? s_poll_sample->attitude_stamp_ms : s_poll_sample->gyro_stamp_ms;
    stamp = millis();
    s_poll_updated = true;
}

static bool enableReportsChecked() {
    assert(allocated);
    ++reportWrites;
    return true;
}

#include "bno_session.inc"
#include "bno_poll.inc"
}

int main() {
    using namespace bno085;
    Sample sample;
    host_millis = 1000;
    assert(restart(sample) && allocated && reportWrites == 1);
    s_attitude_current = true;
    s_last_attitude_ms = host_millis;
    sample.attitude_stamp_ms = host_millis;
    host_millis += 2101;
    attempt = Attempt::ProductIdError;
    assert(!poll(sample));
    // One old session and both partial opens are closed exactly once.
    assert(!allocated && opened == 3 && closed == 3);
    assert(!sample.attitude_stamp_ms && !s_attitude_current && polls == 0);
    const auto failedProbes = probes;
    host_millis += 900;
    assert(!poll(sample) && probes == failedProbes);
    host_millis += 100;
    attempt = Attempt::NoSlot;
    assert(!poll(sample) && probes == failedProbes + 2 && closed == 3);
    host_millis += 1000;
    attempt = Attempt::NoAck;
    assert(!poll(sample) && !allocated && polls == 0);
    host_millis += 1000;
    attempt = Attempt::Ready;
    assert(!poll(sample) && s_ok && allocated);
    // A newly opened session has a fresh window to deliver its first valid report.
    host_millis += 151;
    assert(poll(sample) && polls == 4 && opened == 4 && closed == 3);
    assert(sample.attitude_stamp_ms == millis() && sample.gyro_stamp_ms == millis());
    assert(!s_poll_sample);
    // A packet arrives whole and in pieces short enough to let the ICM onto the bus.
    for (size_t bytes : {5u, 32u, 33u, 70u, 128u, 190u}) {
        Wire.load(bytes);
        uint8_t got[200]{};
        assert(s_bno.mockRead(got, sizeof got) == int(bytes));
        for (size_t i = 4; i < bytes; ++i) assert(got[i] == Wire.packet[i]);
        assert(Wire.maxRequest <= 32 && Wire.consumed == bytes-4);
        const size_t pieces = bytes <= 32 ? 1 : 1+(bytes-32+27)/28;
        assert(Wire.requests == 1+pieces);
    }
    // The read takes the BNO's timeout and restores the caller's.
    Wire.load(70);
    assert(Wire.getTimeOut() == 50);
    { uint8_t got[200]; assert(s_bno.mockRead(got, sizeof got) == 70); }
    assert(Wire.timeoutSeen == 50 && Wire.getTimeOut() == 50);
    Wire.setTimeOut(4);
    Wire.load(70);
    { uint8_t got[200]; assert(s_bno.mockRead(got, sizeof got) == 70); }
    assert(Wire.timeoutSeen == 8 && Wire.getTimeOut() == 4);
    // A packet larger than SH-2's buffer, or a short piece, is refused whole.
    Wire.load(70);
    { uint8_t got[64]; assert(s_bno.mockRead(got, sizeof got) == 0); }
    Wire.load(70); Wire.shortAt = 3;
    { uint8_t got[200]; assert(s_bno.mockRead(got, sizeof got) == 0 && Wire.getTimeOut() == 4); }
    Wire.shortAt = 0;
    sendResult = 0;
    assert(s_bno.mockSend() == SH2_ERR_IO && transportWrites == 1);
    sendResult = 3;
    assert(s_bno.mockSend() == SH2_ERR_IO && transportWrites == 2);
    sendResult = 5;
    assert(s_bno.mockSend() == 5 && transportWrites == 3);
    puts("BNO recovery: old and partial sessions closed, down polling suppressed, timed re-open PASS");
}
