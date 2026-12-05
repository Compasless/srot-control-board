// =============================================================================
//  drivers/lora_mission — implementation (sandeepmistry/LoRa)
// =============================================================================

#include "drivers/lora_mission.h"
#include <LoRa.h>
#include "config.h"
#include "comms/params.h"
#include "comms/ui_log.h"

namespace lora_mission {

// Radio band/config comes from shared/lora_telem_proto.h (LORA_FREQ_HZ/BW/SF/CR) so
// the control board and the ground station always match.
static const uint8_t REG_VERSION  = 0x42;    // SX127x version register → must read 0x12
static const uint32_t RETRY_MS    = 2000;    // re-probe cadence while the module is down

static Waypoint  s_wp[MAX_WAYPOINTS];
static bool      s_have[MAX_WAYPOINTS];
static uint8_t   s_total = 0;
static bool      s_ready = false;
static bool      s_ok = false;
static SPIClass* s_spi = nullptr;            // stashed so poll() can retry begin()
static uint32_t  s_last_try = 0;
static void (*s_uplink_cb)(const uint8_t*, int, float) = nullptr;
static int s_cs = PIN_LORA_CS;
static bool s_tx = false;
static uint32_t s_tx_ms = 0;

// Raw SX127x register read (the LoRa lib keeps readRegister private). Read = addr with
// MSB clear, then clock a dummy byte. Used only for the version-register diagnostic.
static uint8_t readRegRaw(int cs, uint8_t addr) {
    pinMode(cs, OUTPUT);
    s_spi->beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
    digitalWrite(cs, LOW);
    s_spi->transfer(addr & 0x7F);
    uint8_t v = s_spi->transfer(0x00);
    digitalWrite(cs, HIGH);
    s_spi->endTransaction();
    return v;
}

// One detection attempt: (re)attach SPI + pins and check the version register. On
// success the radio is put into continuous RX. Non-blocking, cheap.
static bool tryBegin() {
    if (!s_spi) return false;
    s_cs = params::pinOr(g_params.pin_loracs, PIN_LORA_CS, true);
    LoRa.setSPI(*s_spi);
    // LoRa RST is wired to EN (PIN_LORA_RST = -1 → the driver won't toggle a GPIO), so a
    // stuck module can't be soft-reset without rewiring — the retry covers late/loose power.
    LoRa.setPins(s_cs, PIN_LORA_RST, params::pinOr(g_params.pin_loradio, PIN_LORA_DIO0));
    if (LoRa.begin(LORA_FREQ_HZ) == 1) {
        LoRa.setSignalBandwidth(LORA_BW);     // must match the ground station
        LoRa.setSpreadingFactor(LORA_SF);
        LoRa.setCodingRate4(LORA_CR);
        LoRa.setPreambleLength(8);
        // Hardware payload CRC. The SX127x powers up with RxPayloadCrcOn = 0, so until this
        // was added the radio handed CORRUPTED packets straight to mavlink_parse_char() and
        // to the telemetry decoder. MAVLink's own CRC rejects the bad message, but the
        // damage is already done: the corrupt bytes desynchronise the parser, so the NEXT
        // few good messages are lost too. That is what "the link misses attitude" and
        // "parameter saves are unreliable" were made of.
        //
        // Explicit-header mode carries a CRC-present flag, so this is self-describing — but
        // a receiver without it will still accept a corrupt frame, so BOTH boards must be
        // reflashed together (see the ground station, which enables it identically).
        LoRa.enableCrc();
        LoRa.receive();                       // enter continuous RX
        return true;
    }
    // begin() failed → report the raw version byte so the fault is diagnosable on the OLED:
    //   0x12 = module answers (begin ran early → the retry will catch it)
    //   0x00 = MISO reads low / not driven (MISO / GND / power)
    //   0xFF = MISO floating / no power / MISO not connected
    uint8_t ver = readRegRaw(s_cs, REG_VERSION);
    char b[24]; snprintf(b, sizeof(b), "LoRa? v=0x%02X", ver);
    ui_log::set(b);
    return false;
}

bool begin(SPIClass* spi) {
    s_spi = spi;
    s_last_try = millis();
    s_ok = tryBegin();
    if (s_ok) ui_log::set("LoRa OK");
    return s_ok;
}

void setUplinkHandler(void (*cb)(const uint8_t*, int, float)) { s_uplink_cb = cb; }

bool sendRaw(const uint8_t* buf, uint16_t len) {
    if (!s_ok || s_tx || !len || !LoRa.beginPacket()) return false;
    LoRa.write(buf, len);
    LoRa.endPacket(true);
    s_tx = true;
    s_tx_ms = millis();
    return true;
}

bool transmitting() { return s_tx; }

void poll() {
    if (!s_ok) {
        // Module down: re-probe every RETRY_MS so a late/loose/reconnected radio comes up
        // without a reboot (→ OLED "L" turns solid). Time-gated: never stalls the task loop.
        uint32_t now = millis();
        if (now - s_last_try >= RETRY_MS) {
            s_last_try = now;
            if (tryBegin()) { s_ok = true; ui_log::set("LoRa OK"); }
        }
        return;
    }
    // Poll IRQ flags without calling parsePacket on an idle radio. That library call
    // would change RX_CONTINUOUS to RX_SINGLE and leave gaps between poll iterations.
    const uint8_t irq = readRegRaw(s_cs, 0x12);
    if (s_tx) {
        if (!(irq & 0x08) && millis() - s_tx_ms < LORA_SLOT_MS) return;
        s_tx = false;
        LoRa.receive();
        return;
    }
    if (!(irq & 0x40)) return;
    const int sz = LoRa.parsePacket();

    uint8_t buf[LORA_UPLINK_MAX];
    int n = 0;
    for (; n < sz && n < (int)sizeof(buf) && LoRa.available(); ++n) buf[n] = (uint8_t)LoRa.read();
    const float snr = LoRa.packetSnr();
    LoRa.receive();
    if (n <= 0 || n != sz) return;

    // Classify by the first byte: 0xFD = MAVLink v2 uplink (commands / joystick from the
    // ground station) → hand to the uplink handler; 0xC5 = our own telemetry class (ignore);
    // otherwise a 14-byte mission chunk.
    if (buf[0] == LORA_UPLINK_MAGIC) { if (s_uplink_cb) s_uplink_cb(buf, n, snr); return; }
    if (buf[0] == 0xFD) return;  // v1 ground firmware must be updated with the board
    if (buf[0] == LORA_TELEM_MAGIC0) return;
    if (n < 14) return;

    uint8_t seq = buf[0];
    uint8_t total = buf[1];
    if (seq >= MAX_WAYPOINTS || total == 0 || total > MAX_WAYPOINTS) return;

    Waypoint wp;
    memcpy(&wp.x, &buf[2], 4);
    memcpy(&wp.y, &buf[6], 4);
    memcpy(&wp.z, &buf[10], 4);
    s_wp[seq] = wp;
    s_have[seq] = true;
    s_total = total;

    const uint8_t ack[] = {0xA5, seq};
    sendRaw(ack, sizeof(ack));

    // Mission complete when every chunk 0..total-1 has arrived.
    bool all = true;
    for (uint8_t i = 0; i < total; ++i) if (!s_have[i]) { all = false; break; }
    s_ready = all;
}

bool missionReady() { return s_ready; }
uint16_t waypointCount() { return s_ready ? s_total : 0; }

bool getWaypoint(uint16_t i, Waypoint& wp) {
    if (i >= s_total || !s_have[i]) return false;
    wp = s_wp[i];
    return true;
}

bool healthy() { return s_ok; }

}  // namespace lora_mission
