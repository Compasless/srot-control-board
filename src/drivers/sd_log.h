#pragma once

// =============================================================================
//  drivers/sd_log — binary flight logger on the SD card (VSPI, PIN_SDCS)
//
//  Packed fixed-width records appended at the logging rate. Shares VSPI with the
//  LoRa radio (CS arbitration). A new numbered file is opened each boot.
// =============================================================================

#include <Arduino.h>
#include <SPI.h>
#include <stddef.h>
#ifdef SROT_ICM_CONTROL
#include "control_trace.h"
#endif

namespace sd_log {

#pragma pack(push, 1)
struct Record {
    uint32_t t_ms;
    float    qw, qx, qy, qz;   // orientation
    float    gx, gy, gz;       // gyro rad/s
    float    depth;            // m
    int16_t  thr[8];           // DShot values
    uint8_t  mode;
    uint8_t  armed;
    float    pm1, pm2;         // battery V
};
#pragma pack(pop)

bool begin(SPIClass* spi);
void logRecord(const Record& r);
void flush();
bool healthy();
#ifdef SROT_ICM_CONTROL
// Control task produces, LoRa/SD task consumes. No filesystem calls on Core 1.
bool pidAvailable();
void queuePid(const control_trace::Slot* sample, bool enabled);
bool servicePid(uint32_t now);
bool pidRecording();
uint32_t pidDrops();
#endif

}  // namespace sd_log

#ifdef SROT_ICM_VIBRATION_LOG
#include "control/rotation.h"

namespace icm42605 { struct Sample; }
struct ThrusterState;

namespace sd_log {
// ICM samples, ESC evidence and controller tracking on the same ESP32 clock.
// The SD file and direct USB capture use the same little-endian layout.
#ifdef SROT_ICM_CONTROL
constexpr char ICM_MAGIC[] = "SROTICM4";
#else
constexpr char ICM_MAGIC[] = "SROTICM1";
#endif
constexpr unsigned ICM_MAGIC_SIZE = sizeof(ICM_MAGIC) - 1;

struct IcmRecord {
    enum Kind : uint8_t { GYRO = 1, RPM = 2, CONTROL = 3, FILTER = 4 };
    uint64_t stamp_us;
    uint32_t seq;                 // ICM index, Pico epoch, or control record counter
    Kind kind;
    union {
        struct { uint8_t valid_mask, drive_mask, armed; } rpm;
        struct { uint8_t limited_axes, mode, tracking; } control;
        struct { uint8_t status, mode, armed; } filter;
    };
    union {
        struct { float gyro[3], accel[3]; } imu;
        struct { uint16_t magnitude[8]; uint8_t age_ms[8]; } esc;
        struct { float target[3], measured[3]; } rates;
        struct { float before[3], after[3]; } notch;
    };
};
static_assert(sizeof(IcmRecord) == 40, "SROTICM record layout changed");
static_assert(offsetof(IcmRecord, kind) == 12 && offsetof(IcmRecord, imu) == 16,
              "SROTICM field offsets changed");

void queueIcm(const icm42605::Sample& sample, uint32_t sequence);
#ifdef SROT_ICM_CONTROL
void queueIcmControl(IcmRecord& record);
void queueIcmFilter(uint32_t stampUs, rotation::Vector before, rotation::Vector after,
                    uint8_t mode, bool armed, uint8_t status);
#endif
IcmRecord rpmSnapshot(const ThrusterState& thrusters);
#ifdef SROT_ICM_USB_LOG
unsigned drainIcmUsb(IcmRecord* records, unsigned capacity);
#else
bool writeIcmBatch(const IcmRecord& rpm);
#endif
bool icmHealthy();
} // namespace sd_log
#endif
