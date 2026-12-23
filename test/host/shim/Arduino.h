#pragma once
// Host-only API boundary. Clock and I/O are deterministic fixtures, not hardware.
#include <cmath>
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cassert>
#include <map>
#include <string>
#include <vector>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define PI 3.14159265358979323846f
#define TWO_PI (2.0f * PI)
#define DEG_TO_RAD (PI / 180.0f)
#define RAD_TO_DEG (180.0f / PI)
#define constrain(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))
#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
using std::isfinite;
inline uint32_t host_millis = 0;
inline uint32_t millis() { return host_millis; }
#if defined(SROT_ICM_CONTROL) || defined(SROT_ICM42605)
inline uint32_t micros() { return host_millis * 1000u; }
#endif
inline void delay(uint32_t ms) { host_millis += ms; }
inline void delayMicroseconds(uint32_t) {}
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0
#define INPUT_PULLUP 2
inline int host_pin[64]{};
inline void pinMode(int, int) {}
inline void digitalWrite(int pin, int level) { host_pin[pin] = level; }
inline int digitalRead(int pin) { return host_pin[pin]; }
inline int analogRead(int) { return 1500; }
inline unsigned analogReadMilliVolts(int) { return 1340; }
inline int host_serial_room = 1 << 20;
inline unsigned host_serial_written = 0;
inline std::vector<uint8_t> host_serial_input;
inline size_t host_serial_input_pos = 0;
struct HostSerial {
    void begin(int) {}
    void flush() {}
    int availableForWrite() { return host_serial_room; }
    size_t write(const uint8_t*, size_t n) { host_serial_written += n; return n; }
    int available() { return int(host_serial_input.size() - host_serial_input_pos); }
    int read() { return available() ? host_serial_input[host_serial_input_pos++] : -1; }
    template<class... T> void print(T...) {}
    template<class... T> void println(T...) {}
};
inline HostSerial Serial;
struct HostEsp { void restart(); uint32_t getFreeHeap(); };
extern HostEsp ESP;
