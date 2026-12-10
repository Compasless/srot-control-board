#include <cassert>
#include <cstdint>
#include <cstdio>

constexpr int LOW = 0, HIGH = 1;
constexpr int sda = 0, scl = 1;
constexpr int INPUT_PULLUP = 5, PULLUP = 4, OUTPUT_OPEN_DRAIN = 0x13;
constexpr unsigned never = 1000;

static uint32_t now;
static uint32_t firstRise;
static unsigned releaseAfterPulses;
static unsigned holdClockAfterPulse;
static unsigned pulses, stops;
static bool released[2];
static int mode[2];

static uint32_t micros() { return now; }
static void delayMicroseconds(unsigned us) { now += us; }
static void pinMode(int pin, int value) {
    assert(value == (OUTPUT_OPEN_DRAIN | PULLUP) || value == INPUT_PULLUP);
    if (value == INPUT_PULLUP) assert(released[pin]);
    mode[pin] = value;
}
static int digitalRead(int pin) {
    if (!released[pin]) return LOW;
    if (pin == scl) return now >= firstRise && pulses < holdClockAfterPulse;
    return pulses >= releaseAfterPulses;
}
static void digitalWrite(int pin, int value) {
    const bool wasReleased = released[pin];
    if (value == LOW) assert(mode[pin] == (OUTPUT_OPEN_DRAIN | PULLUP));
    released[pin] = value == HIGH;
    if (value == HIGH && !wasReleased) {
        if (pin == scl) ++pulses;
        else if (digitalRead(scl) == HIGH) ++stops;
    }
}
#include "i2c_boot_recovery.inc"

static void setupBus(unsigned releaseSdaOn, uint32_t releaseSclAt, unsigned stretchOn) {
    released[sda] = released[scl] = true;
    mode[sda] = mode[scl] = INPUT_PULLUP;
    now = pulses = stops = 0;
    releaseAfterPulses = releaseSdaOn;
    firstRise = releaseSclAt;
    holdClockAfterPulse = stretchOn;
}

int main() {
    setupBus(0, 0, never);
    assert(i2cBusRecover(sda, scl) && pulses == 0 && stops == 0);
    setupBus(3, 70, never);
    assert(i2cBusRecover(sda, scl) && pulses == 4 && stops == 1);
    setupBus(never, 0, never);
    assert(!i2cBusRecover(sda, scl) && pulses == 9 && stops == 0);
    setupBus(never, never, never);
    assert(!i2cBusRecover(sda, scl) && pulses == 0 && stops == 0 && now < 460);
    setupBus(never, 0, 1);
    assert(!i2cBusRecover(sda, scl) && pulses == 1 && stops == 0);
    setupBus(1, 0, 2);
    assert(!i2cBusRecover(sda, scl) && pulses == 2 && stops == 0);
    assert(mode[sda] == INPUT_PULLUP && mode[scl] == INPUT_PULLUP);
    puts("I2C boot recovery: idle, open-drain clear, stretch, held lines and STOP gating PASS");
}
