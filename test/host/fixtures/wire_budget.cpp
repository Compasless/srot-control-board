#include <cassert>
#include <cstdint>

// The sensor task's Wire budget covers the Bar30 as well as the BNO. In ICM
// builds the patched ESP-IDF driver skips a transfer whose budget is used up
// waiting behind the ICM for the port; at 4 ms that skipped about 43 Bar30
// transactions a minute at rest, each a counted failure with a 500 ms backoff,
// and runs of them withdrew depth ("NC" on the display). At the BNO's 8 ms
// minimum the bench measured none at rest.
struct FakeWire { uint16_t timeout = 50; void setTimeOut(uint16_t value) { timeout = value; } } Wire;

int main() {
#include "bno_read_budget.inc"
#include "sensor_wire_budget.inc"
    assert(Wire.timeout >= bnoReadTimeoutMs);
    return 0;
}
