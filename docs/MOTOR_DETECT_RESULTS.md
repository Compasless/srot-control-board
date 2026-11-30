# MOTOR_DETECT results

Selecting `MOTOR_DETECT` still uses the existing flight-mode interface. A run that
actually starts now emits these two `STATUSTEXT` messages, each shorter than the
50-byte MAVLink text field:

```text
MotorDetect start: <run_id>
MotorDetect result: <run_id> <SUCCESS|FAIL|ABORT> valid=<HH>
```

`run_id` is an unsigned 32-bit decimal counter local to this boot. Zero is
reserved; the counter wraps from 4294967295 to 1. `HH` is a two-digit uppercase
hexadecimal mask. Bit 0 corresponds to motor 1, through bit 7 for motor 8. A bit
is set only after that motor's measurement is conclusive and its direction is
committed to calibration RAM. `SUCCESS` requires `valid=FF`. `FAIL` can retain
valid corrections for some motors; it does not request automatic persistence.
`ABORT` records cancellation or leaving the routine. Neither a direction change
nor the MANUAL/DISARMED end state implies success.

The control loop assigns the ID and resets the mask under the calibration mutex.
Start and terminal markers occupy a sticky report slot. The communications task
always transmits a pending start before its terminal result, even when both were
produced before its next snapshot. A new detect cannot replace pending markers.
Each marker is cleared only after the existing bounded UART TX helper accepts
its frame. A TX failure leaves the marker pending for a later pass. A mutex miss
while clearing can cause a duplicate marker with the same ID, which clients
should tolerate. No state mutex is held during a UART wait.

The existing diagnostics remain, frozen at completion:

```text
MotorDetect: <eight direction signs>
MotorDetect eff: <eight effective direction signs>
```

Clients must observe a new start after their request, a matching terminal result,
and a subsequent confirmed MANUAL/DISARMED vehicle state. Missing, malformed or
mismatched markers leave the operation **unconfirmed**. FAIL and ABORT are not
successful calibration. A matching SUCCESS additionally requires all eight
valid bits. Old firmware, which sends only direction lists, cannot confirm this
contract.

## Delivery limits and next interface

UART TX acceptance is not a ground-station acknowledgement. Link loss, receiver
loss, a reset, or the bounded LoRa downlink tap can still lose accepted frames.
The sticky slot is not a persistent outbox, and the boot-local ID is not unique
across resets. SET_MODE carries no client request ID, so concurrent callers and
late messages from an earlier request cannot be completely correlated by this
extension. A client must therefore fail unconfirmed when evidence is incomplete.

A future typed long-running command should carry a caller-supplied request ID,
acknowledge admission separately from completion, retain a queryable result, and
support explicit cancellation. That is a protocol change requiring coordinated
firmware and client implementations; this bounded repair does not implement it.

The host regression compiles the actual calibration module and the complete
reporting block from `mav_stream.cpp`. It covers fast start/abort, a completion
lock miss, TX backpressure, full success, partial validity/FAIL and counter wrap.
It does not validate motor direction physics, sensor freshness or radio delivery.
