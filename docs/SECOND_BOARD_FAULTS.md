# Power-knob read faults

The second board treats an AS5600 I2C address/write error, short request, short
read buffer, negative byte read, or out-of-range 12-bit angle as a fault. The
same loop pass commands thruster power OFF. There is no new debounce or timing
threshold. The existing angular windows and hysteresis are unchanged.

The fault is latched. A recovered encoder that still reports an ON angle cannot
restore power. The operator must first reach a valid OFF zone beyond the existing
hysteresis, then return to an ON zone. A boot with an unreadable encoder follows
this recovery rule. A boot with a valid encoder retains the existing policy of
adopting its position immediately; power restoration after a board reset remains
a separate operational policy.

`actual_output_state` is now the logical power state. `setPower()` maps it to the
gate level using `SECOND_KILL_ACTIVE_LOW`. The shipped value 0 retains HIGH=ON,
LOW=OFF. Value 1 uses the documented inverse wiring, including the OFF level at
startup and on faults. The wiring must agree with the configured polarity.

## Compatible ESP-NOW extension

The packed packet remains exactly six bytes. The existing kill byte means:

| Value | Meaning | Boolean kill |
|---|---|---|
| 0 | Power live | false |
| 1 | Physical OFF position | true |
| 2 | Encoder fault latched; power cut | true |
| Other nonzero | Unknown reason | true |

The shipped older receiver tests `!=0`; its OLED, MAVLink KILL value and LoRa flag
already consume that Boolean. It continues to indicate killed for value 2 but
cannot identify the reason. The new receiver also reports `KILL_FAULT` as a
`NAMED_VALUE_FLOAT`: 1 for the explicit value-2 encoder fault, 0 when a fresh
packet does not report that reason, and NaN when link freshness is unavailable.
Unknown nonzero reasons still assert KILL. A rising encoder fault also queues a
human-readable status message.

The physical power cut and recovery latch run on the second board and do not
depend on ESP-NOW delivery. The control board uses packet freshness for arming
and runtime output permission. A fresh asserted kill or an UNKNOWN source while
armed resets the controllers, cancels automatic procedures, and latches its
final output gate until a disarmed state is observed and the operator re-arms.
Link expiry never counts as a clear state. The shared receiver snapshot is
protected against mixed value and timestamp updates from the WiFi callback.

Offline tests compile the actual second-board setup/loop and ESP-NOW decoder with
in-memory I2C, GPIO and radio boundaries. They cover read failures, ON recovery,
OFF-then-ON recovery, boot failure, old Boolean receiver semantics, all new reason
codes, unknown nonzero codes and link expiry. MOSFET wiring, I2C timeout duration,
radio delivery and physical power interruption require bench measurements.
