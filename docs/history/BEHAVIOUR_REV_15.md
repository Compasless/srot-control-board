# Hengla behaviour revision 15

This records the revision-15 baseline. Current main reports revision 16, whose
additional integration guarantees are described in `COMPANION_COMMS.md`.

`AUTOPILOT_VERSION.middleware_sw_version` and the configuration banner now report
15 in this baseline. Companion software must update its expected behaviour revision in the same
integration. The firmware version remains 0.2.0; `PARAM_DEFAULTS_VER` remains 4.
No persisted tuning is reset and no physical gain or threshold is introduced.

| Area | Observable change |
|---|---|
| Bar30 compensation | MS5837 second-order temperature/pressure compensation is applied in the manufacturer-specified order, including the warm 30BA branch. |
| Physical power knob | Invalid AS5600 reads cut power and latch until a valid OFF position; reason 2 extends the existing kill byte, and KILL_FAULT reports that reason. |
| Disarm/output | Motor-test overrides clear on disarm; both demand publication and backend output suppress throttle when their snapshot is disarmed. |
| RMT startup | The first zero write generates a complete timed DShot stop frame. |
| CoB trim | Integral effort transfers in output units and conserves the already-computed current-cycle demand. |
| MOTOR_DETECT | Sticky run-correlated start/result messages distinguish SUCCESS, FAIL and ABORT, with an eight-motor validity mask. |
| Command ownership | LoRa commands queue to the MAVLink task; stale or full-queue requests are not accepted and receive timestamps survive dispatch. |
| Mission transfer | Requests/count/items/ACKs target the requester, with upload peer and target checks. Mission execution remains absent. |
| Heartbeat/movement | Nested control-lock heartbeat reads are removed; invalid snapshots are not reported; sequence-bound reached/timeout/cancel outcomes survive retry. |
| Actuator selectors | MOTOR_TEST 1–8, SERVO 1–16 and RELAY 0–7 must be finite integers before conversion. |

The new MOTOR_DETECT success guarantee is unavailable on older firmware. A host
must report an unconfirmed operation if the new matching evidence is missing;
direction text or a return to MANUAL/DISARMED is insufficient. Old kill receivers
that interpret nonzero as killed retain their safety meaning for reason 2, but
cannot distinguish an encoder fault.

Contract details are in `COMPANION_COMMS.md`, `MOTOR_DETECT_RESULTS.md`,
`MOVEMENT_RESULTS.md`, `SECOND_BOARD_FAULTS.md` and `COMMAND_DISPATCH.md`.
Offline tests and their hardware limits are in `test/host/README.md`.
