# Movement outcome and snapshot contract

`MAV_CMD_SROT_MOVE` retains its command ID, parameter mapping and `MV_STATE` phase
values. Admission still records one pending command and returns IN_PROGRESS.
The armed check and command update share one control-state lock; the immediate
heartbeat is emitted only after that lock is released. A failed control-state
snapshot suppresses heartbeat and movement reporting for that pass rather than
publishing zero-initialized armed/mode/result values.

The movement module now retains an outcome separately from its phase:

| Internal outcome | Terminal MAV_RESULT | Terminal progress |
|---|---|---|
| REACHED | ACCEPTED | 100 |
| TIMED_OUT | FAILED | 0 |
| CANCELLED | CANCELLED | 0 |

The control task publishes that outcome together with `mv_done_seq`. Publication
runs outside the AUTO-only branch and retries after a control-lock miss. AUTO
entry retains an unpublished prior outcome. A new movement does not replace it
until the prior sequence/result pair has reached shared state.

The communications task resolves only a matching sequence. Idle phase, an old
completion sequence, or a missed snapshot cannot imply success. When a newer
request appears, the previous tracked request is resolved first: with its known
terminal outcome if available, otherwise as cancelled by preemption. Its chosen
result and original requester address survive a TX failure. No state lock is
held during the TX wait. The existing refused-AUTO escape path still produces
FAILED rather than success.

## Timeout and depth

A timeout enters the existing brake tail and retains TIMED_OUT through completion.
It is checked before advancing the DIVE setpoint. Timeout/cancel stops the old
depth goal. A finite depth measurement may become the hold target only while
valid under the existing `DEPTH_STALE_MS` check. Otherwise the last ramp value is
held and the existing sensor-invalid/failsafe logic determines vehicle behavior.
The cached input's age is checked every cycle, including a sensor-lock miss.
No depth threshold, gain or braking constant changed.

## Remaining limits

UART acceptance is not receiver acknowledgement. The state and ACK protocol still
carry one current request rather than a queue of transaction IDs. A request may
carry a token (`SROT_MOVE` param6, see `COMPANION_COMMS.md`, *Request token*), and
every ACK for it then names it, so a client can tell a late result of one request
from the result of the next. The token does not add a queue:
Multiple preemptions between communications observations cannot all be retained.
A received command that is disarmed before the control task starts it is part of
the broader queued-arming problem in upstream #75; this result repair does not
claim to solve that race or provide an output-task control watchdog.

Clients must resolve FAILED and CANCELLED distinctly from ACCEPTED and keep an
independent timeout for missing results. `MV_STATE = 0` is only a phase report.
Timed translation/braking has no vehicle position or velocity feedback, so a
successful timer completion is not proof of traveled distance or zero motion.

The host fixture compiles the actual movement module and complete production
command, snapshot, start/publication and reporting blocks. It covers reached,
timeout, cancel, stale/non-finite depth, snapshot/lock misses, retained publication,
late first observation, sequence mismatch and terminal TX retry across preemption.
It is not a full RTOS or vehicle dynamics simulation.
