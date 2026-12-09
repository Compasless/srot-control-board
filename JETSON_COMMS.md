# SROT companion communications reference

See the [companion communications reference](COMPANION_COMMS.md).

Hengla reports behaviour revision 16. The paired Mongla `move_arc` entry point in
`mongla_ws` PR #619 requires that revision, including the signed ARC selector fix.
Its firmware mirror and source pin advance with this integration.

The paired Mongla battery-health consumer receives `BAT_COMP`, the filtered pack
fraction used by allocation. Missing or non-finite voltage retains a valid fraction
while armed and clears it while disarmed. Invalid compensation voltage bounds
disable compensation. Existing tuning units apply.

The paired Hengla and `srot_power_subsystem` ESP-NOW startup sets Arduino's sleep
preference before enabling STA. Receiver startup failures enter the existing retry
path. Companion power admission still requires fresh telemetry. Existing packet
fields, voltage units and receiver tuning apply.

COMMAND_LONG, COMMAND_INT and PARAM_SET accept target system 0/1 and component
0/1. Foreign targets are ignored, including queued command expiry/cancellation
replies. SET_MODE accepts target system 0/1. Every immediate COMMAND_ACK now
names the requester's system/component, including token-less commands and reboot.
Mongla and Bondor consumers must match ACK command and requester identity.
A foreign component's DISARM cannot evict queued pilot intent. Payload constants,
parameter values and tuning units retain their current meanings.

SET_MODE now returns a requester-addressed COMMAND_ACK with command
MAV_CMD_DO_SET_MODE (176), including denied modes and temporary state/calibration
contention. Queued expiry/cancellation uses the same ACK. Successful changes
request an immediate heartbeat. DO_SET_MODE validates a whole supported custom
mode before narrowing. Surface failsafe retains priority. SET_MODE retains its
existing custom_mode interpretation regardless of base_mode. Host mode clients
must check the ACK and confirm the resulting heartbeat mode.

SYS_STATUS.errors_comm now reports cumulative USB MAVLink parser failures,
saturating at 65535. drop_rate_comm reports parser failures divided by decoded
frames plus parser failures in centi-percent over each elapsed one-second-or-longer
reporting window. An idle window returns zero. These fields cover the direct USB
parser, with CRC/signature failures included. Missing sequence numbers, random
bytes outside a recognized frame and physical LoRa packet loss are unmeasured.
