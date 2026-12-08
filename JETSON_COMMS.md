# SROT companion communications reference

See the [companion communications reference](COMPANION_COMMS.md).

Hengla reports behaviour revision 16. The paired Mongla `move_arc` entry point in
`mongla_ws` PR #619 requires that revision, including the signed ARC selector fix.
Its firmware mirror and source pin advance with this integration.

The paired Hengla and `srot_power_subsystem` ESP-NOW startup sets Arduino's sleep
preference before enabling STA. Receiver startup failures enter the existing retry
path. Companion power admission still requires fresh telemetry. Existing packet
fields, voltage units and receiver tuning apply.
