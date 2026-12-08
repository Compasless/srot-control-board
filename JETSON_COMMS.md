# SROT companion communications reference

See the [companion communications reference](COMPANION_COMMS.md).

The paired Hengla and `srot_power_subsystem` ESP-NOW startup sets Arduino's sleep
preference before enabling STA. Receiver startup failures enter the existing retry
path. Companion power admission still requires fresh telemetry. Existing packet
fields, voltage units and receiver tuning apply.
