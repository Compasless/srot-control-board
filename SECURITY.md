# Security

Report a vulnerability privately: the **Security** tab of this repository, **Report a
vulnerability**. Only the maintainers see it.

Useful in a report: what an attacker needs (the USB cable, a radio in range, a pull request),
what they get, and the commit you read.

**In scope:** anything that arms, moves or keeps the vehicle armed without the operator; anything
that defeats the kill switch, a failsafe or an arming check; the checks in `.github/` that a change
must pass.

**Known, and open on purpose:** the USB link trusts what is plugged into it. LoRa and ESP-NOW are
not authenticated ([#61](https://github.com/Compasless/srot-control-board/issues/61)): anyone in
radio range can send what the ground station or the power board sends. The physical switch cuts
thruster power without this firmware.
