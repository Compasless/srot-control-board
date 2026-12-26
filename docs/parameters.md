# Parameters: how a value is saved, and what can wipe it

![The life of a parameter: set, saved, kept, reset, erased](media/parameters.svg)

Every tunable value on the board is a parameter. A value is kept in the board's flash, so it survives a power cut and an
ordinary firmware upload. Four things can change it, and only one of them is a mistake you can make by accident.

## The rules that protect a tune

| rule | why | source |
|---|---|---|
| Export from Bondor before any reflash | the file also carries the `CAL_*` sensor calibration | README, "Build & flash" |
| Adding a parameter is free | an absent key takes its default, so no version bump is needed | AGENTS.md |
| Do not bump `PARAM_DEFAULTS_VER` to add one | a bump rewrites every parameter from its default, and has cost four pool sessions | AGENTS.md |
| A save is confirmed when it is written | the board does not say "saved" until the flash holds it | revision 7 |

**Warning:** `pio run -t erase` wipes the `CAL_*` block (accelerometer, magnetometer and level calibration, and the detected
motor directions). A board flashed before the August 2026 partition change needs one erase, then the import of the export.

The full list of parameters, with their defaults and units, is [PARAMETERS.md](../PARAMETERS.md).
