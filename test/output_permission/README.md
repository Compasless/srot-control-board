# Output task regression schedules

Run `python3 test/output_permission/run.py`. Requires a C++17 host compiler.
Use `--source /path/to/checkout` to compile that checkout's actual task and headers.

The fixture models clock, mutex outcomes and backend I/O. All production output
task statements execute. It performs no serial I/O and does not emulate the RTOS,
ESP32 instruction timing, electrical DShot, Pico firmware or physical motor stop.

Ten schedules run against each of Pico raw, Pico RPM and RMT. Assertions require
zero output after expiry or lost authority, and no restart merely because an
armed control producer resumes. An explicit fresh disarmed publication must be
observed before a later arm can drive. The rollover case treats timestamp zero as
a valid published time, while the unpublished case exercises the validity bit.
An authoritative disarm remains latched against a stale armed demand but reports
the expected stop at info severity.

See `docs/OUTPUT_PERMISSION.md` for the policy and deployment boundaries.
