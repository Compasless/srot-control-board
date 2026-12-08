# Command ownership and persistence

`Task_MAVLink` is the sole runtime owner of MAVLink command dispatch, parameter
NVS transactions and deferred calibration/tune saves. UART requests dispatch on
that task. `Task_LoRaSD` parses incoming frames and enqueues complete messages; it
does not call the handlers or open the shared `Preferences` object.

The static inbox holds four ordinary records and one reserved DISARM record.
Each carries the complete MAVLink message, its actual receive time and its
origin. A short ESP32 `portMUX` protects only the bounded copy and indices.
No handler, state mutex, UART or NVS operation runs under that spinlock. One
communications pass drains at most four inbox records and accepts at most four
decoded UART messages before servicing periodic work. This bounds dispatch
count and leaves handler duration and byte parsing to their own limits.

A valid DISARM takes priority and cancels prior queued commands and pilot input.
A full ordinary inbox withholds the LoRa admission receipt. An expired command
that had already been admitted receives `TEMPORARILY_REJECTED`; a cancelled
command receives `CANCELLED`. An arm or disarm that times out waiting for the
control-state lock reports `TEMPORARILY_REJECTED` so the client can retry.
Heartbeat and manual records keep their receive timestamp, so delayed dispatch
cannot manufacture current link presence or extend the pilot freshness window.

Source and target identities remain in the copied frame. Replies still use UART
and the enabled LoRa downlink tap. The radio admission receipt confirms that
the inbox accepted a transaction. The terminal MAVLink outcome and fresh
vehicle state confirm whether DISARM took effect.

## What ownership fixes

The previous two tasks could overlap `begin`, reads/writes and `end` on the same
`Preferences` instance. A second `begin` could fail and its `end` could close the
first caller's handle. Serial dispatch removes that shared-handle interleaving.
The host regression injects a LoRa parameter request during a real `params::set`
transaction and verifies that it runs only after the first transaction closes.

This does not make flash writes real time. On the classic ESP32, flash access can
block the other CPU while caches are unavailable. Moving the API caller to Core 0
does not isolate Core 1. Upstream issue #47 still requires an armed-write policy
and measured blackout handling. Live `g_params` also has writers on both cores;
there is no multi-field configuration transaction in this change.

The regression covers queue full/empty, FIFO identities and timestamps, bounded
drain under refill, expiry across timer wrap and deterministic NVS interleaving.
It does not simulate SMP scheduling or establish the duration of flash stalls.
