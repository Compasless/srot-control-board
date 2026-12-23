# Contributing to Hengla

This code moves real thrusters with people in the water. A change that looks like a
simplification has more than once been a guard someone removed, so read
[AGENTS.md](../AGENTS.md) first: one page of rules, each with the reason it exists.

## Set up

Python 3, a C++17 `g++`, and [PlatformIO](https://platformio.org/). Clone
[arati_ws](https://github.com/Compasless/arati_ws) beside this repository if you touch the wire.

```sh
./hengla check           # the host tests, about a minute
./hengla build           # the vehicle image and the Pico
./hengla same            # a refactor must give the same bytes as main
./hengla arati --bench   # Arati's wire checks, and its bench flown on your controllers
```

None of these opens a port or flashes a board.

## A change

1. **One finding, one pull request.** Fill the template; "Not verified" is the most useful part.
2. **Test the real source.** `test/host/` compiles production files, not copies. A new test has to
   fail once, on the defect it is for, before it counts.
3. **Say where it was checked:** host, bench without propellers, or water. A water result belongs to
   the hull and build it was measured on.
4. **The documents change in the same commit** as the behaviour they describe. A dated record goes in
   `docs/history/`.
5. **If the wire changes, both sides change together.** Open the matching pull request in `arati_ws`
   (or Bondor) and link the two. Say what a side that has not been updated will see.

## What has to pass

| Check | What it proves |
|---|---|
| Host checks | the controllers, the parser, arming and failsafes behave, without a board; the documents' links land |
| Arati on this firmware | the companion still agrees with every shared constant, and still flies its bench on this code |
| Firmware builds | every image compiles with its drivers linked |
| esp32-icm-arati boots in QEMU | the vehicle image starts its tasks without a panic |

Security problems go through [SECURITY.md](../SECURITY.md), never a public issue.
