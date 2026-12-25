#!/usr/bin/env bash
# Boot smoke test in Espressif's QEMU (free, no account, no quota). It proves the
# image boots into its tasks and announces itself; it says nothing about control,
# and no sensor, Pico or ESC is attached.
#
#   test/qemu/boot.sh ENV SECONDS radio|no-radio|hang
#
# radio:    the vehicle image as built. It must print "<version> ready"; the one
#           panic allowed is the radio PHY bring-up, which QEMU does not emulate,
#           decoded from the ELF so a different crash still fails.
#
# QEMU runs with -no-reboot, so it judges one boot, power-on to the first reset.
# After the PHY panic a rebooted image hangs in setup under QEMU (the half-made
# radio survives the reset there); the bench board comes back from the same
# software reset in 1.3 s (srot #233).
# no-radio: ENV built with SROT_QEMU_BOOT (no Wi-Fi PHY, no SAR ADC: QEMU has
#           neither). It must print the banner, stream telemetry and run SECONDS
#           with no panic and no reset.
#
# hang:     ENV built with SROT_QEMU_SPIN_S, whose control loop never returns after that
#           many seconds. The task watchdog must name ControlLoop and reset the board: as
#           the task that is late, or as the one running while the output task it starves is.
#
# QEMU is $QEMU (default qemu-system-xtensa on PATH); extra arguments for it, such
# as -L for its ROM folder, in $QEMU_ARGS.
set -euo pipefail
env_name=$1; seconds=$2; mode=$3
build=.pio/build/$env_name
tools=${PLATFORMIO_CORE_DIR:-$HOME/.platformio}/packages
out=${BOOT_OUT:-$(mktemp -d)}
version=$(sed -n 's/^#define HENGLA_FW_VERSION_STR *"\(.*\)"/\1/p' include/config.h)
test -n "$version"

python3 "$tools/tool-esptoolpy/esptool.py" --chip esp32 merge_bin --fill-flash-size 4MB \
    -o "$out/flash.bin" 0x1000 "$build/bootloader.bin" 0x8000 "$build/partitions.bin" \
    0xe000 "$tools/framework-arduinoespressif32/tools/partitions/boot_app0.bin" \
    0x10000 "$build/firmware.bin" >/dev/null

read -r -a qemu <<< "${QEMU:-qemu-system-xtensa}"
read -r -a qemu_args <<< "${QEMU_ARGS:-}"
log=$out/serial.log
rc=0
timeout "$seconds" "${qemu[@]}" "${qemu_args[@]}" -nographic -machine esp32 -m 4M \
    -drive "file=$out/flash.bin,if=mtd,format=raw" -nic none \
    -serial "file:$log" -monitor none -no-reboot >/dev/null 2>&1 &
pid=$!
# The log's size 10 s before the end: a task that stops streaming shows as no growth.
end=$((SECONDS + seconds - 10))
while kill -0 "$pid" 2>/dev/null && [ "$SECONDS" -lt "$end" ]; do sleep 1; done
before=$(wc -c < "$log" 2>/dev/null || echo 0)
wait "$pid" || rc=$?
# 124: the run ended on time. 0: the guest reset (-no-reboot), judged below.
# Anything else is QEMU itself failing.
if [ "$rc" -ne 124 ] && [ "$rc" -ne 0 ]; then echo "FAIL: QEMU exited $rc"; exit 1; fi
echo "serial log: $log ($(wc -c < "$log") bytes)"

grep -aq "$version ready" "$log" || { echo "FAIL: no '$version ready' banner"; exit 1; }
resets=$(grep -ac 'rst:0xc\|rst:0x8\|rst:0x7\|rst:0x10' "$log" || true)
[ "$rc" -eq 0 ] && resets=$((resets + 1))      # -no-reboot: QEMU left at the reset
panics=$(grep -ac 'Guru Meditation\|abort() was called\|Backtrace:' "$log" || true)
if [ "$mode" = hang ]; then
    # It names every task that did not report since the last round. A loop that reported and then hung is not among them, the motor
    # task that it starves on the same core is: 3 runs of 14 named that one alone.
    grep -aq 'Task watchdog got triggered' "$log" && grep -aqE ' - (ControlLoop|DShot_RMT)|CPU 1: ControlLoop' "$log" \
        || { echo "FAIL: the control loop hung and no watchdog named it or what it starved"; exit 1; }
    [ "$resets" -ge 1 ] || { echo "FAIL: the watchdog fired without a reset"; exit 1; }
    echo "ok: a hung control loop is named by the watchdog and the board restarts"
    exit 0
fi
if [ "$mode" = no-radio ]; then
    if [ "$panics" -ne 0 ] || [ "$resets" -ne 0 ]; then
        grep -ao -m3 'Guru Meditation[^.]*\.\|abort() was called\|Backtrace:[ 0-9a-fx:]*' "$log"
        echo "FAIL: $panics panic lines, $resets resets in ${seconds}s"; exit 1
    fi
    grep -aq 'VM_V\|CTRL_TRACE\|ICM_N' "$log" || { echo "FAIL: banner but no telemetry"; exit 1; }
    after=$(wc -c < "$log")
    [ "$after" -gt "$before" ] || { echo "FAIL: telemetry stopped: no output in the last 10 s"; exit 1; }
    echo "ok: '$version ready', telemetry, ${seconds}s with no panic or reset"
    exit 0
fi
# radio: the banner must come before any panic, and every panic must be the PHY.
first_ready=$(grep -an "$version ready" "$log" | head -1 | cut -d: -f1)
first_panic=$(grep -an 'Guru Meditation\|abort() was called' "$log" | head -1 | cut -d: -f1 || true)
if [ -n "$first_panic" ] && [ "$first_panic" -lt "$first_ready" ]; then
    echo "FAIL: panic before the banner"; grep -a -m2 'Guru Meditation\|Backtrace:' "$log"; exit 1
fi
addr2line=$tools/toolchain-xtensa-esp32/bin/xtensa-esp32-elf-addr2line
while read -r top; do
    where=$("$addr2line" -f -e "$build/firmware.elf" "$top" | head -1)
    case $where in
        register_chipv7_phy|*phy*init*|esp_phy_*) ;;
        *) echo "FAIL: a panic outside the radio PHY: $where ($top)"; exit 1 ;;
    esac
done < <(grep -a 'Backtrace:' "$log" | sed 's/.*Backtrace: *\(0x[0-9a-f]*\):.*/\1/')
echo "ok: '$version ready' before any panic; $panics panic lines, all in the radio PHY QEMU lacks"
