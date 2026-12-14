"""Build the pinned ESP-IDF I2C deadline and navigation bus admission fixes."""

from hashlib import sha256
import json
from pathlib import Path
from urllib.request import urlopen

Import("env")

_FRAMEWORK = "framework-arduinoespressif32"
_FRAMEWORK_VERSION = "3.20017.241212+sha.dcc1105b"
_SOURCE = (
    "https://raw.githubusercontent.com/espressif/esp-idf/"
    "38eeba213aa695aabfd6d89aa9f5078dbe5a94c3/components/driver/i2c.c"
)
_SOURCE_SHA256 = "7111985c6cacff1d995d9adde1616c44afe7733aa25930e0154e123cb0308e9a"
_DEADLINE_SHA256 = "3e1ff877546272830c4e0fb40adb9a0d0ab0b1a7064d034154b0566f6a6bbf24"
_PATCHED_SHA256 = "dfe863c8ca003ab2a0b1d4fbec5d585ddf7607d711f8d706f24e1f92ed0d2532"
_ORIGINAL = b"""        if (wait_time - ticks_start > ticks_to_wait) { // out of time
            wait_time = I2C_CMD_ALIVE_INTERVAL_TICK;
        } else {
            wait_time = ticks_to_wait - (wait_time - ticks_start);
            if (wait_time < I2C_CMD_ALIVE_INTERVAL_TICK) {
                wait_time = I2C_CMD_ALIVE_INTERVAL_TICK;
            }
        }
"""
# Backport the wait correction from ESP-IDF commit 976b847. Unsigned elapsed
# time also handles a tick counter wrap before the command deadline.
_BOUNDED = b"""        const TickType_t elapsed = wait_time - ticks_start;
        wait_time = elapsed >= ticks_to_wait ? 0 :
            MIN(ticks_to_wait - elapsed, I2C_CMD_ALIVE_INTERVAL_TICK);
"""


_WAIT_FOR_BUS = b'''    portBASE_TYPE res = xSemaphoreTake(p_i2c->cmd_mux, ticks_to_wait);
    if (res == pdFALSE) {
        return ESP_ERR_TIMEOUT;
    }
'''
# ESP_ERR_NOT_FINISHED identifies an I2C0 command that never reached the wire.
# Normal Wire callers treat it as a failed transfer. ICM can retry before
# the next data-ready edge without repeating a partly executed transaction.
_RESERVE_BUS = b'''    TickType_t lock_wait = ticks_to_wait;
    if (i2c_num == I2C_NUM_0) {
        const TickType_t transfer = srot_nav_transfer_ticks((const i2c_cmd_desc_t *)cmd_handle);
        if (transfer > ticks_to_wait) return ESP_ERR_NOT_FINISHED;
        lock_wait = ticks_to_wait - transfer;
    }
    if (xSemaphoreTake(p_i2c->cmd_mux, lock_wait) != pdTRUE) {
        return i2c_num == I2C_NUM_0 ? ESP_ERR_NOT_FINISHED : ESP_ERR_TIMEOUT;
    }
    if (i2c_num == I2C_NUM_0 && xTaskGetTickCount()-ticks_start > lock_wait) {
        xSemaphoreGive(p_i2c->cmd_mux);
        return ESP_ERR_NOT_FINISHED;
    }
'''
_START_MARKER = b'''    i2c_reset_tx_fifo(i2c_num);
    i2c_reset_rx_fifo(i2c_num);
    const i2c_cmd_desc_t *cmd'''
_CHECK_START = b'''    if (i2c_num == I2C_NUM_0 && xTaskGetTickCount()-ticks_start > lock_wait) {
#ifdef CONFIG_PM_ENABLE
        esp_pm_lock_release(p_i2c->pm_lock);
#endif
        xSemaphoreGive(p_i2c->cmd_mux);
        return ESP_ERR_NOT_FINISHED;
    }
'''
_ADMISSION_ANCHOR = b'''static uint8_t clear_bus_cnt'''
_ADMISSION = b'''/* Budget the nominal wire time, rounded up, plus one RTOS tick for
 * tick phase. I2C0 uses the fixed SROT 400 kHz navigation clock. */
static TickType_t srot_nav_transfer_ticks(const i2c_cmd_desc_t *cmd)
{
    uint32_t clocks = 0;
    for (const i2c_cmd_link_t *link = cmd->head; link != NULL; link = link->next) {
        const uint32_t op = link->cmd.hw_cmd.op_code;
        clocks += op == I2C_LL_CMD_WRITE || op == I2C_LL_CMD_READ
            ? 9 * link->cmd.total_bytes : 1;
    }
    const uint32_t clocks_per_tick = 400 * portTICK_PERIOD_MS;
    return 1 + (clocks + clocks_per_tick - 1) / clocks_per_tick;
}

'''
_ADMISSION_PATCHES = (
    (_WAIT_FOR_BUS, _RESERVE_BUS),
    (_START_MARKER, _CHECK_START + _START_MARKER),
    (_ADMISSION_ANCHOR, _ADMISSION + _ADMISSION_ANCHOR),
)

# Instrument the command entry itself. Arduino Wire and the direct ICM
# helpers converge here. Count real recovery calls, including before an
# admission refusal. The bus mutex is released before the timing callback.
_ENTRY = b"esp_err_t i2c_master_cmd_begin(i2c_port_t i2c_num, i2c_cmd_handle_t cmd_handle, TickType_t ticks_to_wait)"
_TIMED = b"""#include "esp_timer.h"
extern void srot_nav_complete(uint8_t address, uint32_t elapsed, int error, unsigned clears);

// SensorRead must never remap live ICM pins. Use the same master lock as
// both command paths, with zero wait, and release it before logging.
bool srot_try_clear_i2c0(void (*clear)(void *), void *arg)
{
    i2c_obj_t *port = p_i2c_obj[I2C_NUM_0];
    if (!port || port->mode != I2C_MODE_MASTER ||
        xSemaphoreTake(port->cmd_mux, 0) != pdTRUE) return false;
    clear(arg);
    xSemaphoreGive(port->cmd_mux);
    return true;
}

static esp_err_t srot_master_run(i2c_port_t i2c_num, i2c_cmd_handle_t cmd_handle,
                                 TickType_t ticks_to_wait, unsigned *clears);

""" + _ENTRY + b"""
{
    unsigned clears = 0;
    if (i2c_num != I2C_NUM_0 || !cmd_handle)
        return srot_master_run(i2c_num, cmd_handle, ticks_to_wait, &clears);
    const i2c_cmd_link_t *op = ((const i2c_cmd_desc_t *)cmd_handle)->head;
    while (op && op->cmd.hw_cmd.op_code != I2C_LL_CMD_WRITE) op = op->next;
    const uint8_t address = op && op->cmd.total_bytes == 1 ? op->cmd.data_byte >> 1 : 0;
    const uint32_t start = (uint32_t)esp_timer_get_time();
    const esp_err_t result = srot_master_run(i2c_num, cmd_handle, ticks_to_wait, &clears);
    srot_nav_complete(address, (uint32_t)esp_timer_get_time() - start, result, clears);
    return result;
}

static esp_err_t srot_master_run(i2c_port_t i2c_num, i2c_cmd_handle_t cmd_handle,
                                 TickType_t ticks_to_wait, unsigned *clears)"""


# The legacy driver counts ACK errors across unrelated successes. A normal
# Bar30 disconnect can therefore reset the whole port every ten retries.
# Only a consecutive error streak on I2C0 should trigger that recovery.
_ACK_SUCCESS = b"""                } else {
                    ret = ESP_OK;
                }
                break;
            }
            if (evt.type == I2C_CMD_EVT_ALIVE)"""
_NAV_ACK_SUCCESS = _ACK_SUCCESS.replace(
    b"                    ret = ESP_OK;",
    b"""                    // A completed transfer proves the shared navigation bus is working.
                    // Do not accumulate a missing Bar30's NACKs across live IMU reads.
                    if (i2c_num == I2C_NUM_0) clear_bus_cnt[i2c_num] = 0;
                    ret = ESP_OK;""",
)


def add_timing(source):
    if sha256(source).hexdigest() != _DEADLINE_SHA256:
        raise RuntimeError("The generated ESP-IDF I2C source does not match the bench-tested patch")
    start = source.index(_ENTRY)
    end = source.index(b"int i2c_slave_write_buffer(", start)
    run = source[start:end]
    reset = b"i2c_hw_fsm_reset(i2c_num);"
    if run.count(reset) != 4:
        raise RuntimeError("Requalify I2C recovery accounting")
    run = run.replace(_ENTRY, _TIMED, 1).replace(reset, b"++*clears; " + reset)
    if run.count(_ACK_SUCCESS) != 1:
        raise RuntimeError("Requalify I2C ACK recovery")
    run = run.replace(_ACK_SUCCESS, _NAV_ACK_SUCCESS, 1)
    return source[:start] + run + source[end:]


framework = Path(env.PioPlatform().get_package_dir(_FRAMEWORK))
version = json.loads((framework / "package.json").read_text(encoding="utf-8"))["version"]
if version != _FRAMEWORK_VERSION:
    raise RuntimeError(f"Requalify the I2C 4.4.7 timeout correction for Arduino framework {version}")

build = Path(env.subst("$BUILD_DIR"))
generated = build / "bounded-i2c-source" / "i2c.c"
if not generated.is_file() or sha256(generated.read_bytes()).hexdigest() != _PATCHED_SHA256:
    with urlopen(_SOURCE, timeout=30) as response:
        source = response.read()
    if sha256(source).hexdigest() != _SOURCE_SHA256 or source.count(_ORIGINAL) != 1:
        raise RuntimeError("The pinned ESP-IDF I2C source failed verification")
    patched = source.replace(_ORIGINAL, _BOUNDED, 1)
    for before, after in _ADMISSION_PATCHES:
        if patched.count(before) != 1:
            raise RuntimeError("I2C transfer-admission patch no longer matches the driver")
        patched = patched.replace(before, after, 1)
    patched = add_timing(patched)
    if sha256(patched).hexdigest() != _PATCHED_SHA256:
        raise RuntimeError("The generated I2C timing source failed verification")
    generated.parent.mkdir(parents=True, exist_ok=True)
    generated.write_bytes(patched)

# Add the driver as a regular object. Its public symbols resolve before the
# stock archive member, which stays unused. Both Arduino Wire ports use it.
env.BuildSources(str(build / "bounded-i2c"), str(generated.parent))
