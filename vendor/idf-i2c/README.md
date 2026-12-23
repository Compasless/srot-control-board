# ESP-IDF's I2C driver, with our changes

`i2c.c` is `components/driver/i2c.c` of ESP-IDF at commit
`38eeba213aa695aabfd6d89aa9f5078dbe5a94c3` (4.4.7, Apache-2.0), changed for the bus the BNO085, the
Bar30 and the ICM-42605 share (I2C0). `tools/srot_i2c_timeout.py` links it in the ICM images.

| change | why |
|---|---|
| a command ends at its own deadline | the original waits at least one alive interval past it (fixed upstream in `976b847`) |
| I2C0 refuses a transfer that cannot finish in its budget, with `ESP_ERR_NOT_FINISHED` | it has not touched the wire, so the ICM can retry before its next sample |
| `srot_try_clear_i2c0` | clears a held bus under the driver's own lock, without waiting |
| a completed transfer resets the I2C0 error count | an absent Bar30 used to reset the port under the IMU every ten retries |
| `srot_nav_complete` after each I2C0 command | bus timing and recovery counts |

To see the changes against the original:

```bash
curl -sL https://raw.githubusercontent.com/espressif/esp-idf/38eeba213aa695aabfd6d89aa9f5078dbe5a94c3/components/driver/i2c.c | diff - vendor/idf-i2c/i2c.c
```
