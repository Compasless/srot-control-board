"""Run the completion handler of our I2C driver against fake bus events."""
from pathlib import Path
import re
import subprocess
import sys
import tempfile

source = (Path(__file__).resolve().parents[2]/"vendor/idf-i2c/i2c.c").read_text(encoding="utf8")
start = source.index("if (evt.type == I2C_CMD_EVT_DONE)", source.index("static esp_err_t srot_master_run("))
end = source.index("if (evt.type == I2C_CMD_EVT_ALIVE)", start)
limit = re.search(r"^#define I2C_ACKERR_CNT_MAX\s+\((\d+)\)", source, re.M)
assert limit and int(limit[1]) == 10
program = r"""
#include <cassert>
#include <cstdint>
#include <cstdio>
enum { I2C_NUM_0, I2C_NUM_1, I2C_CMD_EVT_DONE, I2C_STATUS_TIMEOUT, I2C_STATUS_ACK_ERROR,
       I2C_STATUS_DONE, ESP_ERR_TIMEOUT, ESP_FAIL, ESP_OK };
static uint8_t clear_bus_cnt[2];
static unsigned resets[2];
static void i2c_hw_fsm_reset(int port) { ++resets[port]; }
static int complete(int i2c_num, int status) {
    struct { int type; } evt{I2C_CMD_EVT_DONE};
    struct { int status; } port{status};
    auto* p_i2c = &port;
    unsigned n=0, *clears=&n;
    int ret=-1;
    do {
""" + source[start:end] + r"""
    } while (false);
    return ret;
}
int main() {
    // Repeated Bar30 RESET NACKs every 2 s, with normal 100 Hz BNO reads
    // and 200 Hz ICM reads between them. A healthy port must never reset.
    for (int second=0; second<120; ++second) {
        if (second%2==0) assert(complete(0,I2C_STATUS_ACK_ERROR)==ESP_FAIL);
        for (int i=0; i<200; ++i) {
            assert(complete(0,I2C_STATUS_DONE)==ESP_OK);
            if (!(i%2)) assert(complete(0,I2C_STATUS_DONE)==ESP_OK);
        }
    }
    fprintf(stderr,"Isolated NACKs: 60, successful IMU transfers: 36000, I2C0 resets: %u\n",resets[0]);
    assert(resets[0]==0);
    for (int i=0; i<9; ++i) {
        assert(complete(0,I2C_STATUS_ACK_ERROR)==ESP_FAIL);
        assert(complete(1,I2C_STATUS_DONE)==ESP_OK);
    }
    assert(resets[0]==0);
    assert(complete(0,I2C_STATUS_ACK_ERROR)==ESP_FAIL && resets[0]==1);
    assert(complete(0,I2C_STATUS_TIMEOUT)==ESP_ERR_TIMEOUT && resets[0]==2);
    // The other controller must retain the upstream policy.
    for (int i=0; i<10; ++i) {
        assert(complete(1,I2C_STATUS_ACK_ERROR)==ESP_FAIL);
        assert(complete(1,I2C_STATUS_DONE)==ESP_OK);
    }
    assert(resets[1]==1);
    puts("Isolated NACKs, consecutive faults, timeout, independent ports PASS");
}
"""
with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp) / "i2c.cpp"
    binary = path.with_suffix(".exe" if sys.platform == "win32" else ".out")
    path.write_text(program, encoding="utf8")
    subprocess.run(["g++", "-std=c++17", "-DI2C_ACKERR_CNT_MAX=" + limit[1],
                    str(path), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
