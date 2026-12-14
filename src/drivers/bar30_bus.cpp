#include "drivers/bar30_bus.h"
#include "config.h"
#include <atomic>
#include "comms/mav_stream.h"
#include "comms/mavlink_bridge.h"
#include <driver/i2c.h>
#include <driver/gpio.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <soc/gpio_sig_map.h>
#ifdef SROT_ICM42605
#include "drivers/nav_timing.h"
extern "C" bool srot_try_clear_i2c0(void (*clear)(void*), void*);
#endif

namespace bar30 {
namespace {
constexpr auto dataPin = gpio_num_t(PIN_I2C0_SDA);
constexpr auto clockPin = gpio_num_t(PIN_I2C0_SCL);
struct BusPins {
    void sda(bool release) { gpio_set_level(dataPin, release); }
    void scl(bool release) { gpio_set_level(clockPin, release); }
    void half() { esp_rom_delay_us(5); }
    uint8_t lines() { return (gpio_get_level(dataPin) << 1) | gpio_get_level(clockPin); }
};

void clearOwned(void* context) {
    BusPins pins;
    // Wire already configured both pads as input/output open drain. Preload
    // release before selecting GPIO. Restore the I2C matrix on every exit.
    pins.sda(true);
    pins.scl(true);
    esp_rom_gpio_connect_out_signal(dataPin, SIG_GPIO_OUT_IDX, false, false);
    esp_rom_gpio_connect_out_signal(clockPin, SIG_GPIO_OUT_IDX, false, false);
    auto& result = *static_cast<ClearResult*>(context);
    pulseBus(pins, result);
    if (i2c_set_pin(I2C_NUM_0, dataPin, clockPin, GPIO_PULLUP_ENABLE,
                    GPIO_PULLUP_ENABLE, I2C_MODE_MASTER) != ESP_OK) result.stop = false;
}
} // namespace

static std::atomic<uint32_t> pending{0};
bool queueCheck(uint32_t now) {
    static uint32_t last = 0;
    if (!now || (last && now-last < 10000) || pending.load()) return false;
    last = now;
    pending.store(now);
    return true;
}
bool takeCheck(uint32_t& stamp) {
    if (!pending.load()) return false;
    stamp = pending.exchange(0);
    return stamp != 0;
}

bool tryClear(ClearResult& r) {
#ifdef SROT_ICM42605
    if (!srot_try_clear_i2c0(clearOwned, &r)) return false;
    nav_timing::baroClear();
#else
    // SensorRead alone owns both BNO and pressure on non-ICM builds.
    clearOwned(&r);
#endif
    return true;
}

void reportRecovery(const char* text, bool warning) {
    mav_stream::queueStatusText(warning ? MAV_SEVERITY_WARNING : MAV_SEVERITY_INFO, text);
}
} // namespace bar30
