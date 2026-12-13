#include <cassert>
#include <cstring>
#include "Arduino.h"
#include "config.h"
#include "thruster_link_proto.h"

static constexpr int SERIAL_8N1 = 0;
enum hardwareSerial_error_t { UART_FIFO_OVF_ERROR, UART_BUFFER_FULL_ERROR, UART_FRAME_ERROR };
namespace nav_timing {
enum PicoEvent { Overflow };
static int count;
static void pico(PicoEvent e) { assert(e == Overflow); ++count; }
}
static uint8_t s_seq = 0;
static struct {
    tl_cmd_t frame{};
    void onReceiveError(void (*callback)(hardwareSerial_error_t)) {
        callback(UART_FIFO_OVF_ERROR);
        callback(UART_BUFFER_FULL_ERROR);
        callback(UART_FRAME_ERROR);
        assert(nav_timing::count == 2);
    }
    void setRxBufferSize(int) {}
    void setTxBufferSize(int) {}
    int fifo = 0;
    void begin(int, int, int, int) { fifo = 120; }
    void setRxFIFOFull(int bytes) { assert(fifo == 120); fifo = bytes; }
    int availableForWrite() const { return sizeof(frame); }
    void write(const uint8_t* data, size_t count) {
        assert(count == sizeof(frame));
        std::memcpy(&frame, data, sizeof(frame));
    }
} s_uart;

#include "icm_output_isolated.inc"

int main() {
    begin();
    assert(s_uart.fifo == 32);
    assert(host_pin[PIN_PICO_ESTOP] == HIGH);
    const int16_t demand[NUM_THRUSTERS] = {2000, 1900, 1800, 1700, 1600, 1500, 1400, 1300};
    send(demand, true, false, true, true, 0xff, true);
    const auto& packet = s_uart.frame;
    assert(packet.crc == tl_cmd_crc(&packet));
    assert(packet.flags == TL_FLAG_ESTOP && packet.active_mask == 0);
    assert(host_pin[PIN_PICO_ESTOP] == HIGH);
    for (unsigned i=0;i<TL_NUM_THRUSTERS;++i) assert(packet.cmd[i] == 0);
    puts("ICM controller bench: propulsion, RPM mode, and ESC beacon inhibited");
}
