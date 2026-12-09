#include <cassert>
#include <cstdio>
#include "comms/mavlink_bridge.h"
#include "config.h"
#include <freertos/FreeRTOS.h>
void vTaskDelay(TickType_t) { ++host_millis; }
static void receive(bool corrupt, uint8_t system=42, uint8_t component=195) {
    mavlink_message_t message;
    mavlink_msg_heartbeat_pack(system,component,&message,MAV_TYPE_GCS,
                              MAV_AUTOPILOT_INVALID,0,0,MAV_STATE_ACTIVE);
    uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
    const size_t length=mavlink_msg_to_send_buffer(bytes,&message);
    if (corrupt) bytes[length-1] = bytes[length-1] == 0 ? 1 : 0;
    host_serial_input.assign(bytes,bytes+length);
    host_serial_input_pos=0;
    const bool received=mav::poll(message);
    assert(received==!corrupt);
    assert(!mav::poll(message));
}
int main() {
    assert(mav::rxDiagnostics().errors_comm==0);
    receive(true);
    // A failure on the very last UART byte is visible immediately and once.
    assert(mav::rxDiagnostics().errors_comm==1);
    assert(mav::rxDiagnostics().errors_comm==1);
    receive(false);
    assert(mav::rxDiagnostics().errors_comm==1);
    host_millis=1000;
    assert(mav::rxDiagnostics().drop_rate_comm==5000);
    receive(false,255,190);
    host_millis=2000;
    assert(mav::rxDiagnostics().drop_rate_comm==0);
    host_millis=3000;
    assert(mav::rxDiagnostics().drop_rate_comm==0);
    // Noise outside a frame is unmeasured, and cannot masquerade as packet loss.
    host_serial_input.assign(100,0);
    host_serial_input_pos=0;
    mavlink_message_t message;
    assert(!mav::poll(message) && mav::rxDiagnostics().errors_comm==1);
    for (unsigned i=0;i<65536;++i) receive(true);
    assert(mav::rxDiagnostics().errors_comm==UINT16_MAX);
    receive(false);
    assert(mav::rxDiagnostics().errors_comm==UINT16_MAX);
    host_millis=4000;
    assert(mav::rxDiagnostics().drop_rate_comm>9900);
    host_millis=5000;
    assert(mav::rxDiagnostics().drop_rate_comm==0);
    puts("parser: CRC failure, final-byte visibility, no double count, mixed peers, idle window, saturation");
}
