#include <cassert>
#include <cstdio>
#include <cstring>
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
    mav::loraTapEnable(true);
    mavlink_message_t reply;
    char parameter[16] = "FRAME_CLASS";
    mavlink_msg_param_value_pack(1,1,&reply,parameter,4,MAV_PARAM_TYPE_REAL32,241,0);
    mav::tx(reply);
    for (unsigned i=0;i<8;++i) {
        char text[50] = "priority status";
        mavlink_msg_statustext_pack(1,1,&reply,6,text,0,0);
        mav::tx(reply);
    }
    mavlink_msg_command_ack_pack(1,1,&reply,400,MAV_RESULT_ACCEPTED,0,0,255,190);
    mav::tx(reply);
    uint8_t wire[MAVLINK_MAX_PACKET_LEN];
    auto pop = [&]() {
        const auto length=mav::loraTapPop(wire,sizeof(wire));
        mavlink_message_t result{};
        mavlink_status_t status{};
        bool decoded=false;
        for (unsigned i=0;i<length;++i)
            decoded |= mavlink_parse_char(MAVLINK_COMM_1,wire[i],&result,&status);
        assert(decoded);
        return result.msgid;
    };
    assert(pop()==MAVLINK_MSG_ID_COMMAND_ACK);
    bool parameter_received=false;
    for (unsigned i=0;i<4;++i) parameter_received |= pop()==MAVLINK_MSG_ID_PARAM_VALUE;
    assert(parameter_received);
    mav::loraTapEnable(false);
    mav::loraTapEnable(true);
    char pilot[10] = "PILOT_SRC";
    auto pilotSample = [&](float value) {
        mavlink_msg_named_value_float_pack(1,1,&reply,host_millis,pilot,value);
        mav::tx(reply);
    };
    pilotSample(NAN);
    assert(pop()==MAVLINK_MSG_ID_NAMED_VALUE_FLOAT);
    host_millis+=500;
    pilotSample(NAN);
    assert(mav::loraTapPop(wire,sizeof(wire))==0);
    pilotSample(65470);
    assert(pop()==MAVLINK_MSG_ID_NAMED_VALUE_FLOAT);
    host_millis+=1000;
    pilotSample(65470);
    assert(pop()==MAVLINK_MSG_ID_NAMED_VALUE_FLOAT);
    // ESC temperatures cross LoRa: each ESC at most every LORA_ESC_TEMP_MS, and
    // nothing else of the ESC rotation does.
    mav::loraTapEnable(false);
    mav::loraTapEnable(true);
    auto named = [&](const char* name, float value) {
        char key[10] = {};
        strncpy(key, name, sizeof(key));
        mavlink_msg_named_value_float_pack(1,1,&reply,host_millis,key,value);
        mav::tx(reply);
    };
    named("ESC_TEMP7", 83);
    assert(pop()==MAVLINK_MSG_ID_NAMED_VALUE_FLOAT);
    named("ESC_TEMP1", 61);
    assert(pop()==MAVLINK_MSG_ID_NAMED_VALUE_FLOAT);      // another ESC is not held back
    host_millis += 1000;
    named("ESC_TEMP7", 84);
    assert(mav::loraTapPop(wire,sizeof(wire))==0);         // too soon for the same ESC
    host_millis += LORA_ESC_TEMP_MS;
    named("ESC_TEMP7", 85);
    assert(pop()==MAVLINK_MSG_ID_NAMED_VALUE_FLOAT);
    named("ESC_ERPM7", 1000);
    named("ESC_TEMP7x", 1);
    named("ESC_TEMP9", 1);
    assert(mav::loraTapPop(wire,sizeof(wire))==0);
    puts("parser: CRC failure, final-byte visibility, no double count, mixed peers, idle window, saturation");
}
