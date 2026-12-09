#include <cassert>
#include <functional>
#include <string>
#include <vector>
#include "freertos/FreeRTOS.h"
#include "config.h"
#include "comms/mavlink_bridge.h"
#include "comms/mav_stream.h"

static int critical_depth=0;
static void enter() { assert(critical_depth++==0); }
static void leave() { assert(--critical_depth==0); }
#undef portENTER_CRITICAL
#undef portEXIT_CRITICAL
#define portENTER_CRITICAL(mux) enter()
#define portEXIT_CRITICAL(mux) leave()
static bool accept_tx=true;
static unsigned attempts=0;
static std::vector<mavlink_statustext_t> wire;
static std::function<void(const mavlink_statustext_t&)> during_tx;
namespace ui_log { void set(const char*) { assert(critical_depth==0); } }
namespace mav {
bool txReliable(const mavlink_message_t& message,uint32_t) {
    assert(critical_depth==0);
    ++attempts;
    mavlink_statustext_t decoded;
    mavlink_msg_statustext_decode(&message,&decoded);
    const auto callback=during_tx;
    if (callback) callback(decoded);
    if (!accept_tx) return false;
    wire.push_back(decoded);
    return true;
}
}
namespace mav_stream {
#include "status_queue.inc"
}
static std::string text(const mavlink_statustext_t& message) {
    return std::string(message.text,strnlen(message.text,sizeof(message.text)));
}
static void clear_wire() { wire.clear(); attempts=0; }
static void fill(uint8_t severity=MAV_SEVERITY_INFO) {
    for (int i=0;i<mav_stream::QCAP;++i) {
        char message[20]; snprintf(message,sizeof(message),"info %d",i);
        mav_stream::queueStatusText(severity,message);
    }
}
static void drain() {
    for (int i=0;i<20 && (mav_stream::s_qcount || mav_stream::s_qdropped);++i)
        mav_stream::flushQueuedStatusText();
    assert(!mav_stream::s_qcount && !mav_stream::s_qdropped && critical_depth==0);
}

int main() {
    assert(!mav_stream::trySendStatusText(MAV_SEVERITY_INFO,nullptr));
    mav_stream::queueStatusText(MAV_SEVERITY_INFO,nullptr);
    assert(attempts==0 && !mav_stream::s_qcount);
    mav_stream::sendStatusText(MAV_SEVERITY_INFO,"short");
    assert(text(wire[0])=="short");
    for (size_t i=5;i<sizeof(wire[0].text);++i) assert(wire[0].text[i]==0);
    clear_wire();
    fill();
    mav_stream::queueStatusText(MAV_SEVERITY_INFO,"newest dropped");
    mav_stream::queueStatusText(MAV_SEVERITY_CRITICAL,"critical");
    assert(mav_stream::s_qcount==16 && mav_stream::s_qdropped==2);
    drain();
    assert(wire.size()==17 && text(wire.front())=="critical");
    assert(text(wire[1])=="info 1" && text(wire[15])=="info 15");
    assert(text(wire.back())=="2 status messages dropped");

    clear_wire();
    mav_stream::queueStatusText(MAV_SEVERITY_INFO,"held info");
    mav_stream::queueStatusText(MAV_SEVERITY_WARNING,"held warning");
    accept_tx=false; mav_stream::flushQueuedStatusText();
    assert(wire.empty() && attempts==1 && mav_stream::s_qcount==2);
    mav_stream::queueStatusText(MAV_SEVERITY_CRITICAL,"urgent retry");
    accept_tx=true; drain();
    assert(text(wire[0])=="urgent retry" && text(wire[1])=="held warning" && text(wire[2])=="held info");

    // A concurrent producer cannot overwrite the slot copied by the consumer.
    clear_wire(); fill();
    during_tx=[](const auto&) {
        during_tx=nullptr;
        mav_stream::queueStatusText(MAV_SEVERITY_EMERGENCY,"in-flight emergency");
    };
    drain();
    assert(text(wire[0])=="info 0" && text(wire[1])=="in-flight emergency");
    assert(text(wire[2])=="info 2" && text(wire.back())=="1 status messages dropped");
    clear_wire(); fill();
    during_tx=[](const auto&) {
        during_tx=nullptr;
        mav_stream::queueStatusText(MAV_SEVERITY_CRITICAL,"concurrent retry");
        accept_tx=false;
    };
    mav_stream::flushQueuedStatusText();
    assert(wire.empty() && mav_stream::s_qcount==16 && mav_stream::s_qsending==-1);
    accept_tx=true; drain();
    assert(text(wire[0])=="concurrent retry" && text(wire[1])=="info 0");

    // TX failure of the loss notice remains pending after the queue becomes empty.
    clear_wire(); fill(); mav_stream::queueStatusText(MAV_SEVERITY_INFO,"lost");
    during_tx=[](const auto& message) {
        if (text(message).find("messages dropped")!=std::string::npos) accept_tx=false;
    };
    for (int i=0;i<4;++i) mav_stream::flushQueuedStatusText();
    assert(mav_stream::s_qcount==0 && mav_stream::s_qdropped==1 && wire.size()==16);
    during_tx=nullptr; accept_tx=true; drain();
    assert(text(wire.back())=="1 status messages dropped");
    clear_wire(); fill(); mav_stream::queueStatusText(MAV_SEVERITY_INFO,"lost");
    during_tx=[](const auto& message) {
        if (text(message).find("messages dropped")==std::string::npos) return;
        during_tx=nullptr;
        fill(); mav_stream::queueStatusText(MAV_SEVERITY_INFO,"another lost");
    };
    for (int i=0;i<4;++i) mav_stream::flushQueuedStatusText();
    assert(mav_stream::s_qcount==16 && mav_stream::s_qdropped==1);
    drain();
    assert(text(wire.back())=="1 status messages dropped");

    clear_wire(); fill(MAV_SEVERITY_CRITICAL);
    mav_stream::queueStatusText(MAV_SEVERITY_WARNING,"lower priority");
    drain();
    for (size_t i=0;i<16;++i) assert(wire[i].severity==MAV_SEVERITY_CRITICAL);
    assert(text(wire.back())=="1 status messages dropped");
    clear_wire();
    for (const char* message : {"first","second","third"})
        mav_stream::queueStatusText(MAV_SEVERITY_INFO,message);
    drain();
    assert(text(wire[0])=="first" && text(wire[1])=="second" && text(wire[2])=="third");
    clear_wire(); mav_stream::queueStatusText(MAV_SEVERITY_INFO,"oldest low");
    for (unsigned batch=0;batch<512;++batch) {
        for (int i=0;i<4;++i) mav_stream::queueStatusText(MAV_SEVERITY_CRITICAL,"priority storm");
        mav_stream::flushQueuedStatusText();
        assert(mav_stream::s_qcount==1);
    }
    mav_stream::queueStatusText(MAV_SEVERITY_INFO,"newer low");
    drain();
    assert(text(wire[wire.size()-2])=="oldest low" && text(wire.back())=="newer low");
    clear_wire(); fill(); mav_stream::s_qdropped=UINT32_MAX;
    mav_stream::queueStatusText(MAV_SEVERITY_INFO,"saturated count");
    assert(mav_stream::s_qdropped==UINT32_MAX);
    drain();
    assert(text(wire.back())==">=4294967295 status messages dropped");

    clear_wire(); char long_text[71]; memset(long_text,'X',70); long_text[70]=0;
    mav_stream::queueStatusText(MAV_SEVERITY_INFO,long_text); drain();
    assert(text(wire[0])==std::string(50,'X'));
    clear_wire(); mav_stream::queueStatusText(MAV_SEVERITY_INFO,"seed");
    during_tx=[](const auto&) { mav_stream::queueStatusText(MAV_SEVERITY_INFO,"replenished"); };
    mav_stream::flushQueuedStatusText();
    assert(attempts==4 && mav_stream::s_qcount==1);
    during_tx=nullptr; drain();
    puts("Status queue: priority/FIFO, overflow accounting, TX retry, in-flight protection, saturation and bounded drain PASS");
}
