#include "Arduino.h"
#include "thruster_link_proto.h"
#include <atomic>

static constexpr int pio0=0, pio1=1, GPIO_OVERRIDE_NORMAL=0, GPIO_OVERRIDE_LOW=1;
static constexpr uint8_t NUM_ESC=7, ESC_PIN[]={SROT_ESC_PINS};
static constexpr uint32_t LINK_TIMEOUT_MS=150;
static constexpr int BEACON_CMD=1, RestartBootloader=0;
static int s_mtx;
static struct { uint8_t flags, active_mask; } s_sh;
static uint32_t s_last_cmd_ms;
static void mutex_enter_blocking(int*) {}
static void mutex_exit(int*) {}
static struct { void wdt_reset(){ s_last_cmd_ms=millis(); } } rp2040;
static void pio_set_sm_mask_enabled(int,int,bool) {}

static bool input[14], driven[14], parked[14];
static int owner[14], sent[14], resets[14], selected;
static void gpio_init(int pin) { driven[pin]=parked[pin]=false; input[pin]=true; }
static void gpio_set_input_enabled(int pin,bool on) { input[pin]=on; }
static void gpio_set_oeover(int pin,int state) { parked[pin]=state==GPIO_OVERRIDE_LOW; }
static void gpio_set_outover(int,int) {}
static void gpio_set_inover(int,int) {}
static void gpio_put(int pin,bool) { assert(!driven[pin]); }
static void gpio_pull_down(int) {}
static void gpio_set_pulls(int,bool,bool) {}
static void attach(int pin,int pio) {
    assert(pin>=7 && pin<=13 && !driven[pin]);
    driven[pin]=true;
    owner[pin]=pio;
}
static void pio_gpio_init(int pio,int pin) { assert(pin!=6 && driven[pin] && owner[pin]==pio); }
static void bbInit(int pin) { assert(pin!=6 && parked[6] && !input[6]); selected=pin; }
static void selectEsc(int i) { assert(ESC_PIN[i]==selected); }
static void SendESC(uint8_t*,int) { ++resets[selected]; }
enum class BidirDshotTelemetryType { NO_PACKET, VOLTAGE, TEMPERATURE, STATUS };
struct BidirDShotX1 {
    int pin;
    BidirDShotX1(int p,int,int pio):pin(p) { attach(p,pio); }
    ~BidirDShotX1() { driven[pin]=false; }
    BidirDshotTelemetryType getTelemetryPacket(uint32_t* v) {
        *v=pin+20;
        return BidirDshotTelemetryType::TEMPERATURE;
    }
    void sendRaw11Bit(int) { assert(false); }
    void sendThrottle(int value) { sent[pin]=value; }
};
struct DShotX4 {
    int pin,width;
    DShotX4(int p,int n,int,int pio):pin(p),width(n) {
        assert(n>0 && n<=4);
        for(int j=0;j<n;j++) attach(p+j,pio);
    }
    ~DShotX4() { for(int j=0;j<width;j++) driven[pin+j]=false; }
    void sendRaw12Bit(uint16_t* raw) { for(int j=0;j<width;j++) sent[pin+j]=raw[j]; }
};
static BidirDShotX1* s_esc[8]{};
static DShotX4* s_esc4[2]{};
static bool s_bidir;
static int s_rpm_sample_us[8],s_rpm_interval_us[8],s_raw_stamp_us[8],s_direction_cmd[8];
static bool s_rpm_new[8],s_rpm_known[8],s_rpm_reversing[8];
static float s_integ[8],s_prev_lvl[8],s_filt_rpm[8];
#include "routing.inc"

int main() {
    assert(DSHOT_PIN[0]==13 && DSHOT_PIN[7]==6);
    restartEscsAtBoot();
    initDrivers(true,0);
    assert(!resets[6] && !driven[6] && parked[6] && !input[6]);
    for (int pin=7;pin<=13;++pin) assert(resets[pin]==3);
    for (bool bidir : {true,false,true}) {
        initDrivers(bidir,0x7f);
        assert(s_driver_mask==0x7f && !s_esc[7]);
        int16_t rv[8]={1100,1200,1300,1400,1500,1600,1700,0};
        for (int i=0;i<7;++i) {
            int pin=i==0 ? 13 : 6+i;
            assert(DSHOT_PIN[i]==pin && ESC_PIN[i]==pin && driven[pin]);
            selectDshotPad(pin,true,bidir);
            if (bidir) assert(s_esc[i]->pin==pin);
        }
        if (bidir) {
            const uint8_t active_mask=0x7f, changed=0, flags=TL_FLAG_EDT;
            const bool link_ok=true, enable=false;
            int dr[8]{}, s_prev_dir[8]{};
            auto rawToThrottle=[](int v) { return v; };
            tl_edt_t s_edt_window{};
            for(int i=0;i<7;++i) {
                uint32_t tval=0;
                const uint8_t bit=1u<<i;
#include "gp13_rx.inc"
#include "gp13_tx.inc"
                assert(sent[ESC_PIN[i]]==rv[i]);
                assert(s_edt_window.temperature_c[i]==ESC_PIN[i]+20);
            }
            assert(s_edt_window.temperature_valid==0x7f);
        } else {
#include "x4_send.inc"
            for (int i=0;i<7;++i) assert(sent[ESC_PIN[i]]==2*rv[i]);
        }
        assert(parked[6] && !input[6] && !driven[6]);
        for (unsigned m=0;m<256;++m) if(m!=0x7f) {
            initDrivers(bidir,m);
            assert(!s_driver_mask);
            for (int pin=6;pin<=13;++pin) assert(!driven[pin] && parked[pin] && !input[pin]);
        }
    }
    host_millis=s_last_cmd_ms=1000;
    s_sh.active_mask=0x7f;
    assert(claimEscPins() && !input[6] && !driven[6] && parked[6]);
    for (int pin=7;pin<=13;++pin) assert(input[pin]);
}
