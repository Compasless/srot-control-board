#include <cassert>
#include "control_trace.h"

int main() {
    control_trace::Slot s{};
    control_trace::Controllers c{};
    int16_t demand[8] = {990,1050,1048,0,0,0,0,123};
    c.angle[0]=.1f; c.angle[1]=.2f; c.angle[2]=NAN;
    c.rates[0]=1; c.rates[1]=2; c.rates[2]=3;
    c.output[0]=.25f; c.output[1]=-.15f; c.output[2]=.3f;
    unsigned count=0;
    // Jitter around a 500 Hz control task, crossing 32-bit micros rollover.
    for (uint64_t dt=0; dt<60000000; dt+=2000) {
        uint64_t now=4294967290ULL+dt+(dt%6000)/10;
        if (!s.due(now)) continue;
        s.capture(now,demand,127,c,1.2f,.5f,4,5,6,7,8,9,10);
        ++count;
        assert(s.ready(now+10) && !s.ready(now+50000));
        assert(s.data[0]==990 && s.data[1]==1050 && s.data[7]==0);
        assert(s.data[8]==1 && s.data[10]==3 && s.data[11]==1.2f);
        assert(s.data[12]==127 && s.data[13]==2 && s.data[14]==4 && s.data[20]==10);
        assert(s.data[21]==.1f && s.data[22]==.2f && isnan(s.data[23]));
        assert(s.data[24]==.25f && s.data[25]==-.15f && s.data[26]==.3f && s.data[27]==.5f);
        s.stamp=0;
        assert(!s.ready(now));
    }
    assert(count==1200);
}
