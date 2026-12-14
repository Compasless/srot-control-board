#include <cassert>
#include "control_trace.h"

int main() {
    control_trace::Slot s{};
    const uint32_t t = 0xffffffd0U;
    assert(!s.due(t));
    assert(!s.subscribe(t, 50000));
    assert(s.subscribe(t, 100000));
    assert(s.due(t) && !s.ready(100));
    s.requested = true;
    int16_t demand[8] = {990,1050,1048,0,0,0,0,123};
    s.capture(100, demand, 127, 1,2,3,NAN, 4,5,6, 7,8,9,10);
    assert(s.ready(101) && !s.ready(50101) && !s.requested);
    assert(s.data[0]==990 && s.data[1]==1050 && s.data[7]==0);
    assert(s.data[8]==1 && s.data[10]==3 && isnan(s.data[11]));
    assert(s.data[12]==127 && s.data[13]==1 && s.data[14]==4 && s.data[20]==10);
    s.sent(t);
    assert(!s.due(t+99) && s.due(t+100));
    assert(s.subscribe(t+100,100000) && s.due(t+100));
    assert(!s.due(t+5100));
    assert(s.subscribe(t+5200,100000) && s.due(t+5200));
    s.requested=true;
    assert(s.subscribe(t+5201,-1) && !s.due(t+5201) && !s.requested);
}
