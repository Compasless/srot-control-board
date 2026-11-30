#pragma once
#include <cstdint>
struct TwoWire {
    int angle=1024, index=0, tx_error=0, requested=2, available_bytes=2;
    void begin(int,int) {}
    void setClock(int) {}
    void beginTransmission(int) {}
    void write(int) {}
    int endTransmission(bool=true) { return tx_error; }
    int requestFrom(int,int) { index=0; return requested; }
    int available() { return available_bytes; }
    int read() { return index++==0 ? (angle>>8) : (angle&255); }
};
inline TwoWire Wire;
