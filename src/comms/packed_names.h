#pragma once
#include <stdint.h>
#include <string.h>

namespace mav_stream {

// Named values without their names. A NAMED_VALUE_FLOAT is 30 bytes for a 4-byte number, and
// they were 43 % of the 115200 link in the pool (2026-12-18). Here each name gets a number the
// first time it is sent, the names go out once, and a value is 5 bytes.
//
// Two TUNNEL payloads, little-endian:
//   NAMES   epoch u16, first u8, then names, each ended by a zero
//   VALUES  epoch u16, stamp_ms u32, then (number u8, value f32) each
//
// The table is not shared source: the board tells it. The epoch is random at each boot, so a
// listener never reads one boot's numbers with another boot's names. A name whose number has not
// been sent yet goes as NAMED_VALUE_FLOAT, so nothing waits for the table. The names are repeated
// one frame a second; a listener that lacks one asks again and gets them all at once.
class PackedNames {
public:
    static constexpr uint16_t VALUES = 0xA701, NAMES = 0xA702;   // TUNNEL local payload types
    static constexpr unsigned CAPACITY = 200, NAME = 10, BYTES = 128, HEAD = 6, EACH = 5;
    static constexpr uint32_t REPEAT_MS = 1000;

    void start(uint16_t epoch) {
        if (!epoch_) epoch_ = epoch ? epoch : 1;
        on_ = true;
        told_ = 0;
    }
    void stop() { on_ = false; length_ = 0; }
    bool on() const { return on_; }
    unsigned waiting() const { return length_; }                 // bytes packed and not yet sent

    // False: send it as a NAMED_VALUE_FLOAT.
    template<class Send> bool add(uint32_t stamp, const char* name, float value, Send send) {
        if (!on_) return false;
        const unsigned number = find(name);
        if (number >= told_) return false;
        if (length_ && (stamp != stamp_ || length_ + EACH > BYTES)) flush(send);
        if (!length_) {
            stamp_ = stamp;
            memcpy(frame_, &epoch_, 2);
            memcpy(frame_ + 2, &stamp, 4);
            length_ = HEAD;
        }
        frame_[length_] = uint8_t(number);
        memcpy(frame_ + length_ + 1, &value, 4);
        length_ += EACH;
        return true;
    }

    template<class Send> void flush(Send send) {
        if (length_) send(VALUES, frame_, length_);
        length_ = 0;
    }

    // At most one frame of names a call. A frame that did not go out is sent again.
    template<class Send> void tell(uint32_t now, Send send) {
        if (!on_ || !count_) return;
        const bool fresh = told_ < count_;
        if (!fresh && now - repeated_ms_ < REPEAT_MS) return;
        if (repeat_ >= count_) repeat_ = 0;
        const unsigned first = fresh ? told_ : repeat_;
        uint8_t frame[BYTES];
        memcpy(frame, &epoch_, 2);
        frame[2] = uint8_t(first);
        unsigned length = 3, next = first;
        for (; next < count_; ++next) {
            const unsigned size = strnlen(names_[next], NAME);
            if (length + size + 1 > BYTES) break;
            memcpy(frame + length, names_[next], size);
            length += size;
            frame[length++] = 0;
        }
        if (!send(NAMES, frame, length)) return;
        repeated_ms_ = now;
        (fresh ? told_ : repeat_) = next;
    }

private:
    // The number of a name, given on first use. CAPACITY when the table is full.
    unsigned find(const char* name) {
        for (unsigned i = 0; i < count_; ++i)
            if (!strncmp(names_[i], name, NAME)) return i;
        if (count_ == CAPACITY) return CAPACITY;
        strncpy(names_[count_], name, NAME);
        return count_++;
    }

    char names_[CAPACITY][NAME]{};
    unsigned count_ = 0, told_ = 0, repeat_ = 0, length_ = 0;
    uint32_t stamp_ = 0, repeated_ms_ = 0;
    uint16_t epoch_ = 0;
    bool on_ = false;
    uint8_t frame_[BYTES]{};
};

} // namespace mav_stream
