#pragma once
#include <atomic>
#include <stdint.h>
#include <string.h>
#include "control_trace.h"

namespace pid_log {
// Little endian. The boot clock and all 28 values match CTRL_TRACE v2.
// A zero stamp marks a final loss count with no corresponding sample.
struct Record {
    uint64_t stamp;
    uint32_t sequence;
    uint32_t dropped;
    float data[28];
};
static_assert(sizeof(Record) == 128 && sizeof(Record::data) == sizeof(control_trace::Slot::data),
              "SROTPID1 record or CTRL_TRACE payload changed");
static_assert(__atomic_always_lock_free(4, nullptr), "PID logging needs lock-free 32-bit atomics");

template<class Write>
bool header(Write write) {
    // One sector. uint16 record size, uint16 trace schema, then padding.
    static const uint8_t bytes[512] = {'S','R','O','T','P','I','D','1',128,0,2,0};
    return write(bytes, sizeof(bytes)) == sizeof(bytes);
}

// Exactly one producer (control) and one consumer (LoRa/SD). The consumer
// owns the tail until write returns, even if the card stalls.
template<unsigned Capacity>
class Ring {
    static_assert(Capacity >= 8 && !(Capacity & (Capacity-1)), "power of two required");
    Record items_[Capacity];
    std::atomic<uint32_t> head_{0}, tail_{0}, drops_{0};
    uint32_t sequence_ = 0;
    bool lossPending_ = false;
    Record* reserve(uint32_t head) {
        return head - tail_.load(std::memory_order_acquire) < Capacity ?
            &items_[head % Capacity] : nullptr;
    }
public:
    uint32_t drops() const { return drops_.load(std::memory_order_relaxed); }
    void push(const control_trace::Slot* sample) {
        ++sequence_;
        const uint32_t head = head_.load(std::memory_order_relaxed);
        Record* r = reserve(head);
        if (!sample || !r) {
            drops_.store(drops()+1, std::memory_order_relaxed);
            lossPending_ = true;
            return;
        }
        r->stamp = sample->stamp;
        r->sequence = sequence_;
        r->dropped = drops();
        memcpy(r->data, sample->data, sizeof(r->data));
        lossPending_ = false;
        head_.store(head+1, std::memory_order_release);
    }
    void finish() {
        if (!lossPending_) return;
        const uint32_t head = head_.load(std::memory_order_relaxed);
        Record* r = reserve(head);
        if (!r) return; // retry next disabled tick, without counting another drop
        *r = Record{0,sequence_,drops(),{}};
        lossPending_ = false;
        head_.store(head+1, std::memory_order_release);
    }
    uint32_t pending() const {
        return head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_relaxed);
    }
    template<class Write>
    bool writeBatch(Write write, bool drainPartial) {
        const uint32_t tail = tail_.load(std::memory_order_relaxed);
        const unsigned available = head_.load(std::memory_order_acquire) - tail;
        if (!available || (!drainPartial && available < 8)) return true;
        unsigned count = available > 8 ? 8 : available;
        const unsigned contiguous = Capacity - tail % Capacity;
        if (count > contiguous) count = contiguous;
        const size_t size = count * sizeof(Record);
        if (write(&items_[tail % Capacity], size) != size) return false;
        tail_.store(tail + count, std::memory_order_release);
        return true;
    }
};
} // namespace pid_log
