#pragma once
#include <array>
#include <atomic>

// Single producer, single consumer. Each owns one slot; the atomic middle
// slot transfers ownership. The consumer's pointer is valid until next read.
template <typename T>
class LatestValue {
    static_assert(ATOMIC_INT_LOCK_FREE == 2, "Requires lock-free unsigned atomics");
    std::array<T, 3> slots_;
    std::atomic<unsigned> middle_{1};
    unsigned write_ = 0, read_ = 2;
    static constexpr unsigned dirty = 4;
public:
    explicit LatestValue(const T& initial = T{}) : slots_{{initial, initial, initial}} {}
    T& writeSlot() { return slots_[write_]; }
    void publish() {
        write_ = middle_.exchange(write_ | dirty, std::memory_order_acq_rel) & 3;
    }
    const T* read() {
        if (!(middle_.load(std::memory_order_acquire) & dirty)) return nullptr;
        read_ = middle_.exchange(read_, std::memory_order_acq_rel) & 3;
        return &slots_[read_];
    }
};
