#pragma once

#include <array>
#include <atomic>
#include <cstddef>

namespace amp {

/// Lock-free single-producer / single-consumer fixed-capacity ring buffer.
/// Safe for ISR-to-main-loop byte/event streaming without heap allocation.
template <typename T, std::size_t Capacity>
class RingBuffer {
    static_assert(Capacity >= 2, "RingBuffer capacity must be at least 2");
    static_assert((Capacity & (Capacity - 1)) == 0,
                  "RingBuffer capacity must be a power of 2");

public:
    bool push(const T& item) noexcept {
        const std::size_t head = head_.load(std::memory_order_relaxed);
        const std::size_t next = (head + 1U) & kMask;
        if (next == tail_.load(std::memory_order_acquire)) {
            return false;
        }
        storage_[head] = item;
        head_.store(next, std::memory_order_release);
        return true;
    }

    bool pop(T& out) noexcept {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) {
            return false;
        }
        out = storage_[tail];
        tail_.store((tail + 1U) & kMask, std::memory_order_release);
        return true;
    }

    bool empty() const noexcept {
        return head_.load(std::memory_order_acquire) ==
               tail_.load(std::memory_order_acquire);
    }

    bool full() const noexcept {
        const std::size_t next = (head_.load(std::memory_order_acquire) + 1U) & kMask;
        return next == tail_.load(std::memory_order_acquire);
    }

    std::size_t size() const noexcept {
        const std::size_t head = head_.load(std::memory_order_acquire);
        const std::size_t tail = tail_.load(std::memory_order_acquire);
        return (head - tail) & kMask;
    }

    void clear() noexcept {
        tail_.store(head_.load(std::memory_order_acquire), std::memory_order_release);
    }

private:
    static constexpr std::size_t kMask = Capacity - 1U;
    std::array<T, Capacity> storage_{};
    std::atomic<std::size_t> head_{0};
    std::atomic<std::size_t> tail_{0};
};

}  // namespace amp
