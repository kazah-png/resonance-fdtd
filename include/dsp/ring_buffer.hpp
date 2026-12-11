// SPDX-License-Identifier: MIT
// Wait-free single-producer / single-consumer ring buffer used for the
// UI -> audio-thread command path.  No locks, no allocation after construction.
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <type_traits>

namespace resonance {

// 64 bytes covers the cache lines of every mainstream x86/ARM core.  Using a
// literal avoids the ABI-dependent hardware_destructive_interference_size.
inline constexpr std::size_t kCacheLine = 64;

template <typename T, std::size_t Capacity>
class SpscRingBuffer {
    static_assert(Capacity >= 2, "ring buffer needs at least two slots");
    static_assert((Capacity & (Capacity - 1)) == 0,
                  "ring buffer capacity must be a power of two");
    static_assert(std::is_trivially_copyable_v<T>,
                  "ring buffer payload must be trivially copyable");
    static_assert(std::is_default_constructible_v<T>,
                  "ring buffer payload must be default constructible");

public:
    SpscRingBuffer() = default;
    SpscRingBuffer(const SpscRingBuffer&) = delete;
    SpscRingBuffer& operator=(const SpscRingBuffer&) = delete;

    // Producer side.  Returns false when the queue is full.
    bool push(const T& value) noexcept {
        const std::size_t w = write_.load(std::memory_order_relaxed);
        const std::size_t r = read_.load(std::memory_order_acquire);
        if (w - r >= Capacity) return false;
        buffer_[w & (Capacity - 1)] = value;
        write_.store(w + 1, std::memory_order_release);
        return true;
    }

    // Consumer side.  Returns false when the queue is empty.
    bool pop(T& value) noexcept {
        const std::size_t r = read_.load(std::memory_order_relaxed);
        const std::size_t w = write_.load(std::memory_order_acquire);
        if (r == w) return false;
        value = buffer_[r & (Capacity - 1)];
        read_.store(r + 1, std::memory_order_release);
        return true;
    }

    bool empty() const noexcept {
        return read_.load(std::memory_order_acquire) ==
               write_.load(std::memory_order_acquire);
    }

    std::size_t size() const noexcept {
        const std::size_t w = write_.load(std::memory_order_acquire);
        const std::size_t r = read_.load(std::memory_order_acquire);
        return w - r;
    }

    static constexpr std::size_t capacity() noexcept { return Capacity; }

private:
    alignas(kCacheLine) std::atomic<std::size_t> write_{0};
    alignas(kCacheLine) std::atomic<std::size_t> read_{0};
    alignas(32) std::array<T, Capacity> buffer_{};
};

}  // namespace resonance
