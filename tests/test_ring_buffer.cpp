// SPDX-License-Identifier: MIT
// Multi-threaded stress test of the wait-free SPSC command queue.
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <thread>

#include "dsp/ring_buffer.hpp"

namespace {

struct Message {
    std::uint64_t sequence = 0;
    std::uint32_t checksum = 0;
    std::uint32_t payload = 0;
};

constexpr std::uint64_t kMessages = 3000000;

std::uint32_t checksum_of(std::uint64_t i) {
    return static_cast<std::uint32_t>((i * 2654435761ull) ^ (i >> 17));
}

}  // namespace

int main() {
    int failures = 0;

    // Capacity and ordering semantics.
    {
        resonance::SpscRingBuffer<int, 4> q;
        if (!q.empty() || q.size() != 0) {
            std::printf("[ring] initial state wrong\n");
            ++failures;
        }
        for (int i = 0; i < 4; ++i) {
            if (!q.push(i)) {
                std::printf("[ring] push %d rejected\n", i);
                ++failures;
            }
        }
        if (q.push(99)) {
            std::printf("[ring] overflow accepted\n");
            ++failures;
        }
        int value = -1;
        if (!q.pop(value) || value != 0) {
            std::printf("[ring] FIFO pop 0 failed\n");
            ++failures;
        }
        if (!q.push(4)) {
            std::printf("[ring] push after pop failed\n");
            ++failures;
        }
        for (int i = 1; i < 5; ++i) {
            if (!q.pop(value) || value != i) {
                std::printf("[ring] FIFO pop %d failed (got %d)\n", i, value);
                ++failures;
            }
        }
        if (!q.empty()) {
            std::printf("[ring] not empty at the end\n");
            ++failures;
        }
    }

    // Concurrent producer/consumer integrity.
    {
        resonance::SpscRingBuffer<Message, 1024> q;
        std::atomic<bool> order_ok{true};
        std::atomic<std::uint64_t> received{0};

        std::thread producer([&q]() {
            for (std::uint64_t i = 0; i < kMessages; ++i) {
                Message m;
                m.sequence = i;
                m.checksum = checksum_of(i);
                m.payload = static_cast<std::uint32_t>(i);
                while (!q.push(m)) std::this_thread::yield();
            }
        });

        std::thread consumer([&]() {
            std::uint64_t expected = 0;
            while (expected < kMessages) {
                Message m;
                if (!q.pop(m)) {
                    std::this_thread::yield();
                    continue;
                }
                if (m.sequence != expected || m.checksum != checksum_of(expected) ||
                    m.payload != static_cast<std::uint32_t>(expected)) {
                    order_ok.store(false, std::memory_order_relaxed);
                    return;
                }
                ++expected;
                received.store(expected, std::memory_order_relaxed);
            }
        });

        producer.join();
        consumer.join();

        if (!order_ok.load() || received.load() != kMessages) {
            std::printf("[ring] SPSC integrity failure (%llu received)\n",
                        static_cast<unsigned long long>(received.load()));
            ++failures;
        }
    }

    if (failures == 0) {
        std::printf("[ring] OK - %llu messages transferred with FIFO integrity\n",
                    static_cast<unsigned long long>(kMessages));
    }
    return failures == 0 ? 0 : 1;
}
