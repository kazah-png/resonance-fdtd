// SPDX-License-Identifier: MIT
// Internal checked read loop; independent of the platform handle.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace resonance::detail {

// A reader returns the actual bytes read, zero at EOF or a negative error.
// Read exactly the initially observed size and probe for EOF without
// accumulating bytes from a growing file. Only a complete snapshot is returned.
template<class Read>
bool read_observed_bytes(std::uintmax_t size, Read read,
                         std::vector<std::uint8_t>& out) {
    std::vector<std::uint8_t> bytes;
    if (size == 0 || size > bytes.max_size()) return false;
    std::array<std::uint8_t, 16384> buffer{};
    const auto expected = static_cast<std::size_t>(size);
    while (bytes.size() < expected) {
        const auto request = std::min(buffer.size(), expected - bytes.size());
        const std::ptrdiff_t count = read(buffer.data(), request);
        if (count <= 0 || static_cast<std::size_t>(count) > request) return false;
        bytes.insert(bytes.end(), buffer.begin(), buffer.begin() + count);
    }
    if (read(buffer.data(), 1) != 0) return false;
    out.swap(bytes);
    return true;
}

}  // namespace resonance::detail
