// SPDX-License-Identifier: MIT
// RESONANCE-FDTD - Woodworth ITD + pinna shadow binaural renderer.
#pragma once

#include <cstddef>
#include <vector>

#include "dsp/biquad.hpp"

namespace resonance {

class Binaural {
public:
    void configure(double sample_rate);
    void reset() noexcept;

    // Azimuth in radians: 0 = front, +pi/2 = right, -pi/2 = left.
    void set_source(float azimuth_radians) noexcept;

    void process(float input, float& out_left, float& out_right) noexcept;

    float left_delay_samples() const noexcept { return delay_left_; }
    float right_delay_samples() const noexcept { return delay_right_; }

private:
    float read_delay(float delay) const noexcept;

    static constexpr std::size_t kCapacity = 1024;
    static constexpr std::size_t kMask = kCapacity - 1;

    float sr_ = 48000.0f;
    float buffer_[kCapacity]{};
    std::size_t index_ = 0;

    float delay_left_ = 0.0f;
    float delay_right_ = 0.0f;
    float target_left_ = 0.0f;
    float target_right_ = 0.0f;
    float gain_left_ = 1.0f;
    float gain_right_ = 1.0f;

    OnePole shadow_left_{};
    OnePole shadow_right_{};
    Biquad pinna_left_{};
    Biquad pinna_right_{};
    bool configured_ = false;
};

}  // namespace resonance
