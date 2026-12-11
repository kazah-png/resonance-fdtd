// SPDX-License-Identifier: MIT
#include "spatial/binaural.hpp"

#include <algorithm>
#include <cmath>

namespace resonance {

void Binaural::configure(double sample_rate) {
    sr_ = static_cast<float>(std::max(8000.0, sample_rate));
    pinna_left_ = Biquad::peaking(sr_, 3200.0, 1.2, 2.5);
    pinna_right_ = Biquad::peaking(sr_, 3200.0, 1.2, 2.5);
    configured_ = true;
    reset();
    set_source(0.0f);
    delay_left_ = target_left_;
    delay_right_ = target_right_;
}

void Binaural::reset() noexcept {
    std::fill(buffer_, buffer_ + kCapacity, 0.0f);
    index_ = 0;
    delay_left_ = 0.0f;
    delay_right_ = 0.0f;
    target_left_ = 0.0f;
    target_right_ = 0.0f;
    gain_left_ = 1.0f;
    gain_right_ = 1.0f;
    shadow_left_.reset();
    shadow_right_.reset();
    pinna_left_.reset();
    pinna_right_.reset();
}

void Binaural::set_source(float azimuth_radians) noexcept {
    const float az = std::clamp(azimuth_radians, -1.5f, 1.5f);
    const float a = 0.0875f;   // head radius [m]
    const float c = 343.0f;    // speed of sound [m/s]
    const float s = std::abs(std::sin(az));
    const float theta = std::abs(az);

    // Woodworth: far-ear extra path a (theta + sin theta).
    float itd = (a / c) * (theta + s) * sr_;
    itd = std::min(itd, static_cast<float>(kCapacity - 4));

    if (az >= 0.0f) {
        target_left_ = itd;
        target_right_ = 0.0f;
        gain_right_ = 1.0f;
        gain_left_ = 0.52f + 0.48f * (1.0f - s);
        shadow_right_.set_cutoff(sr_, 19000.0);
        shadow_left_.set_cutoff(sr_, 11000.0f - 8500.0f * s);
    } else {
        target_left_ = 0.0f;
        target_right_ = itd;
        gain_left_ = 1.0f;
        gain_right_ = 0.52f + 0.48f * (1.0f - s);
        shadow_left_.set_cutoff(sr_, 19000.0);
        shadow_right_.set_cutoff(sr_, 11000.0f - 8500.0f * s);
    }
}

float Binaural::read_delay(float delay) const noexcept {
    float rp = static_cast<float>(index_) - delay;
    if (rp < 0.0f) rp += static_cast<float>(kCapacity);
    const int i0 = static_cast<int>(rp) & static_cast<int>(kMask);
    const float frac = rp - std::floor(rp);
    const int i1 = (i0 + 1) & static_cast<int>(kMask);
    return buffer_[i0] * (1.0f - frac) + buffer_[i1] * frac;
}

void Binaural::process(float input, float& out_left, float& out_right) noexcept {
    if (!configured_) {
        out_left = input;
        out_right = input;
        return;
    }
    buffer_[index_] = input;

    delay_left_ += 0.0035f * (target_left_ - delay_left_);
    delay_right_ += 0.0035f * (target_right_ - delay_right_);

    float l = shadow_left_.process(read_delay(delay_left_));
    float r = shadow_right_.process(read_delay(delay_right_));
    l = pinna_left_.process(l);
    r = pinna_right_.process(r);

    out_left = gain_left_ * l;
    out_right = gain_right_ * r;
    index_ = (index_ + 1) & kMask;
}

}  // namespace resonance
