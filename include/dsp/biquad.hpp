// SPDX-License-Identifier: MIT
// Direct Form II transposed biquads, DC blocker and one-pole low-pass.
#pragma once

#include <algorithm>
#include <cmath>

namespace resonance {

inline constexpr double kPi = 3.14159265358979323846;

class Biquad {
public:
    void reset() noexcept { z1_ = 0.0f; z2_ = 0.0f; }

    void set_coefficients(double b0, double b1, double b2, double a0, double a1,
                          double a2) noexcept {
        const double inv = 1.0 / a0;
        b0_ = static_cast<float>(b0 * inv);
        b1_ = static_cast<float>(b1 * inv);
        b2_ = static_cast<float>(b2 * inv);
        a1_ = static_cast<float>(a1 * inv);
        a2_ = static_cast<float>(a2 * inv);
    }

    static Biquad lowpass(double sample_rate, double frequency,
                          double q = 0.7071067811865476) {
        Biquad f;
        const double w0 =
            2.0 * kPi * std::clamp(frequency, 1.0, 0.49 * sample_rate) / sample_rate;
        const double cw = std::cos(w0);
        const double alpha = std::sin(w0) / (2.0 * q);
        f.set_coefficients((1.0 - cw) * 0.5, 1.0 - cw, (1.0 - cw) * 0.5,
                           1.0 + alpha, -2.0 * cw, 1.0 - alpha);
        return f;
    }

    static Biquad highpass(double sample_rate, double frequency,
                           double q = 0.7071067811865476) {
        Biquad f;
        const double w0 =
            2.0 * kPi * std::clamp(frequency, 0.1, 0.49 * sample_rate) / sample_rate;
        const double cw = std::cos(w0);
        const double alpha = std::sin(w0) / (2.0 * q);
        f.set_coefficients((1.0 + cw) * 0.5, -(1.0 + cw), (1.0 + cw) * 0.5,
                           1.0 + alpha, -2.0 * cw, 1.0 - alpha);
        return f;
    }

    static Biquad peaking(double sample_rate, double frequency, double q,
                          double gain_db) {
        Biquad f;
        const double w0 =
            2.0 * kPi * std::clamp(frequency, 1.0, 0.49 * sample_rate) / sample_rate;
        const double cw = std::cos(w0);
        const double alpha = std::sin(w0) / (2.0 * q);
        const double A = std::pow(10.0, gain_db / 40.0);
        f.set_coefficients(1.0 + alpha * A, -2.0 * cw, 1.0 - alpha * A,
                           1.0 + alpha / A, -2.0 * cw, 1.0 - alpha / A);
        return f;
    }

    float process(float x) noexcept {
        const float y = b0_ * x + z1_;
        z1_ = b1_ * x - a1_ * y + z2_;
        z2_ = b2_ * x - a2_ * y;
        return y;
    }

private:
    float b0_ = 1.0f;
    float b1_ = 0.0f;
    float b2_ = 0.0f;
    float a1_ = 0.0f;
    float a2_ = 0.0f;
    float z1_ = 0.0f;
    float z2_ = 0.0f;
};

class OnePole {
public:
    void reset() noexcept { z_ = 0.0f; }

    void set_cutoff(double sample_rate, double frequency) noexcept {
        const double fc = std::clamp(frequency, 1.0, 0.49 * sample_rate);
        a_ = static_cast<float>(1.0 - std::exp(-2.0 * kPi * fc / sample_rate));
    }

    void set_coefficient(float a) noexcept { a_ = a; }

    float process(float x) noexcept {
        z_ += a_ * (x - z_);
        return z_;
    }

    float state() const noexcept { return z_; }

private:
    float a_ = 0.5f;
    float z_ = 0.0f;
};

class DcBlocker {
public:
    void reset() noexcept {
        x1_ = 0.0f;
        y1_ = 0.0f;
    }

    void set_cutoff(double sample_rate, double frequency) noexcept {
        const double fc = std::clamp(frequency, 0.1, 0.49 * sample_rate);
        r_ = static_cast<float>(std::exp(-2.0 * kPi * fc / sample_rate));
    }

    float process(float x) noexcept {
        const float y = x - x1_ + r_ * y1_;
        x1_ = x;
        y1_ = y;
        return y;
    }

private:
    float x1_ = 0.0f;
    float y1_ = 0.0f;
    float r_ = 0.995f;
};

}  // namespace resonance
