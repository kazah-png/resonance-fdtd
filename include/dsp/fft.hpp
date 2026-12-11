// SPDX-License-Identifier: MIT
// In-place iterative radix-2 Cooley-Tukey FFT used by the modal tests.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace resonance {

class Fft {
public:
    explicit Fft(std::size_t n) : n_(n) {
        if (n < 2 || (n & (n - 1)) != 0) {
            throw std::invalid_argument("Fft: size must be a power of two >= 2");
        }
        cos_.resize(n / 2);
        sin_.resize(n / 2);
        for (std::size_t i = 0; i < n / 2; ++i) {
            const double phase =
                2.0 * 3.14159265358979323846 * static_cast<double>(i) /
                static_cast<double>(n);
            cos_[i] = static_cast<float>(std::cos(phase));
            sin_[i] = static_cast<float>(std::sin(phase));
        }
        rev_.resize(n);
        std::size_t bits = 0;
        while ((std::size_t{1} << bits) < n) ++bits;
        for (std::size_t i = 0; i < n; ++i) {
            std::size_t r = 0;
            for (std::size_t b = 0; b < bits; ++b) {
                if (i & (std::size_t{1} << b)) r |= std::size_t{1} << (bits - 1 - b);
            }
            rev_[i] = r;
        }
    }

    std::size_t size() const noexcept { return n_; }

    void forward(float* re, float* im) const {
        for (std::size_t i = 0; i < n_; ++i) {
            const std::size_t j = rev_[i];
            if (i < j) {
                std::swap(re[i], re[j]);
                std::swap(im[i], im[j]);
            }
        }
        for (std::size_t len = 2; len <= n_; len <<= 1) {
            const std::size_t half = len >> 1;
            const std::size_t step = n_ / len;
            for (std::size_t base = 0; base < n_; base += len) {
                for (std::size_t j = 0; j < half; ++j) {
                    const float wr = cos_[j * step];
                    const float wi = -sin_[j * step];
                    const std::size_t a = base + j;
                    const std::size_t b = a + half;
                    const float tr = re[b] * wr - im[b] * wi;
                    const float ti = re[b] * wi + im[b] * wr;
                    re[b] = re[a] - tr;
                    im[b] = im[a] - ti;
                    re[a] += tr;
                    im[a] += ti;
                }
            }
        }
    }

    void inverse(float* re, float* im) const {
        for (std::size_t i = 0; i < n_; ++i) im[i] = -im[i];
        forward(re, im);
        const float inv = 1.0f / static_cast<float>(n_);
        for (std::size_t i = 0; i < n_; ++i) {
            re[i] *= inv;
            im[i] = -im[i] * inv;
        }
    }

private:
    std::size_t n_ = 0;
    std::vector<float> cos_;
    std::vector<float> sin_;
    std::vector<std::size_t> rev_;
};

inline void hann_window(float* x, std::size_t n) {
    if (n < 2) return;
    for (std::size_t i = 0; i < n; ++i) {
        const double w =
            0.5 - 0.5 * std::cos(2.0 * 3.14159265358979323846 *
                                 static_cast<double>(i) / static_cast<double>(n - 1));
        x[i] *= static_cast<float>(w);
    }
}

}  // namespace resonance
