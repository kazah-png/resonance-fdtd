// SPDX-License-Identifier: MIT
// Kirchhoff-Carrier nonlinear string: tension follows the spatial stretching
// integral, which produces the characteristic attack pitch glide.
#include "physics/string_nl.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "physics/cfl.hpp"

namespace resonance {
namespace {

constexpr float kStringPi = 3.14159265358979323846f;

inline float lerpf(float a, float b, float t) noexcept { return a + (b - a) * t; }

}  // namespace

void StringNL::configure(const StringConfig& cfg) {
    if (cfg.nodes < 8) throw std::invalid_argument("StringNL: need at least 8 nodes");
    if (!(cfg.length > 0.0) || !(cfg.fundamental > 0.0)) {
        throw std::invalid_argument("StringNL: invalid length or fundamental");
    }
    cfg_ = cfg;
    dt_ = 1.0 / cfg_.sample_rate;
    n_ = cfg_.nodes;
    h_ = cfg_.length / static_cast<double>(n_ - 1);
    c0_ = 2.0 * cfg_.length * cfg_.fundamental;
    c0_sq_ = c0_ * c0_;
    kappa_sq_ = cfg_.stiffness * cfg_.stiffness;
    sigma0_ = 6.907755278982137 / std::max(cfg_.t60, 0.02);
    beta_ = std::max(0.0, cfg_.nonlinearity);

    // The runtime tension gain is clamped to 1.35, so size the grid for that
    // maximum wave speed.
    double h_min = cfl::min_spacing_string(c0_ * std::sqrt(1.35),
                                           std::abs(cfg_.stiffness), dt_);
    bool coarsened = false;
    if (h_ < h_min) {
        n_ = std::max(8, static_cast<int>(std::floor(cfg_.length / h_min)) + 1);
        h_ = cfg_.length / static_cast<double>(n_ - 1);
        coarsened = true;
    }
    if (h_ < h_min * (1.0 - 1.0e-12)) {
        throw std::invalid_argument("StringNL: string too short for the requested "
                                    "stiffness at this sample rate (CFL)");
    }

    // Maximum fundamental that still satisfies the CFL bound with 1.35x
    // tension headroom.
    const double cmax_sq = h_ * h_ / (dt_ * dt_) - 4.0 * kappa_sq_ / (h_ * h_);
    if (!(cmax_sq > 0.0)) {
        throw std::invalid_argument("StringNL: stiffness leaves no stable wave speed");
    }
    const double cmax = std::sqrt(cmax_sq);
    max_f0_ = cmax / (2.0 * cfg_.length * std::sqrt(1.35));
    if (cfg_.fundamental > max_f0_) {
        throw std::invalid_argument("StringNL: fundamental exceeds the stable range");
    }

    diag_.nodes = n_;
    diag_.length = cfg_.length;
    diag_.h = h_;
    diag_.dt = dt_;
    diag_.c0 = c0_;
    diag_.fundamental = cfg_.fundamental;
    diag_.h_min = h_min;
    diag_.courant = c0_ * std::sqrt(1.35) * dt_ / h_;
    diag_.stable = true;
    diag_.coarsened = coarsened;

    u_prev_.assign(static_cast<std::size_t>(n_), 0.0f);
    u_cur_.assign(static_cast<std::size_t>(n_), 0.0f);
    u_next_.assign(static_cast<std::size_t>(n_), 0.0f);
    reset();
}

void StringNL::reset() noexcept {
    std::fill(u_prev_.begin(), u_prev_.end(), 0.0f);
    std::fill(u_cur_.begin(), u_cur_.end(), 0.0f);
    std::fill(u_next_.begin(), u_next_.end(), 0.0f);
    bow_ = Bow{};
    tension_gain_ = 1.0;
    damper_ = 1.0f;
}

void StringNL::pluck(double position, double amplitude) noexcept {
    const double p = std::clamp(position, 0.02, 0.98);
    const float amp = static_cast<float>(amplitude);
    for (int i = 0; i < n_; ++i) {
        const double x = static_cast<double>(i) / static_cast<double>(n_ - 1);
        float shape;
        if (x < p) {
            shape = static_cast<float>(amp * x / p);
        } else {
            shape = static_cast<float>(amp * (1.0 - x) / (1.0 - p));
        }
        if (i == 0 || i == n_ - 1) shape = 0.0f;
        u_cur_[static_cast<std::size_t>(i)] = shape;
        u_prev_[static_cast<std::size_t>(i)] = shape;
    }
}

void StringNL::strike(double position, double velocity) noexcept {
    const double p = std::clamp(position, 0.0, 1.0);
    const int center = std::clamp(static_cast<int>(std::lround(p * (n_ - 1))), 2, n_ - 3);
    const float dv = static_cast<float>(velocity) * static_cast<float>(dt_);
    for (int d = -2; d <= 2; ++d) {
        const float w = 0.5f + 0.5f * std::cos(kStringPi * static_cast<float>(d) / 2.0f);
        const int i = center + d;
        if (i <= 0 || i >= n_ - 1) continue;
        u_prev_[static_cast<std::size_t>(i)] -= dv * w * 0.4f;
    }
}

void StringNL::bow(double position, double speed, double force,
                   double duration_ms) noexcept {
    const double p = std::clamp(position, 0.02, 0.98);
    bow_.node = std::clamp(static_cast<int>(std::lround(p * (n_ - 1))), 1, n_ - 2);
    bow_.speed = static_cast<float>(speed);
    bow_.force = static_cast<float>(force);
    bow_.total = std::max(
        1, static_cast<int>(std::lround(std::max(1.0, duration_ms) * 1.0e-3 * cfg_.sample_rate)));
    bow_.remaining = bow_.total;
    bow_.active = true;
}

void StringNL::set_damper(float coefficient) noexcept {
    damper_ = std::clamp(coefficient, 0.9f, 1.0f);
}

void StringNL::set_fundamental(double frequency) noexcept {
    if (!(frequency > 0.0)) return;
    const double f = std::clamp(frequency, 20.0, max_f0_);
    cfg_.fundamental = f;
    c0_ = 2.0 * cfg_.length * f;
    c0_sq_ = c0_ * c0_;
    diag_.fundamental = f;
    diag_.c0 = c0_;
    diag_.courant = c0_ * std::sqrt(1.35) * dt_ / h_;
}

void StringNL::step() noexcept {
    // Spatial stretching integral (Kirchhoff-Carrier tension modulation).
    double integral = 0.0;
    const double inv_2h = 1.0 / (2.0 * h_);
    for (int i = 1; i < n_ - 1; ++i) {
        const double dx =
            (u_cur_[static_cast<std::size_t>(i + 1)] -
             u_cur_[static_cast<std::size_t>(i - 1)]) *
            inv_2h;
        integral += dx * dx * h_;
    }
    tension_gain_ = std::clamp(1.0 + beta_ * integral, 1.0, 1.35);
    const double ceff2 = c0_sq_ * tension_gain_;

    float bow_force = 0.0f;
    if (bow_.active) {
        const float v = (u_cur_[static_cast<std::size_t>(bow_.node)] -
                         u_prev_[static_cast<std::size_t>(bow_.node)]) /
                        static_cast<float>(dt_);
        const float vrel = bow_.speed - v;
        // Smooth Stribeck-like friction: stick at low relative velocity,
        // kinetic sliding at high velocity.
        const float mu = 0.38f * std::tanh(vrel / 0.04f) +
                         0.12f * std::tanh(vrel / 0.5f);
        bow_force = bow_.force * mu;
        --bow_.remaining;
        if (bow_.remaining <= 0) bow_.active = false;
    }

    const double k = dt_;
    const float a_u = static_cast<float>(2.0 - 2.0 * sigma0_ * k);
    const float a_up = static_cast<float>(-1.0 + 2.0 * sigma0_ * k);
    const float k2 = static_cast<float>(k * k);
    const float inv_h2 = static_cast<float>(1.0 / (h_ * h_));
    const float inv_h4 = static_cast<float>(1.0 / (h_ * h_ * h_ * h_));
    const float ceff2f = static_cast<float>(ceff2);
    const float kappa2f = static_cast<float>(kappa_sq_);

    for (int i = 1; i < n_ - 1; ++i) {
        const float u = u_cur_[static_cast<std::size_t>(i)];
        const float up = u_prev_[static_cast<std::size_t>(i)];
        const float lap = (u_cur_[static_cast<std::size_t>(i + 1)] -
                           2.0f * u +
                           u_cur_[static_cast<std::size_t>(i - 1)]) *
                          inv_h2;
        // Fixed ends: the biharmonic stencil needs two ghost nodes that are
        // identically zero outside [0, n-1].
        const float um2 = (i >= 2) ? u_cur_[static_cast<std::size_t>(i - 2)] : 0.0f;
        const float up2 =
            (i + 2 < n_) ? u_cur_[static_cast<std::size_t>(i + 2)] : 0.0f;
        const float l4 = (up2 - 4.0f * u_cur_[static_cast<std::size_t>(i + 1)] +
                          6.0f * u -
                          4.0f * u_cur_[static_cast<std::size_t>(i - 1)] + um2) *
                         inv_h4;
        float accel = ceff2f * lap - kappa2f * l4;
        if (i == bow_.node) accel += bow_force;
        u_next_[static_cast<std::size_t>(i)] = a_u * u + a_up * up + k2 * accel;
    }
    u_next_[0] = 0.0f;
    u_next_[static_cast<std::size_t>(n_ - 1)] = 0.0f;

    if (damper_ < 1.0f) {
        for (int i = 0; i < n_; ++i) {
            const float u = u_cur_[static_cast<std::size_t>(i)];
            float& next = u_next_[static_cast<std::size_t>(i)];
            next = u + (next - u) * damper_;
        }
    }

    std::swap(u_prev_, u_cur_);
    std::swap(u_cur_, u_next_);
}

float StringNL::interpolate(const std::vector<float>& a, double position) const noexcept {
    const double p = std::clamp(position, 0.0, 1.0) * static_cast<double>(n_ - 1);
    const int i0 = std::clamp(static_cast<int>(std::floor(p)), 0, n_ - 1);
    const int i1 = std::min(i0 + 1, n_ - 1);
    const float t = static_cast<float>(p - i0);
    return lerpf(a[static_cast<std::size_t>(i0)], a[static_cast<std::size_t>(i1)], t);
}

float StringNL::interp_difference(const std::vector<float>& a,
                                  const std::vector<float>& b,
                                  double position) const noexcept {
    const double p = std::clamp(position, 0.0, 1.0) * static_cast<double>(n_ - 1);
    const int i0 = std::clamp(static_cast<int>(std::floor(p)), 0, n_ - 1);
    const int i1 = std::min(i0 + 1, n_ - 1);
    const float t = static_cast<float>(p - i0);
    const float d0 = a[static_cast<std::size_t>(i0)] - b[static_cast<std::size_t>(i0)];
    const float d1 = a[static_cast<std::size_t>(i1)] - b[static_cast<std::size_t>(i1)];
    return lerpf(d0, d1, t);
}

float StringNL::pickup(double position) const noexcept {
    return interpolate(u_cur_, position);
}

float StringNL::velocity_at(double position) const noexcept {
    return interp_difference(u_cur_, u_prev_, position) / static_cast<float>(dt_);
}

float StringNL::bridge_velocity() const noexcept {
    return velocity_at(0.93);
}

double StringNL::energy() const noexcept {
    double e = 0.0;
    const double ceff2 = c0_sq_ * tension_gain_;
    for (int i = 1; i < n_ - 1; ++i) {
        const double u = u_cur_[static_cast<std::size_t>(i)];
        const double v = (u - u_prev_[static_cast<std::size_t>(i)]) / dt_;
        const double gx = (u_cur_[static_cast<std::size_t>(i + 1)] - u) / h_;
        const double curv = (u_cur_[static_cast<std::size_t>(i + 1)] - 2.0 * u +
                             u_cur_[static_cast<std::size_t>(i - 1)]) /
                            (h_ * h_);
        e += v * v + ceff2 * gx * gx + kappa_sq_ * curv * curv;
    }
    return 0.5 * h_ * e;
}

double StringNL::max_amplitude() const noexcept {
    double m = 0.0;
    for (float v : u_cur_) m = std::max(m, std::abs(static_cast<double>(v)));
    return m;
}

}  // namespace resonance
