// SPDX-License-Identifier: MIT
// 2D damped stiff-plate / membrane FDTD time stepping.
#include "physics/plate_2d.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace resonance {
namespace {

constexpr double kTwoPi = 6.28318530717958647692;

inline int clampi(int v, int lo, int hi) noexcept {
    return v < lo ? lo : (v > hi ? hi : v);
}

inline float lerp(float a, float b, float t) noexcept { return a + (b - a) * t; }

}  // namespace

void Plate2D::configure(const PlateConfig& cfg) {
    if (cfg.nx < 4 || cfg.ny < 4) {
        throw std::invalid_argument("Plate2D: nx and ny must be >= 4");
    }
    if (!(cfg.length_x > 0.0) || !(cfg.length_y > 0.0)) {
        throw std::invalid_argument("Plate2D: lengths must be positive");
    }
    if (!(cfg.sample_rate >= 8000.0)) {
        throw std::invalid_argument("Plate2D: sample rate too low");
    }
    cfg_ = cfg;
    cfg_.oversample = std::clamp(cfg.oversample, 1, 4);
    sr_internal_ = cfg_.sample_rate * cfg_.oversample;
    dt_ = 1.0 / sr_internal_;

    sigma0_ = 6.907755278982137 / std::max(cfg_.t60, 0.02);
    sigma1_ = std::max(0.0, cfg_.hf_damping);
    c2_ = cfg_.wave_speed * cfg_.wave_speed;
    kappa2_ = cfg_.stiffness * cfg_.stiffness;
    has_biharmonic_ = kappa2_ > 0.0;

    const double h_min =
        cfl::min_spacing_plate(cfg_.wave_speed, std::abs(cfg_.stiffness), sigma0_,
                               sigma1_, dt_);

    // Free edges use mirror ghost nodes; the extrapolated biharmonic stencil
    // needs a little more margin than the periodic von-Neumann bound.
    const double safety =
        (cfg_.boundary == BoundaryCondition::FreeEdge) ? 1.12 : 1.02;
    const double h_required = h_min * safety;

    // Isotropic grid: h comes from the x resolution.  If the requested grid
    // violates the CFL bound it is coarsened automatically.
    int nx = cfg_.nx;
    double h = cfg_.length_x / static_cast<double>(nx - 1);
    bool coarsened = false;
    if (h < h_required) {
        const int reduced =
            static_cast<int>(std::floor(cfg_.length_x / h_required)) + 1;
        nx = std::max(4, reduced);
        h = cfg_.length_x / static_cast<double>(nx - 1);
        coarsened = true;
    }
    if (h < h_required * (1.0 - 1.0e-9)) {
        throw std::invalid_argument(
            "Plate2D: plate is too small for the requested stiffness at this "
            "sample rate (CFL)");
    }
    const int ny = std::max(4, static_cast<int>(std::lround(cfg_.length_y / h)) + 1);

    nx_ = nx;
    ny_ = ny;
    h_ = h;
    pad_ = 2;

    diag_.nx = nx_;
    diag_.ny = ny_;
    diag_.h = h_;
    diag_.dt = dt_;
    diag_.h_min = h_min;
    diag_.courant = cfg_.wave_speed * dt_ * std::sqrt(2.0) / h_;
    diag_.sigma0 = sigma0_;
    diag_.sigma1 = sigma1_;
    diag_.length_x = (nx_ - 1) * h_;
    diag_.length_y = (ny_ - 1) * h_;
    diag_.coarsened = coarsened;
    diag_.stable = cfl::plate_stable(cfg_.wave_speed, std::abs(cfg_.stiffness),
                                     sigma0_, sigma1_, dt_, h_);
    if (!diag_.stable) {
        throw std::invalid_argument("Plate2D: parameters violate the CFL bound");
    }

    u_prev_.resize(nx_, ny_, pad_);
    u_cur_.resize(nx_, ny_, pad_);
    u_next_.resize(nx_, ny_, pad_);
    lap_.resize(nx_, ny_, pad_);
    lap_prev_.resize(nx_, ny_, pad_);
    bih_.resize(nx_, ny_, pad_);
    force_.resize(nx_, ny_, pad_);

    coeffs_.u = static_cast<float>(2.0 - 2.0 * sigma0_ * dt_);
    coeffs_.up = static_cast<float>(-1.0 + 2.0 * sigma0_ * dt_);
    coeffs_.lap = static_cast<float>(dt_ * dt_ * c2_);
    coeffs_.bih = static_cast<float>(-dt_ * dt_ * kappa2_);
    coeffs_.s1 = static_cast<float>(2.0 * sigma1_ * dt_);

    // Small Gaussian mallet footprint (5x5 cells).
    double sum = 0.0;
    const double sigma = std::clamp(cfg_.strike_sigma_cells, 0.35, 2.0);
    for (int dj = -2; dj <= 2; ++dj) {
        for (int di = -2; di <= 2; ++di) {
            const double r2 = static_cast<double>(di * di + dj * dj);
            const double w = std::exp(-r2 / (2.0 * sigma * sigma));
            kernel_[static_cast<std::size_t>((dj + 2) * 5 + (di + 2))] =
                static_cast<float>(w);
            sum += w;
        }
    }
    const float inv_sum = static_cast<float>(1.0 / sum);
    for (float& w : kernel_) w *= inv_sum;

    reset();
}

void Plate2D::reset() noexcept {
    u_prev_.clear();
    u_cur_.clear();
    u_next_.clear();
    lap_.clear();
    lap_prev_.clear();
    bih_.clear();
    force_.clear();
    for (ActiveStrike& s : strikes_) s = ActiveStrike{};
}

void Plate2D::set_modal_state(int m, int n, double amplitude) noexcept {
    if (nx_ < 3) return;
    u_prev_.clear();
    u_cur_.clear();
    u_next_.clear();
    lap_.clear();
    lap_prev_.clear();
    force_.clear();
    const double kx = 3.14159265358979323846 * static_cast<double>(m) /
                      static_cast<double>(nx_ - 1);
    const double ky = 3.14159265358979323846 * static_cast<double>(n) /
                      static_cast<double>(ny_ - 1);
    for (int j = 0; j < ny_; ++j) {
        for (int i = 0; i < nx_; ++i) {
            const float v = static_cast<float>(amplitude * std::sin(kx * i) * std::sin(ky * j));
            u_cur_.at(i, j) = v;
            u_prev_.at(i, j) = v;
        }
    }
}

void Plate2D::add_kernel_force(double nx_pos, double ny_pos, float force) noexcept {
    const int ci = clampi(static_cast<int>(std::lround(nx_pos * (nx_ - 1))), 0, nx_ - 1);
    const int cj = clampi(static_cast<int>(std::lround(ny_pos * (ny_ - 1))), 0, ny_ - 1);
    for (int dj = -2; dj <= 2; ++dj) {
        const int j = cj + dj;
        if (j < 0 || j >= ny_) continue;
        for (int di = -2; di <= 2; ++di) {
            const int i = ci + di;
            if (i < 0 || i >= nx_) continue;
            force_.at(i, j) +=
                force * kernel_[static_cast<std::size_t>((dj + 2) * 5 + (di + 2))];
        }
    }
}

void Plate2D::strike(double nx_pos, double ny_pos, double force,
                     double duration_ms) noexcept {
    ActiveStrike* slot = nullptr;
    for (ActiveStrike& s : strikes_) {
        if (!s.active) {
            slot = &s;
            break;
        }
    }
    if (slot == nullptr) {
        slot = &strikes_[0];  // steal the oldest slot
    }
    const int total = std::max(
        1, static_cast<int>(std::lround(std::max(0.05, duration_ms) * 1.0e-3 * sr_internal_)));
    slot->ci = clampi(static_cast<int>(std::lround(nx_pos * (nx_ - 1))), 0, nx_ - 1);
    slot->cj = clampi(static_cast<int>(std::lround(ny_pos * (ny_ - 1))), 0, ny_ - 1);
    slot->amplitude = static_cast<float>(force);
    slot->remaining = total;
    slot->total = total;
    slot->active = true;
}

void Plate2D::accumulate_strike(ActiveStrike& s) noexcept {
    if (!s.active) return;
    const int elapsed = s.total - s.remaining;
    const float phase =
        static_cast<float>(elapsed) + 0.5f;
    const float env =
        0.5f - 0.5f * std::cos(static_cast<float>(kTwoPi) * phase /
                               static_cast<float>(s.total));
    const float amp = s.amplitude * env;
    for (int dj = -2; dj <= 2; ++dj) {
        const int j = s.cj + dj;
        if (j < 0 || j >= ny_) continue;
        for (int di = -2; di <= 2; ++di) {
            const int i = s.ci + di;
            if (i < 0 || i >= nx_) continue;
            force_.at(i, j) +=
                amp * kernel_[static_cast<std::size_t>((dj + 2) * 5 + (di + 2))];
        }
    }
    --s.remaining;
    if (s.remaining <= 0) s.active = false;
}

void Plate2D::add_force(double nx_pos, double ny_pos, double force) noexcept {
    add_kernel_force(nx_pos, ny_pos, static_cast<float>(force));
}

void Plate2D::reflect_ghosts() noexcept {
    if (cfg_.boundary == BoundaryCondition::FreeEdge) {
        // Natural Kirchhoff free edge (zero bending moment and zero effective
        // shear).  With second-order central differences these give
        //   u(-1) = 2 u(0) - u(1)
        //   u(-2) = u(2) - 4 u(1) + 4 u(0)
        // and the mirrored expressions at the far edge.  Corners are filled by
        // applying the same one-dimensional formulas along both axes.
        for (int i = 0; i < nx_; ++i) {
            const float u0 = u_cur_.at(i, 0);
            const float u1 = u_cur_.at(i, 1);
            const float u2 = u_cur_.at(i, 2);
            u_cur_.at(i, -1) = 2.0f * u0 - u1;
            u_cur_.at(i, -2) = u2 - 4.0f * u1 + 4.0f * u0;
            const float v0 = u_cur_.at(i, ny_ - 1);
            const float v1 = u_cur_.at(i, ny_ - 2);
            const float v2 = u_cur_.at(i, ny_ - 3);
            u_cur_.at(i, ny_) = 2.0f * v0 - v1;
            u_cur_.at(i, ny_ + 1) = v2 - 4.0f * v1 + 4.0f * v0;
        }
        for (int j = -1; j <= ny_; ++j) {
            const float u0 = u_cur_.at(0, j);
            const float u1 = u_cur_.at(1, j);
            const float u2 = u_cur_.at(2, j);
            u_cur_.at(-1, j) = 2.0f * u0 - u1;
            u_cur_.at(-2, j) = u2 - 4.0f * u1 + 4.0f * u0;
            const float v0 = u_cur_.at(nx_ - 1, j);
            const float v1 = u_cur_.at(nx_ - 2, j);
            const float v2 = u_cur_.at(nx_ - 3, j);
            u_cur_.at(nx_, j) = 2.0f * v0 - v1;
            u_cur_.at(nx_ + 1, j) = v2 - 4.0f * v1 + 4.0f * v0;
        }
        return;
    }

    const bool odd = cfg_.boundary == BoundaryCondition::SimplySupported;
    const int p = pad_;
    for (int j = -p; j < ny_ + p; ++j) {
        for (int i = -p; i < nx_ + p; ++i) {
            if (i >= 0 && i < nx_ && j >= 0 && j < ny_) continue;
            int ii = i;
            int jj = j;
            float sign = 1.0f;
            if (i < 0) {
                ii = -i;
                if (odd) sign = -sign;
            } else if (i >= nx_) {
                ii = 2 * nx_ - 2 - i;
                if (odd) sign = -sign;
            }
            if (j < 0) {
                jj = -j;
                if (odd) sign = -sign;
            } else if (j >= ny_) {
                jj = 2 * ny_ - 2 - j;
                if (odd) sign = -sign;
            }
            u_cur_.at(i, j) = sign * u_cur_.at(ii, jj);
        }
    }
}

void Plate2D::enforce_boundaries() noexcept {
    if (cfg_.boundary == BoundaryCondition::FreeEdge) {
        // A free edge is a mirror (Neumann) extension.  The extrapolated
        // biharmonic stencil has a very weakly growing edge mode; a thin lossy
        // rim (three nodes) removes it without touching the interior.
        constexpr float kEdgeLoss = 5.0e-4f;
        const int kRim = std::clamp(nx_ / 20, 2, 3);
        for (int j = 0; j < ny_; ++j) {
            for (int i = 0; i < nx_; ++i) {
                if (i >= kRim && i < nx_ - kRim && j >= kRim && j < ny_ - kRim) {
                    continue;
                }
                const float u = u_cur_.at(i, j);
                u_next_.at(i, j) = u + (u_next_.at(i, j) - u) * (1.0f - kEdgeLoss);
            }
        }
        // The 90-degree free corners need the full Kirchhoff corner condition
        // (zero twisting moment); a small lossy corner pad removes the weak
        // corner-localised mode that the one-dimensional extrapolation leaves.
        constexpr float kCornerLoss = 0.05f;
        const int kCorner = std::clamp(nx_ / 10, 3, 5);
        const int cx[4] = {0, nx_ - 1, 0, nx_ - 1};
        const int cy[4] = {0, 0, ny_ - 1, ny_ - 1};
        for (int c = 0; c < 4; ++c) {
            for (int dj = -kCorner; dj <= kCorner; ++dj) {
                const int j = cy[c] + dj;
                if (j < 0 || j >= ny_) continue;
                for (int di = -kCorner; di <= kCorner; ++di) {
                    const int i = cx[c] + di;
                    if (i < 0 || i >= nx_) continue;
                    const float u = u_cur_.at(i, j);
                    u_next_.at(i, j) = u + (u_next_.at(i, j) - u) * (1.0f - kCornerLoss);
                }
            }
        }
        return;
    }
    const int last_x = nx_ - 1;
    const int last_y = ny_ - 1;
    const bool clamped = cfg_.boundary == BoundaryCondition::Clamped;
    for (int i = 0; i < nx_; ++i) {
        u_next_.at(i, 0) = 0.0f;
        u_next_.at(i, last_y) = 0.0f;
        if (clamped) {
            u_next_.at(i, 1) = 0.0f;
            u_next_.at(i, last_y - 1) = 0.0f;
        }
    }
    for (int j = 0; j < ny_; ++j) {
        u_next_.at(0, j) = 0.0f;
        u_next_.at(last_x, j) = 0.0f;
        if (clamped) {
            u_next_.at(1, j) = 0.0f;
            u_next_.at(last_x - 1, j) = 0.0f;
        }
    }
}

void Plate2D::rotate_buffers() noexcept {
    std::swap(u_prev_, u_cur_);
    std::swap(u_cur_, u_next_);
}

void Plate2D::substep() noexcept {
    reflect_ghosts();

    const Grid2DView view = u_cur_.view();
    const float inv_h2 = static_cast<float>(1.0 / (h_ * h_));
    laplacian2d(lap_.data(), u_cur_.data(), view, inv_h2, 0, ny_);
    if (has_biharmonic_) {
        const float inv_h4 = static_cast<float>(1.0 / (h_ * h_ * h_ * h_));
        biharmonic2d(bih_.data(), u_cur_.data(), view, inv_h4, 0, ny_);
    }

    for (ActiveStrike& s : strikes_) accumulate_strike(s);

    plate_combine(u_next_.data(), u_cur_.data(), u_prev_.data(), lap_.data(),
                  lap_prev_.data(), bih_.data(), view, coeffs_, 0, ny_);

    const float dt2 = static_cast<float>(dt_ * dt_);
    const int nx = nx_;
    const int ny = ny_;
    for (int j = 0; j < ny; ++j) {
        float* un = u_next_.row(j);
        const float* f = force_.row(j);
        for (int i = 0; i < nx; ++i) {
            un[i] += dt2 * f[i];
        }
    }
    force_.clear();

    enforce_boundaries();
    rotate_buffers();
    std::swap(lap_, lap_prev_);
}

void Plate2D::step() noexcept {
    for (int s = 0; s < cfg_.oversample; ++s) substep();
}

float Plate2D::pickup(double nx_pos, double ny_pos) const noexcept {
    const double x = std::clamp(nx_pos, 0.0, 1.0) * static_cast<double>(nx_ - 1);
    const double y = std::clamp(ny_pos, 0.0, 1.0) * static_cast<double>(ny_ - 1);
    const int i0 = clampi(static_cast<int>(std::floor(x)), 0, nx_ - 1);
    const int j0 = clampi(static_cast<int>(std::floor(y)), 0, ny_ - 1);
    const int i1 = std::min(i0 + 1, nx_ - 1);
    const int j1 = std::min(j0 + 1, ny_ - 1);
    const float tx = static_cast<float>(x - i0);
    const float ty = static_cast<float>(y - j0);
    const float a = lerp(u_cur_.at(i0, j0), u_cur_.at(i1, j0), tx);
    const float b = lerp(u_cur_.at(i0, j1), u_cur_.at(i1, j1), tx);
    return lerp(a, b, ty);
}

float Plate2D::pickup_velocity(double nx_pos, double ny_pos) const noexcept {
    const double x = std::clamp(nx_pos, 0.0, 1.0) * static_cast<double>(nx_ - 1);
    const double y = std::clamp(ny_pos, 0.0, 1.0) * static_cast<double>(ny_ - 1);
    const int i0 = clampi(static_cast<int>(std::floor(x)), 0, nx_ - 1);
    const int j0 = clampi(static_cast<int>(std::floor(y)), 0, ny_ - 1);
    const int i1 = std::min(i0 + 1, nx_ - 1);
    const int j1 = std::min(j0 + 1, ny_ - 1);
    const float tx = static_cast<float>(x - i0);
    const float ty = static_cast<float>(y - j0);
    const float a = lerp(u_cur_.at(i0, j0) - u_prev_.at(i0, j0),
                         u_cur_.at(i1, j0) - u_prev_.at(i1, j0), tx);
    const float b = lerp(u_cur_.at(i0, j1) - u_prev_.at(i0, j1),
                         u_cur_.at(i1, j1) - u_prev_.at(i1, j1), tx);
    return lerp(a, b, ty) / static_cast<float>(dt_);
}

double Plate2D::energy() const noexcept {
    double e = 0.0;
    const double h2 = h_ * h_;
    const double inv_h = 1.0 / h_;
    const double inv_h2 = 1.0 / h2;
    for (int j = 1; j < ny_ - 1; ++j) {
        for (int i = 1; i < nx_ - 1; ++i) {
            const double u = u_cur_.at(i, j);
            const double v = (u_cur_.at(i, j) - u_prev_.at(i, j)) / dt_;
            const double gx = (u_cur_.at(i + 1, j) - u) * inv_h;
            const double gy = (u_cur_.at(i, j + 1) - u) * inv_h;
            const double lap =
                (u_cur_.at(i + 1, j) + u_cur_.at(i - 1, j) + u_cur_.at(i, j + 1) +
                 u_cur_.at(i, j - 1) - 4.0 * u) *
                inv_h2;
            e += v * v + c2_ * (gx * gx + gy * gy) + kappa2_ * lap * lap;
        }
    }
    return 0.5 * h2 * e;
}

double Plate2D::max_amplitude() const noexcept {
    double m = 0.0;
    for (int j = 0; j < ny_; ++j) {
        for (int i = 0; i < nx_; ++i) {
            m = std::max(m, std::abs(static_cast<double>(u_cur_.at(i, j))));
        }
    }
    return m;
}

}  // namespace resonance
