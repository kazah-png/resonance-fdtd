// SPDX-License-Identifier: MIT
// 3D FDTD room acoustics: p_tt = c^2 lap(p) - 2 sigma0 p_t, with locally
// reacting walls whose reflection is low-pass filtered (frequency-dependent
// absorption).
#include "physics/room_3d.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "physics/cfl.hpp"

namespace resonance {
namespace {

inline int clampi(int v, int lo, int hi) noexcept {
    return v < lo ? lo : (v > hi ? hi : v);
}

inline float lerpf(float a, float b, float t) noexcept { return a + (b - a) * t; }

constexpr int kFaceX0 = 0;
constexpr int kFaceX1 = 1;
constexpr int kFaceY0 = 2;
constexpr int kFaceY1 = 3;
constexpr int kFaceZ0 = 4;
constexpr int kFaceZ1 = 5;

}  // namespace

void Room3D::configure(const RoomConfig& cfg) {
    if (cfg.nx < 4 || cfg.ny < 4 || cfg.nz < 4) {
        throw std::invalid_argument("Room3D: grid too small");
    }
    if (!(cfg.cell_size > 0.0) || !(cfg.wave_speed > 0.0)) {
        throw std::invalid_argument("Room3D: invalid cell size or wave speed");
    }
    cfg_ = cfg;
    cfg_.sample_rate = std::max(8000.0, cfg.sample_rate);
    nx_ = cfg_.nx;
    ny_ = cfg_.ny;
    nz_ = cfg_.nz;
    h_ = cfg_.cell_size;
    c2_ = cfg_.wave_speed * cfg_.wave_speed;
    sigma0_ = 6.907755278982137 / std::max(cfg_.t60, 0.02);
    reflection_ = static_cast<float>(std::clamp(cfg_.wall_reflection, 0.0, 0.999));
    alpha_ = static_cast<float>(std::clamp(1.0 - cfg_.hf_absorption, 0.02, 1.0));

    const double dt1 = 1.0 / cfg_.sample_rate;
    const double max_decim =
        std::floor(h_ / (cfg_.wave_speed * dt1 * std::sqrt(3.0)) + 1.0e-9);
    if (max_decim < 1.0) {
        throw std::invalid_argument(
            "Room3D: cell size violates the 3D CFL bound at this sample rate");
    }
    int decim = std::clamp(cfg_.decimation, 1, static_cast<int>(max_decim));
    cfg_.decimation = decim;
    dt_ = static_cast<double>(decim) / cfg_.sample_rate;

    diag_.nx = nx_;
    diag_.ny = ny_;
    diag_.nz = nz_;
    diag_.h = h_;
    diag_.dt = dt_;
    diag_.courant = cfg_.wave_speed * dt_ * std::sqrt(3.0) / h_;
    diag_.sigma0 = sigma0_;
    diag_.decimation = decim;
    diag_.decimation_clamped = decim != cfg.decimation;
    diag_.stable = diag_.courant <= 1.0;

    p_prev_.resize(nx_, ny_, nz_, 1);
    p_cur_.resize(nx_, ny_, nz_, 1);
    p_next_.resize(nx_, ny_, nz_, 1);
    lap_.resize(nx_, ny_, nz_, 1);

    face_lp_[kFaceX0].assign(static_cast<std::size_t>(ny_) * nz_, 0.0f);
    face_lp_[kFaceX1].assign(static_cast<std::size_t>(ny_) * nz_, 0.0f);
    face_lp_[kFaceY0].assign(static_cast<std::size_t>(nx_) * nz_, 0.0f);
    face_lp_[kFaceY1].assign(static_cast<std::size_t>(nx_) * nz_, 0.0f);
    face_lp_[kFaceZ0].assign(static_cast<std::size_t>(nx_) * ny_, 0.0f);
    face_lp_[kFaceZ1].assign(static_cast<std::size_t>(nx_) * ny_, 0.0f);

    coeffs_.u = static_cast<float>(2.0 - 2.0 * sigma0_ * dt_);
    coeffs_.up = static_cast<float>(-1.0 + 2.0 * sigma0_ * dt_);
    coeffs_.lap = static_cast<float>(dt_ * dt_ * c2_);

    countdown_ = 1;
    mic_ = 0.0f;
    pending_source_ = 0.0f;
    reset();
}

void Room3D::reset() noexcept {
    p_prev_.clear();
    p_cur_.clear();
    p_next_.clear();
    lap_.clear();
    for (auto& f : face_lp_) std::fill(f.begin(), f.end(), 0.0f);
    pending_source_ = 0.0f;
    mic_ = 0.0f;
    countdown_ = 1;
}

void Room3D::set_listener(double x, double y, double z) noexcept {
    listener_x_ = std::clamp(x, 0.0, 1.0);
    listener_y_ = std::clamp(y, 0.0, 1.0);
    listener_z_ = std::clamp(z, 0.0, 1.0);
}

void Room3D::add_source(double x, double y, double z, float value) noexcept {
    src_i_ = clampi(static_cast<int>(std::lround(std::clamp(x, 0.0, 1.0) * (nx_ - 1))), 0,
                    nx_ - 1);
    src_j_ = clampi(static_cast<int>(std::lround(std::clamp(y, 0.0, 1.0) * (ny_ - 1))), 0,
                    ny_ - 1);
    src_k_ = clampi(static_cast<int>(std::lround(std::clamp(z, 0.0, 1.0) * (nz_ - 1))), 0,
                    nz_ - 1);
    pending_source_ += value;
}

void Room3D::update_ghosts() noexcept {
    const float a = alpha_;
    const float r = reflection_;
    for (int k = 0; k < nz_; ++k) {
        for (int j = 0; j < ny_; ++j) {
            const std::size_t idx = static_cast<std::size_t>(k) * ny_ + j;
            float& s0 = face_lp_[kFaceX0][idx];
            const float b0 = p_cur_.at(0, j, k);
            s0 += a * (b0 - s0);
            p_cur_.at(-1, j, k) = r * s0;

            float& s1 = face_lp_[kFaceX1][idx];
            const float b1 = p_cur_.at(nx_ - 1, j, k);
            s1 += a * (b1 - s1);
            p_cur_.at(nx_, j, k) = r * s1;
        }
    }
    for (int k = 0; k < nz_; ++k) {
        for (int i = 0; i < nx_; ++i) {
            const std::size_t idx = static_cast<std::size_t>(k) * nx_ + i;
            float& s0 = face_lp_[kFaceY0][idx];
            const float b0 = p_cur_.at(i, 0, k);
            s0 += a * (b0 - s0);
            p_cur_.at(i, -1, k) = r * s0;

            float& s1 = face_lp_[kFaceY1][idx];
            const float b1 = p_cur_.at(i, ny_ - 1, k);
            s1 += a * (b1 - s1);
            p_cur_.at(i, ny_, k) = r * s1;
        }
    }
    for (int j = 0; j < ny_; ++j) {
        for (int i = 0; i < nx_; ++i) {
            const std::size_t idx = static_cast<std::size_t>(j) * nx_ + i;
            float& s0 = face_lp_[kFaceZ0][idx];
            const float b0 = p_cur_.at(i, j, 0);
            s0 += a * (b0 - s0);
            p_cur_.at(i, j, -1) = r * s0;

            float& s1 = face_lp_[kFaceZ1][idx];
            const float b1 = p_cur_.at(i, j, nz_ - 1);
            s1 += a * (b1 - s1);
            p_cur_.at(i, j, nz_) = r * s1;
        }
    }
}

void Room3D::substep() noexcept {
    update_ghosts();

    const Grid3DView view = p_cur_.view();
    const float inv_h2 = static_cast<float>(1.0 / (h_ * h_));
    laplacian3d(lap_.data(), p_cur_.data(), view, inv_h2, 0, nz_);
    room_combine(p_next_.data(), p_cur_.data(), p_prev_.data(), lap_.data(), view,
                 coeffs_, 0, nz_);

    if (pending_source_ != 0.0f) {
        static constexpr float w[3] = {0.25f, 1.0f, 0.25f};
        const float amp = pending_source_ / 3.375f;
        for (int dk = -1; dk <= 1; ++dk) {
            const int k = src_k_ + dk;
            if (k < 0 || k >= nz_) continue;
            for (int dj = -1; dj <= 1; ++dj) {
                const int j = src_j_ + dj;
                if (j < 0 || j >= ny_) continue;
                for (int di = -1; di <= 1; ++di) {
                    const int i = src_i_ + di;
                    if (i < 0 || i >= nx_) continue;
                    p_next_.at(i, j, k) +=
                        amp * w[di + 1] * w[dj + 1] * w[dk + 1];
                }
            }
        }
        pending_source_ = 0.0f;
    }

    std::swap(p_prev_, p_cur_);
    std::swap(p_cur_, p_next_);
}

void Room3D::step() noexcept {
    if (--countdown_ <= 0) {
        substep();
        countdown_ = cfg_.decimation;
    }
    mic_ = sample_at(listener_x_, listener_y_, listener_z_);
}

float Room3D::sample_at(double x, double y, double z) const noexcept {
    const double fx = std::clamp(x, 0.0, 1.0) * (nx_ - 1);
    const double fy = std::clamp(y, 0.0, 1.0) * (ny_ - 1);
    const double fz = std::clamp(z, 0.0, 1.0) * (nz_ - 1);
    const int i0 = clampi(static_cast<int>(std::floor(fx)), 0, nx_ - 1);
    const int j0 = clampi(static_cast<int>(std::floor(fy)), 0, ny_ - 1);
    const int k0 = clampi(static_cast<int>(std::floor(fz)), 0, nz_ - 1);
    const int i1 = std::min(i0 + 1, nx_ - 1);
    const int j1 = std::min(j0 + 1, ny_ - 1);
    const int k1 = std::min(k0 + 1, nz_ - 1);
    const float tx = static_cast<float>(fx - i0);
    const float ty = static_cast<float>(fy - j0);
    const float tz = static_cast<float>(fz - k0);

    const float c00 = lerpf(p_cur_.at(i0, j0, k0), p_cur_.at(i1, j0, k0), tx);
    const float c10 = lerpf(p_cur_.at(i0, j1, k0), p_cur_.at(i1, j1, k0), tx);
    const float c01 = lerpf(p_cur_.at(i0, j0, k1), p_cur_.at(i1, j0, k1), tx);
    const float c11 = lerpf(p_cur_.at(i0, j1, k1), p_cur_.at(i1, j1, k1), tx);
    return lerpf(lerpf(c00, c10, ty), lerpf(c01, c11, ty), tz);
}

double Room3D::energy() const noexcept {
    double e = 0.0;
    for (int k = 0; k < nz_; ++k) {
        for (int j = 0; j < ny_; ++j) {
            for (int i = 0; i < nx_; ++i) {
                const double p = p_cur_.at(i, j, k);
                e += p * p;
            }
        }
    }
    return e * h_ * h_ * h_;
}

double Room3D::max_pressure() const noexcept {
    double m = 0.0;
    for (int k = 0; k < nz_; ++k) {
        for (int j = 0; j < ny_; ++j) {
            for (int i = 0; i < nx_; ++i) {
                m = std::max(m, std::abs(static_cast<double>(p_cur_.at(i, j, k))));
            }
        }
    }
    return m;
}

}  // namespace resonance
