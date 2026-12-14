// SPDX-License-Identifier: MIT
// Verifies that the AVX2/NEON kernels match the scalar reference bit-for-bit
// up to floating point reassociation error.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "dsp/simd_grid.hpp"

namespace {

int failures = 0;

void compare(const char* name, const std::vector<float>& a,
             const std::vector<float>& b, double tolerance) {
    double max_diff = 0.0;
    double max_ref = 1.0e-30;
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (!std::isfinite(a[i]) || !std::isfinite(b[i])) {
            std::printf("[simd] %s: non-finite output\n", name);
            ++failures;
            return;
        }
        max_diff = std::max(max_diff, std::abs(static_cast<double>(a[i] - b[i])));
        max_ref = std::max(max_ref, std::abs(static_cast<double>(a[i])));
    }
    const double relative = max_diff / max_ref;
    std::printf("[simd] %-22s max |scalar-simd| = %.3e (relative %.3e)\n", name,
                max_diff, relative);
    if (relative > tolerance) {
        std::printf("[simd] %s: tolerance exceeded\n", name);
        ++failures;
    }
}

}  // namespace

int main() {
    std::printf("[simd] backend: %s\n", resonance::simd_backend());

    constexpr int nx = 67;
    constexpr int ny = 53;
    constexpr int pad = 2;
    resonance::SimdGrid2D u(nx, ny, pad);
    resonance::SimdGrid2D up(nx, ny, pad);
    resonance::SimdGrid2D lap(nx, ny, pad);
    resonance::SimdGrid2D lap_prev(nx, ny, pad);
    resonance::SimdGrid2D bih(nx, ny, pad);
    resonance::SimdGrid2D force(nx, ny, pad);
    resonance::SimdGrid2D out_scalar(nx, ny, pad);
    resonance::SimdGrid2D out_simd(nx, ny, pad);
    resonance::SimdGrid2D un_scalar(nx, ny, pad);
    resonance::SimdGrid2D un_simd(nx, ny, pad);
    resonance::SimdGrid2D lap_scalar(nx, ny, pad);
    resonance::SimdGrid2D lap_simd(nx, ny, pad);

    for (int j = -pad; j < ny + pad; ++j) {
        for (int i = -pad; i < nx + pad; ++i) {
            const float x = static_cast<float>(i);
            const float y = static_cast<float>(j);
            u.at(i, j) = std::sin(0.11f * x + 0.07f * y) + 0.3f * std::cos(0.31f * x - 0.17f * y);
            up.at(i, j) = std::cos(0.13f * x * 0.5f) * std::sin(0.23f * y);
            lap.at(i, j) = 0.2f * std::sin(0.21f * x + 0.11f * y);
            lap_prev.at(i, j) = 0.2f * std::cos(0.17f * x - 0.09f * y);
            bih.at(i, j) = 0.05f * std::cos(0.29f * x + 0.19f * y);
            force.at(i, j) = 0.01f * std::sin(0.37f * x - 0.21f * y);
        }
    }

    const auto view = u.view();
    const float inv_h2 = 1.0f / (0.01f * 0.01f);
    const float inv_h4 = inv_h2 * inv_h2;

    resonance::laplacian2d_scalar(out_scalar.data(), u.data(), view, inv_h2, 0, ny);
    resonance::laplacian2d_simd(out_simd.data(), u.data(), view, inv_h2, 0, ny);
    compare("laplacian2d", std::vector<float>(out_scalar.data(),
                                              out_scalar.data() + out_scalar.elements()),
            std::vector<float>(out_simd.data(), out_simd.data() + out_simd.elements()), 1e-4);

    resonance::biharmonic2d_scalar(out_scalar.data(), u.data(), view, inv_h4, 0, ny);
    resonance::biharmonic2d_simd(out_simd.data(), u.data(), view, inv_h4, 0, ny);
    // The 13-point stencil is a fourth difference scaled by 1/h^4, so the
    // absolute values are large and cancellation amplifies float rounding.
    compare("biharmonic2d", std::vector<float>(out_scalar.data(),
                                               out_scalar.data() + out_scalar.elements()),
            std::vector<float>(out_simd.data(), out_simd.data() + out_simd.elements()), 2e-3);

    resonance::PlateUpdateCoefficients pc;
    pc.u = 1.99f;
    pc.up = -0.99f;
    pc.lap = 1.0e-6f;
    pc.bih = -2.0e-7f;
    pc.s1 = 1.0e-5f;
    resonance::plate_combine_scalar(out_scalar.data(), u.data(), up.data(), lap.data(),
                                    lap_prev.data(), bih.data(), view, pc, 0, ny);
    resonance::plate_combine_simd(out_simd.data(), u.data(), up.data(), lap.data(),
                                  lap_prev.data(), bih.data(), view, pc, 0, ny);
    compare("plate_combine", std::vector<float>(out_scalar.data(),
                                                out_scalar.data() + out_scalar.elements()),
            std::vector<float>(out_simd.data(), out_simd.data() + out_simd.elements()), 2e-6);

    resonance::plate_step2d_scalar(un_scalar.data(), lap_scalar.data(), u.data(),
                                   up.data(), lap_prev.data(), force.data(), view, pc,
                                   inv_h2, inv_h4, 1.0e-6f, true, 0, ny);
    resonance::plate_step2d_simd(un_simd.data(), lap_simd.data(), u.data(), up.data(),
                                 lap_prev.data(), force.data(), view, pc, inv_h2, inv_h4,
                                 1.0e-6f, true, 0, ny);
    compare("plate_step2d", std::vector<float>(un_scalar.data(),
                                                un_scalar.data() + un_scalar.elements()),
            std::vector<float>(un_simd.data(), un_simd.data() + un_simd.elements()), 2e-4);
    compare("plate_step2d lap", std::vector<float>(lap_scalar.data(),
                                                    lap_scalar.data() + lap_scalar.elements()),
            std::vector<float>(lap_simd.data(), lap_simd.data() + lap_simd.elements()), 1e-4);

    resonance::PlateUpdateCoefficients pc0 = pc;
    pc0.bih = 0.0f;
    resonance::plate_step2d_scalar(un_scalar.data(), lap_scalar.data(), u.data(),
                                   up.data(), lap_prev.data(), force.data(), view, pc0,
                                   inv_h2, inv_h4, 1.0e-6f, false, 0, ny);
    resonance::plate_step2d_simd(un_simd.data(), lap_simd.data(), u.data(), up.data(),
                                 lap_prev.data(), force.data(), view, pc0, inv_h2, inv_h4,
                                 1.0e-6f, false, 0, ny);
    compare("plate_step2d no-kappa",
            std::vector<float>(un_scalar.data(), un_scalar.data() + un_scalar.elements()),
            std::vector<float>(un_simd.data(), un_simd.data() + un_simd.elements()), 2e-6);

    // 3D room kernels.
    constexpr int rx = 31;
    constexpr int ry = 27;
    constexpr int rz = 19;
    resonance::SimdGrid3D p(rx, ry, rz, 1);
    resonance::SimdGrid3D pp(rx, ry, rz, 1);
    resonance::SimdGrid3D l3(rx, ry, rz, 1);
    resonance::SimdGrid3D d3s(rx, ry, rz, 1);
    resonance::SimdGrid3D d3v(rx, ry, rz, 1);
    for (int k = -1; k < rz + 1; ++k) {
        for (int j = -1; j < ry + 1; ++j) {
            for (int i = -1; i < rx + 1; ++i) {
                const float x = static_cast<float>(i);
                const float y = static_cast<float>(j);
                const float z = static_cast<float>(k);
                p.at(i, j, k) = std::sin(0.19f * x + 0.07f * y - 0.11f * z);
                pp.at(i, j, k) = 0.4f * std::cos(0.13f * x - 0.05f * y + 0.17f * z);
                l3.at(i, j, k) = 0.1f * std::sin(0.23f * x + 0.09f * z);
            }
        }
    }
    const auto v3 = p.view();
    resonance::laplacian3d_scalar(d3s.data(), p.data(), v3, inv_h2, 0, rz);
    resonance::laplacian3d_simd(d3v.data(), p.data(), v3, inv_h2, 0, rz);
    compare("laplacian3d", std::vector<float>(d3s.data(), d3s.data() + d3s.elements()),
            std::vector<float>(d3v.data(), d3v.data() + d3v.elements()), 1e-4);

    resonance::RoomUpdateCoefficients rc;
    rc.u = 1.98f;
    rc.up = -0.98f;
    rc.lap = 5.0e-6f;
    resonance::room_combine_scalar(d3s.data(), p.data(), pp.data(), l3.data(), v3, rc, 0, rz);
    resonance::room_combine_simd(d3v.data(), p.data(), pp.data(), l3.data(), v3, rc, 0, rz);
    compare("room_combine", std::vector<float>(d3s.data(), d3s.data() + d3s.elements()),
            std::vector<float>(d3v.data(), d3v.data() + d3v.elements()), 2e-6);

    if (failures == 0) std::printf("[simd] OK - vector kernels match the reference\n");
    return failures == 0 ? 0 : 1;
}
