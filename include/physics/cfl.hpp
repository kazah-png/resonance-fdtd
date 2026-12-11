// SPDX-License-Identifier: MIT
// RESONANCE-FDTD - Courant-Friedrichs-Lewy calculators for the FDTD solvers.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace resonance::cfl {

constexpr double kInfinity = std::numeric_limits<double>::infinity();

// Smallest isotropic grid spacing h (metres) for the explicit stiff-plate
// scheme using the 5-point Laplacian and the 13-point biharmonic stencil.
//
// Von-Neumann analysis of
//   u^{n+1} = (2-2s0k)u - (1-2s0k)u^{n-1}
//             + k^2 c^2 L u - k^2 kappa^2 B u + 2 s1 k (L u - L u^{n-1})
// with max eigenvalues lambda_L = -8/h^2 and lambda_B = 64/h^4 yields
//
//   8 c^2 k^2/h^2 + 64 kappa^2 k^2/h^4 + 32 s1 k/h^2 <= 4 (1 - s0 k)
//
// whose positive root is
//
//   h^2 = 4 (A + sqrt(A^2 + 4 B kappa^2 k^2)) / B,
//   A = c^2 k^2 + 4 s1 k,  B = 4 (1 - s0 k).
//
// The extra inequality s0 k + 8 s1 k / h^2 <= 1 keeps the lower root inside
// the unit circle as well.
inline double min_spacing_plate(double c, double kappa, double sigma0,
                                double sigma1, double dt) {
    if (!(dt > 0.0) || !(c >= 0.0) || !(kappa >= 0.0) || sigma0 < 0.0 ||
        sigma1 < 0.0) {
        throw std::invalid_argument("cfl::min_spacing_plate: invalid parameters");
    }
    const double k = dt;
    const double A = c * c * k * k + 4.0 * sigma1 * k;
    const double B = 4.0 * (1.0 - sigma0 * k);
    if (B <= 0.0) return kInfinity;
    const double root = 4.0 * (A + std::sqrt(A * A + 4.0 * B * kappa * kappa * k * k)) / B;
    const double damp_root = 8.0 * sigma1 * k / (1.0 - sigma0 * k);
    return std::sqrt(std::max(0.0, std::max(root, damp_root)));
}

// Largest time step for a given spacing (bisection; the bound is monotone).
inline double max_dt_plate(double c, double kappa, double sigma0, double sigma1,
                           double h, double upper_bound = 1.0) {
    if (!(h > 0.0)) throw std::invalid_argument("cfl::max_dt_plate: h must be > 0");
    if (c <= 0.0 && kappa <= 0.0) return upper_bound;
    auto ok = [&](double dt) {
        const double hm = min_spacing_plate(c, kappa, sigma0, sigma1, dt);
        return hm <= h;
    };
    if (ok(upper_bound)) return upper_bound;
    double lo = 1.0e-12;
    double hi = upper_bound;
    if (!ok(lo)) return 0.0;
    for (int i = 0; i < 96; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (ok(mid)) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return lo;
}

inline bool plate_stable(double c, double kappa, double sigma0, double sigma1,
                         double dt, double h) {
    const double hm = min_spacing_plate(c, kappa, sigma0, sigma1, dt);
    const bool damping = sigma0 * dt + 8.0 * sigma1 * dt / (h * h) <= 1.0;
    return h >= hm * (1.0 - 1.0e-12) && damping;
}

// Normalised Courant number for the 2D 5-point Laplacian (must be <= 1).
inline double courant_2d(double c, double dt, double h) {
    return c * dt * std::sqrt(2.0) / h;
}

inline double courant_3d(double c, double dt, double h) {
    return c * dt * std::sqrt(3.0) / h;
}

inline double max_dt_3d(double c, double h) { return h / (c * std::sqrt(3.0)); }

// Smallest spacing for the 1D stiff string used by string_nl.
// k^2 (4 c^2/h^2 + 16 kappa^2/h^4) <= 4
inline double min_spacing_string(double c, double kappa, double dt) {
    if (!(dt > 0.0) || c < 0.0 || kappa < 0.0) {
        throw std::invalid_argument("cfl::min_spacing_string: invalid parameters");
    }
    const double ck2 = c * c * dt * dt;
    const double x = 0.5 * (ck2 + std::sqrt(ck2 * ck2 + 16.0 * kappa * kappa * dt * dt));
    return std::sqrt(std::max(0.0, x));
}

// Number of grid nodes so that the physical length is covered at spacing <= h.
inline int nodes_for_length(double length, double h) {
    if (!(length > 0.0) || !(h > 0.0)) {
        throw std::invalid_argument("cfl::nodes_for_length: invalid parameters");
    }
    const double n = std::floor(length / h + 1.0e-9) + 1.0;
    return std::max(3, static_cast<int>(n));
}

}  // namespace resonance::cfl
