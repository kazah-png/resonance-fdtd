// SPDX-License-Identifier: MIT
// RESONANCE-FDTD - damped Kirchhoff-Love stiff plate / membrane FDTD solver.
#pragma once

#include <array>
#include <cstdint>

#include "dsp/simd_grid.hpp"
#include "physics/cfl.hpp"

namespace resonance {

enum class BoundaryCondition : std::uint8_t {
    Clamped,
    SimplySupported,
    FreeEdge,
};

struct PlateConfig {
    int nx = 65;                      // nodes along x (isotropic cells)
    int ny = 65;                      // nodes along y
    double length_x = 0.6;            // nominal metres
    double length_y = 0.6;            // nominal metres
    double wave_speed = 180.0;        // c [m/s], membrane tension
    double stiffness = 0.0;           // kappa [m^2/s], plate bending
    double t60 = 2.0;                 // seconds at the fundamental
    double hf_damping = 2.0e-3;       // sigma1 [m^2/s]
    BoundaryCondition boundary = BoundaryCondition::FreeEdge;
    double sample_rate = 48000.0;
    int oversample = 1;               // 1 or 2
    double strike_sigma_cells = 1.1;  // mallet footprint (Gaussian sigma, cells)
};

struct PlateDiagnostics {
    int nx = 0;
    int ny = 0;
    double h = 0.0;
    double dt = 0.0;
    double h_min = 0.0;
    double courant = 0.0;
    double sigma0 = 0.0;
    double sigma1 = 0.0;
    double length_x = 0.0;
    double length_y = 0.0;
    bool stable = false;
    bool coarsened = false;
};

class Plate2D {
public:
    Plate2D() = default;
    Plate2D(const Plate2D&) = delete;
    Plate2D& operator=(const Plate2D&) = delete;

    // Allocates memory.  Never call from the audio callback.
    void configure(const PlateConfig& cfg);
    void reset() noexcept;

    // Strike with a raised-cosine force envelope.  Normalised coordinates in
    // [0, 1]; force is an acceleration [m/s^2]; duration in milliseconds.
    void strike(double nx_pos, double ny_pos, double force, double duration_ms) noexcept;

    // Test/analysis helper: initialise a pure simply-supported eigenmode.
    void set_modal_state(int m, int n, double amplitude) noexcept;

    // Adds an external acceleration over the current timestep (string bridge
    // coupling).  Normalised coordinates.
    void add_force(double nx_pos, double ny_pos, double force) noexcept;

    // Advances one audio frame (may run several internal CFL substeps).
    void step() noexcept;

    float pickup(double nx_pos, double ny_pos) const noexcept;
    float pickup_velocity(double nx_pos, double ny_pos) const noexcept;

    double energy() const noexcept;
    double max_amplitude() const noexcept;

    // Direct node access for modal analysis / research tooling.
    float node(int i, int j) const noexcept { return u_cur_.at(i, j); }

    const PlateConfig& config() const noexcept { return cfg_; }
    const PlateDiagnostics& diagnostics() const noexcept { return diag_; }
    bool configured() const noexcept { return nx_ > 0; }

private:
    struct ActiveStrike {
        int ci = 0;
        int cj = 0;
        float amplitude = 0.0f;
        int remaining = 0;
        int total = 0;
        bool active = false;
    };

    void substep() noexcept;
    void reflect_ghosts() noexcept;
    void enforce_boundaries() noexcept;
    void rotate_buffers() noexcept;
    void accumulate_strike(ActiveStrike& s) noexcept;
    void add_kernel_force(double nx_pos, double ny_pos, float force) noexcept;

    PlateConfig cfg_{};
    PlateDiagnostics diag_{};

    int nx_ = 0;
    int ny_ = 0;
    int pad_ = 2;
    double sr_internal_ = 48000.0;
    double dt_ = 1.0 / 48000.0;
    double h_ = 0.01;
    double sigma0_ = 0.0;
    double sigma1_ = 0.0;
    double c2_ = 0.0;
    double kappa2_ = 0.0;

    PlateUpdateCoefficients coeffs_{};
    SimdGrid2D u_prev_{};
    SimdGrid2D u_cur_{};
    SimdGrid2D u_next_{};
    SimdGrid2D lap_{};
    SimdGrid2D lap_prev_{};
    SimdGrid2D bih_{};
    SimdGrid2D force_{};

    std::array<ActiveStrike, 16> strikes_{};
    std::array<float, 25> kernel_{};
    bool has_biharmonic_ = false;
};

}  // namespace resonance
