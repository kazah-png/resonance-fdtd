// SPDX-License-Identifier: MIT
// RESONANCE-FDTD - 3D acoustic room with frequency-dependent wall impedance.
#pragma once

#include <vector>

#include "dsp/simd_grid.hpp"

namespace resonance {

struct RoomConfig {
    int nx = 32;
    int ny = 24;
    int nz = 20;
    double cell_size = 0.06;       // metres
    double wave_speed = 343.0;     // m/s
    double t60 = 1.8;              // air absorption target (seconds)
    double wall_reflection = 0.9;  // 0..1 pressure reflection
    double hf_absorption = 0.35;   // 0 = rigid walls, ->1 heavy HF loss
    double sample_rate = 48000.0;
    int decimation = 2;            // room updates every N audio frames
};

struct RoomDiagnostics {
    int nx = 0;
    int ny = 0;
    int nz = 0;
    double h = 0.0;
    double dt = 0.0;
    double courant = 0.0;
    double sigma0 = 0.0;
    int decimation = 1;
    bool stable = false;
    bool decimation_clamped = false;
};

class Room3D {
public:
    Room3D() = default;

    void configure(const RoomConfig& cfg);
    void reset() noexcept;

    // Volume-velocity style excitation.  Normalised coordinates in [0, 1].
    // Multiple calls within one room period are accumulated.
    void add_source(double x, double y, double z, float value) noexcept;

    // Advances one audio frame; internally decimated by cfg.decimation.
    void step() noexcept;

    void set_listener(double x, double y, double z) noexcept;
    float microphone() const noexcept { return mic_; }
    float microphone_at(double x, double y, double z) const noexcept {
        return sample_at(x, y, z);
    }

    double energy() const noexcept;
    double max_pressure() const noexcept;

    const RoomConfig& config() const noexcept { return cfg_; }
    const RoomDiagnostics& diagnostics() const noexcept { return diag_; }
    bool configured() const noexcept { return nz_ > 0; }

private:
    void substep() noexcept;
    void update_ghosts() noexcept;
    float sample_at(double x, double y, double z) const noexcept;

    RoomConfig cfg_{};
    RoomDiagnostics diag_{};

    int nx_ = 0;
    int ny_ = 0;
    int nz_ = 0;
    double h_ = 0.06;
    double dt_ = 2.0 / 48000.0;
    double sigma0_ = 0.0;
    double c2_ = 0.0;
    float reflection_ = 0.9f;
    float alpha_ = 0.65f;
    RoomUpdateCoefficients coeffs_{};

    SimdGrid3D p_prev_{};
    SimdGrid3D p_cur_{};
    SimdGrid3D p_next_{};
    SimdGrid3D lap_{};

    // One-pole state for each of the six wall faces.
    std::vector<float> face_lp_[6];

    int countdown_ = 1;
    int src_i_ = 0;
    int src_j_ = 0;
    int src_k_ = 0;
    float pending_source_ = 0.0f;
    float mic_ = 0.0f;
    double listener_x_ = 0.5;
    double listener_y_ = 0.55;
    double listener_z_ = 0.65;
};

}  // namespace resonance
