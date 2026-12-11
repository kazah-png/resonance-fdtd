// SPDX-License-Identifier: MIT
// RESONANCE-FDTD - nonlinear Kirchhoff-Carrier stiff string.
#pragma once

#include <cstdint>
#include <vector>

namespace resonance {

struct StringConfig {
    int nodes = 129;
    double length = 0.65;       // metres
    double fundamental = 110.0; // Hz
    double stiffness = 0.35;    // kappa [m^2/s]
    double t60 = 2.2;           // seconds
    double nonlinearity = 2500.0;  // beta: tension modulation
    double sample_rate = 48000.0;
};

struct StringDiagnostics {
    int nodes = 0;
    double length = 0.0;
    double h = 0.0;
    double dt = 0.0;
    double c0 = 0.0;
    double fundamental = 0.0;
    double h_min = 0.0;
    double courant = 0.0;
    bool stable = false;
    bool coarsened = false;
};

class StringNL {
public:
    StringNL() = default;

    void configure(const StringConfig& cfg);
    void reset() noexcept;

    // Initial triangular displacement (classic pluck), amplitude in metres.
    void pluck(double position, double amplitude) noexcept;
    // Initial velocity impulse (mallet / hammer), velocity in m/s.
    void strike(double position, double velocity) noexcept;
    // Stick-slip bowing for duration_ms at a given bow speed [m/s].
    void bow(double position, double speed, double force, double duration_ms) noexcept;
    void set_fundamental(double frequency) noexcept;

    // Per-voice damper: 1 = free ringing, < 1 = velocity loss per step
    // (used for note-off / muting).  Values are clamped to [0.9, 1].
    void set_damper(float coefficient) noexcept;

    void step() noexcept;

    float pickup(double position) const noexcept;        // displacement [m]
    float velocity_at(double position) const noexcept;   // velocity [m/s]
    float bridge_velocity() const noexcept;

    double energy() const noexcept;
    double max_amplitude() const noexcept;
    double tension_gain() const noexcept { return tension_gain_; }
    double max_fundamental() const noexcept { return max_f0_; }

    const StringConfig& config() const noexcept { return cfg_; }
    const StringDiagnostics& diagnostics() const noexcept { return diag_; }

private:
    float interpolate(const std::vector<float>& a, double position) const noexcept;
    float interp_difference(const std::vector<float>& a, const std::vector<float>& b,
                            double position) const noexcept;

    struct Bow {
        bool active = false;
        int node = 0;
        float speed = 0.2f;
        float force = 4.0f;
        int remaining = 0;
        int total = 0;
    };

    StringConfig cfg_{};
    StringDiagnostics diag_{};

    int n_ = 0;
    double dt_ = 1.0 / 48000.0;
    double h_ = 0.0;
    double c0_ = 0.0;
    double c0_sq_ = 0.0;
    double kappa_sq_ = 0.0;
    double sigma0_ = 0.0;
    double beta_ = 0.0;
    double max_f0_ = 0.0;
    double tension_gain_ = 1.0;
    float damper_ = 1.0f;

    std::vector<float> u_prev_;
    std::vector<float> u_cur_;
    std::vector<float> u_next_;
    Bow bow_{};
};

}  // namespace resonance
