// SPDX-License-Identifier: MIT
// Long-run energy/Lyapunov stability and analytic CFL verification.
#include <algorithm>
#include <cmath>
#include <cstdio>

#include "physics/cfl.hpp"
#include "physics/plate_2d.hpp"
#include "physics/room_3d.hpp"
#include "physics/string_nl.hpp"

namespace {

int failures = 0;

void require(bool condition, const char* message) {
    if (!condition) {
        std::printf("[cfl] FAIL: %s\n", message);
        ++failures;
    }
}

// Checks the von-Neumann amplification polynomial at the worst-case
// eigenvalues lambda_L = -8/h^2 and lambda_B = 64/h^4.
void check_polynomial(double c, double kappa, double s0, double s1, double dt,
                      double h, const char* label) {
    const double inv_h2 = 1.0 / (h * h);
    const double inv_h4 = inv_h2 * inv_h2;
    const double a = 2.0 - dt * dt * (8.0 * c * c * inv_h2 + 64.0 * kappa * kappa * inv_h4) -
                     2.0 * s0 * dt - 16.0 * s1 * dt * inv_h2;
    const double b = 1.0 - 2.0 * s0 * dt - 16.0 * s1 * dt * inv_h2;
    const double limit = 1.0 + b;
    std::printf("[cfl] %-12s a=% .6f b=% .6f |a|-(1+b)=% .3e\n", label, a, b,
                std::abs(a) - limit);
    require(std::abs(a) <= limit + 1.0e-9, "amplification exceeds unit circle");
    require(b <= 1.0 + 1.0e-12, "b > 1");
    require(b >= -1.0 - 1.0e-12, "b < -1");
}

double amp(double c, double kappa, double s0, double s1, double dt) {
    return resonance::cfl::min_spacing_plate(c, kappa, s0, s1, dt);
}

}  // namespace

int main() {
    using namespace resonance;

    std::printf("[cfl] analytic bound checks\n");
    {
        struct Case {
            double c, kappa, s0, s1;
            const char* name;
        };
        const Case cases[] = {
            {100.0, 0.0, 0.5, 0.0, "membrane"},
            {150.0, 0.5, 1.0, 2.0e-3, "plate"},
            {80.0, 1.5, 2.0, 1.0e-2, "gong"},
        };
        const double dt = 1.0 / 48000.0;
        for (const Case& c : cases) {
            const double h = amp(c.c, c.kappa, c.s0, c.s1, dt) * 1.001;
            check_polynomial(c.c, c.kappa, c.s0, c.s1, dt, h, c.name);
        }
    }

    std::printf("[cfl] 1,000,000-sample plate Lyapunov run\n");
    {
        PlateConfig cfg;
        cfg.nx = 21;
        cfg.ny = 21;
        cfg.length_x = 0.25;
        cfg.length_y = 0.25;
        cfg.wave_speed = 140.0;
        cfg.stiffness = 0.8;
        cfg.t60 = 1.5;
        cfg.hf_damping = 2.0e-3;
        cfg.boundary = BoundaryCondition::FreeEdge;
        cfg.sample_rate = 48000.0;

        Plate2D plate;
        plate.configure(cfg);
        std::printf("[cfl] plate %dx%d h=%.5f m h_min=%.5f m CFL=%.3f\n",
                    plate.diagnostics().nx, plate.diagnostics().ny, plate.diagnostics().h,
                    plate.diagnostics().h_min, plate.diagnostics().courant);
        require(plate.diagnostics().stable, "plate configure reports unstable");

        plate.strike(0.37, 0.42, 6000.0, 1.5);
        double energy_peak = 0.0;
        double energy_final = 0.0;
        double max_amp = 0.0;
        bool finite = true;
        constexpr int kSamples = 1000000;
        for (int n = 0; n < kSamples; ++n) {
            plate.step();
            if ((n % 5000) == 0) {
                const double e = plate.energy();
                const double m = plate.max_amplitude();
                if (!std::isfinite(e) || !std::isfinite(m)) finite = false;
                energy_peak = std::max(energy_peak, e);
                max_amp = std::max(max_amp, m);
                energy_final = e;
            }
        }
        std::printf("[cfl] plate energy peak=%.3e final=%.3e max|u|=%.3e\n",
                    energy_peak, energy_final, max_amp);
        require(finite, "plate produced NaN/Inf");
        require(max_amp < 10.0, "plate amplitude exploded");
        require(energy_final < energy_peak * 1.0e-2, "plate energy did not decay");
    }

    std::printf("[cfl] 1,000,000-sample nonlinear string run\n");
    {
        StringConfig cfg;
        cfg.nodes = 129;
        cfg.length = 0.65;
        cfg.fundamental = 110.0;
        cfg.stiffness = 0.35;
        cfg.t60 = 2.0;
        cfg.nonlinearity = 3000.0;
        cfg.sample_rate = 48000.0;

        StringNL string;
        string.configure(cfg);
        std::printf("[cfl] string %d nodes h=%.5f m CFL=%.3f (max f0 %.1f Hz)\n",
                    string.diagnostics().nodes, string.diagnostics().h,
                    string.diagnostics().courant, string.max_fundamental());
        string.pluck(0.2, 0.004);

        double energy_peak = 0.0;
        double energy_final = 0.0;
        double max_amp = 0.0;
        bool finite = true;
        constexpr int kSamples = 1000000;
        for (int n = 0; n < kSamples; ++n) {
            string.step();
            if ((n % 5000) == 0) {
                const double e = string.energy();
                const double m = string.max_amplitude();
                if (!std::isfinite(e) || !std::isfinite(m)) finite = false;
                energy_peak = std::max(energy_peak, e);
                max_amp = std::max(max_amp, m);
                energy_final = e;
            }
        }
        std::printf("[cfl] string energy peak=%.3e final=%.3e max|u|=%.3e\n",
                    energy_peak, energy_final, max_amp);
        require(finite, "string produced NaN/Inf");
        require(max_amp < 1.0, "string amplitude exploded");
        require(energy_final < energy_peak, "string energy did not decay");
    }

    std::printf("[cfl] 200,000-frame 3D room run\n");
    {
        RoomConfig cfg;
        cfg.nx = 16;
        cfg.ny = 14;
        cfg.nz = 12;
        cfg.cell_size = 0.08;
        cfg.wave_speed = 343.0;
        cfg.t60 = 1.5;
        cfg.wall_reflection = 0.9;
        cfg.hf_absorption = 0.4;
        cfg.sample_rate = 48000.0;
        cfg.decimation = 2;

        Room3D room;
        room.configure(cfg);
        std::printf("[cfl] room %dx%dx%d h=%.3f CFL=%.3f decim=%d\n",
                    room.diagnostics().nx, room.diagnostics().ny,
                    room.diagnostics().nz, room.diagnostics().h,
                    room.diagnostics().courant, room.diagnostics().decimation);

        double energy_peak = 0.0;
        double energy_final = 0.0;
        bool finite = true;
        constexpr int kFrames = 200000;
        for (int n = 0; n < kFrames; ++n) {
            if (n < 400) {
                const double t = static_cast<double>(n) / 48000.0;
                room.add_source(0.5, 0.5, 0.3,
                                static_cast<float>(0.05 * std::sin(2.0 * 3.14159265 * 220.0 * t)));
            }
            room.step();
            if ((n % 5000) == 0) {
                const double e = room.energy();
                if (!std::isfinite(e)) finite = false;
                energy_peak = std::max(energy_peak, e);
                energy_final = e;
            }
        }
        std::printf("[cfl] room energy peak=%.3e final=%.3e max|p|=%.3e\n",
                    energy_peak, energy_final, room.max_pressure());
        require(finite, "room produced NaN/Inf");
        require(room.max_pressure() < 1.0e6, "room pressure exploded");
        require(energy_final < energy_peak, "room energy did not decay");
    }

    if (failures == 0) {
        std::printf("[cfl] OK - all long-run stability checks passed\n");
    }
    return failures == 0 ? 0 : 1;
}
