// SPDX-License-Identifier: MIT
// FFT verification of 2D membrane eigenfrequencies against
// f_mn = (c/2) sqrt((m/Lx)^2 + (n/Ly)^2).
//
// A point microphone mixes all modes (and degenerate pairs beat), which biases
// naive peak picking.  Instead the field is projected onto the analytical mode
// shape sin(m pi x) sin(n pi y); the resulting modal coordinate is a clean
// decaying sinusoid whose FFT peak is compared with the closed form.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "dsp/fft.hpp"
#include "physics/plate_2d.hpp"

namespace {

constexpr double kPiD = 3.14159265358979323846;
constexpr double kSr = 48000.0;
constexpr int kFft = 16384;

int failures = 0;

struct Mode {
    int m = 1;
    int n = 1;
    double frequency = 0.0;
};

double measure_frequency(const std::vector<float>& mag, double target) {
    const int lo = std::max(1, static_cast<int>((target - 5.0) * kFft / kSr));
    const int hi = std::min(kFft / 2 - 2, static_cast<int>((target + 5.0) * kFft / kSr));
    int best = lo;
    for (int i = lo; i <= hi; ++i) {
        if (mag[static_cast<std::size_t>(i)] > mag[static_cast<std::size_t>(best)]) best = i;
    }
    const double ym = std::log(mag[static_cast<std::size_t>(best)] + 1.0e-15);
    const double y0 = std::log(mag[static_cast<std::size_t>(best - 1)] + 1.0e-15);
    const double y1 = std::log(mag[static_cast<std::size_t>(best + 1)] + 1.0e-15);
    const double denom = y0 - 2.0 * ym + y1;
    double delta = 0.0;
    if (std::abs(denom) > 1.0e-12) delta = 0.5 * (y0 - y1) / denom;
    delta = std::clamp(delta, -0.5, 0.5);
    return (static_cast<double>(best) + delta) * kSr / static_cast<double>(kFft);
}

double spectrum_peak(const std::vector<float>& signal, double target) {
    std::vector<float> re(signal);
    std::vector<float> im(static_cast<std::size_t>(kFft), 0.0f);
    resonance::hann_window(re.data(), re.size());
    resonance::Fft fft(static_cast<std::size_t>(kFft));
    fft.forward(re.data(), im.data());
    std::vector<float> mag(static_cast<std::size_t>(kFft / 2), 0.0f);
    for (int i = 0; i < kFft / 2; ++i) {
        mag[static_cast<std::size_t>(i)] =
            std::sqrt(re[static_cast<std::size_t>(i)] * re[static_cast<std::size_t>(i)] +
                      im[static_cast<std::size_t>(i)] * im[static_cast<std::size_t>(i)]);
    }
    return measure_frequency(mag, target);
}

}  // namespace

int main() {
    using namespace resonance;

    PlateConfig cfg;
    cfg.nx = 65;
    cfg.ny = 65;
    cfg.length_x = 1.0;
    cfg.length_y = 1.0;
    cfg.wave_speed = 200.0;
    cfg.stiffness = 0.0;
    cfg.t60 = 400.0;  // light damping: narrow, well-resolved peaks
    cfg.hf_damping = 0.0;
    cfg.boundary = BoundaryCondition::SimplySupported;
    cfg.sample_rate = kSr;

    Plate2D plate;
    plate.configure(cfg);
    const auto& diag = plate.diagnostics();
    const int nodes_x = diag.nx;
    const int nodes_y = diag.ny;
    std::printf("[modal] %dx%d simply-supported membrane, h=%.6f m, L=%.6f m, CFL=%.3f\n",
                nodes_x, nodes_y, diag.h, diag.length_x, diag.courant);

    // Analytical modes below 450 Hz (one representative per degenerate pair).
    std::vector<Mode> modes;
    for (int m = 1; m <= 4; ++m) {
        for (int n = 1; n <= 4; ++n) {
            const double f = 0.5 * cfg.wave_speed *
                             std::sqrt(std::pow(m / cfg.length_x, 2.0) +
                                       std::pow(n / cfg.length_y, 2.0));
            if (f < 450.0) {
                bool duplicate = false;
                for (const Mode& existing : modes) {
                    if (std::abs(existing.frequency - f) < 0.5) duplicate = true;
                }
                if (!duplicate) modes.push_back({m, n, f});
            }
        }
    }
    std::sort(modes.begin(), modes.end(),
              [](const Mode& a, const Mode& b) { return a.frequency < b.frequency; });

    std::vector<std::vector<float>> wx(modes.size());
    std::vector<std::vector<float>> wy(modes.size());
    std::vector<double> norm(modes.size(), 1.0);
    std::vector<std::vector<float>> coords(
        modes.size(), std::vector<float>(static_cast<std::size_t>(kFft), 0.0f));
    for (std::size_t k = 0; k < modes.size(); ++k) {
        wx[k].resize(static_cast<std::size_t>(nodes_x));
        wy[k].resize(static_cast<std::size_t>(nodes_y));
        double sx = 0.0;
        double sy = 0.0;
        for (int i = 0; i < nodes_x; ++i) {
            wx[k][static_cast<std::size_t>(i)] =
                static_cast<float>(std::sin(kPiD * modes[k].m * i / (nodes_x - 1)));
            sx += static_cast<double>(wx[k][static_cast<std::size_t>(i)]) *
                  wx[k][static_cast<std::size_t>(i)];
        }
        for (int j = 0; j < nodes_y; ++j) {
            wy[k][static_cast<std::size_t>(j)] =
                static_cast<float>(std::sin(kPiD * modes[k].n * j / (nodes_y - 1)));
            sy += static_cast<double>(wy[k][static_cast<std::size_t>(j)]) *
                  wy[k][static_cast<std::size_t>(j)];
        }
        norm[k] = sx * sy;
    }

    // Broadband strike, then project the evolving field onto each mode shape.
    plate.strike(0.31, 0.42, 4000.0, 1.5);
    for (int s = 0; s < kFft; ++s) {
        plate.step();
        for (std::size_t k = 0; k < modes.size(); ++k) {
            double acc = 0.0;
            for (int j = 0; j < nodes_y; ++j) {
                const double wj = wy[k][static_cast<std::size_t>(j)];
                for (int i = 0; i < nodes_x; ++i) {
                    acc += static_cast<double>(plate.node(i, j)) *
                           wx[k][static_cast<std::size_t>(i)] * wj;
                }
            }
            coords[k][static_cast<std::size_t>(s)] = static_cast<float>(acc / norm[k]);
        }
    }

    std::printf("[modal] %-10s %-12s %-12s %-10s\n", "mode", "analytic", "measured",
                "error %");
    for (std::size_t k = 0; k < modes.size(); ++k) {
        const double measured = spectrum_peak(coords[k], modes[k].frequency);
        const double error =
            100.0 * std::abs(measured - modes[k].frequency) / modes[k].frequency;
        std::printf("[modal] (%d,%d) %-8.2f %-12.4f %-12.4f\n", modes[k].m,
                    modes[k].n, modes[k].frequency, measured, error);
        if (error > 0.5) {
            std::printf("[modal] FAIL: mode (%d,%d) outside 0.5%% tolerance\n", modes[k].m,
                        modes[k].n);
            ++failures;
        }
    }

    // Pure eigenmode check: a single modal coordinate, no strike transient.
    {
        plate.reset();
        plate.set_modal_state(1, 1, 1.0e-3);
        std::vector<float> q(static_cast<std::size_t>(kFft), 0.0f);
        for (int s = 0; s < kFft; ++s) {
            plate.step();
            double acc = 0.0;
            for (int j = 0; j < nodes_y; ++j) {
                const double wj = wy[0][static_cast<std::size_t>(j)];
                for (int i = 0; i < nodes_x; ++i) {
                    acc += static_cast<double>(plate.node(i, j)) *
                           wx[0][static_cast<std::size_t>(i)] * wj;
                }
            }
            q[static_cast<std::size_t>(s)] = static_cast<float>(acc / norm[0]);
        }
        const double measured = spectrum_peak(q, 141.421356);
        const double error = 100.0 * std::abs(measured - 141.421356) / 141.421356;
        std::printf("[modal] pure (1,1)    141.4214     %.4f     %.4f\n", measured, error);
        if (error > 0.5) {
            std::printf("[modal] FAIL: pure (1,1) mode outside tolerance\n");
            ++failures;
        }
    }

    if (failures == 0) {
        std::printf("[modal] OK - %zu modes within 0.5%% of the analytical values\n",
                    modes.size());
    }
    return failures == 0 ? 0 : 1;
}
