// SPDX-License-Identifier: MIT
// Dumps plate fields for the README visualisations.
//
//   dump_plate_frames <output-dir>
//
// Produces:
//   gong_frames.bin  int32 nx, ny, count; float[count][nx*ny] row-major
//   gong_stills.bin  int32 nx, ny, count; float times[count]; fields
//   modes.bin        int32 nx, ny, nmodes; per mode: int32 m,n; fdtd; analytic
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "io/audio_engine.hpp"
#include "physics/plate_2d.hpp"

namespace {

void put_u32(std::ofstream& out, std::uint32_t value) {
    out.write(reinterpret_cast<const char*>(&value), sizeof(value));
}

void put_f32(std::ofstream& out, float value) {
    out.write(reinterpret_cast<const char*>(&value), sizeof(value));
}

std::vector<float> snapshot(const resonance::Plate2D& plate) {
    const int nx = plate.diagnostics().nx;
    const int ny = plate.diagnostics().ny;
    std::vector<float> field(static_cast<std::size_t>(nx) * ny);
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            field[static_cast<std::size_t>(j) * nx + i] = plate.node(i, j);
        }
    }
    return field;
}

void write_frames(const std::filesystem::path& path,
                  const std::vector<std::vector<float>>& frames, int nx, int ny) {
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    put_u32(out, static_cast<std::uint32_t>(nx));
    put_u32(out, static_cast<std::uint32_t>(ny));
    put_u32(out, static_cast<std::uint32_t>(frames.size()));
    for (const auto& frame : frames) {
        out.write(reinterpret_cast<const char*>(frame.data()),
                  static_cast<std::streamsize>(frame.size() * sizeof(float)));
    }
    std::printf("wrote %s (%zu frames of %dx%d)\n", path.string().c_str(),
                frames.size(), nx, ny);
}

}  // namespace

int main(int argc, char** argv) {
    using namespace resonance;
    const std::filesystem::path out_dir =
        argc > 1 ? std::filesystem::path(argv[1]) : std::filesystem::path("build/visuals");
    std::filesystem::create_directories(out_dir);

    const EngineConfig cfg = default_engine_config();

    // --- animated gong field: 72 frames, 160 samples apart (~0.24 s) --------
    {
        Plate2D plate;
        plate.configure(cfg.gong);
        plate.strike(0.38, 0.42, 3200.0, 1.5);
        const int nx = plate.diagnostics().nx;
        const int ny = plate.diagnostics().ny;
        std::vector<std::vector<float>> frames;
        constexpr int kFrames = 72;
        constexpr int kStep = 320;
        for (int f = 0; f < kFrames; ++f) {
            for (int s = 0; s < kStep; ++s) plate.step();
            frames.push_back(snapshot(plate));
        }
        write_frames(out_dir / "gong_frames.bin", frames, nx, ny);
    }

    // --- six stills at 4, 12, 30, 80, 200 and 500 ms ----------------------
    {
        Plate2D plate;
        plate.configure(cfg.gong);
        plate.strike(0.38, 0.42, 3200.0, 1.5);
        const int nx = plate.diagnostics().nx;
        const int ny = plate.diagnostics().ny;
        const int times_ms[] = {4, 12, 30, 80, 200, 500};
        std::vector<std::vector<float>> frames;
        int elapsed = 0;
        for (int t : times_ms) {
            const int target = t * 48;
            while (elapsed < target) {
                plate.step();
                ++elapsed;
            }
            frames.push_back(snapshot(plate));
        }
        std::ofstream out(out_dir / "gong_stills.bin", std::ios::binary | std::ios::trunc);
        put_u32(out, static_cast<std::uint32_t>(nx));
        put_u32(out, static_cast<std::uint32_t>(ny));
        put_u32(out, static_cast<std::uint32_t>(frames.size()));
        for (int t : times_ms) put_f32(out, static_cast<float>(t));
        for (const auto& frame : frames) {
            out.write(reinterpret_cast<const char*>(frame.data()),
                      static_cast<std::streamsize>(frame.size() * sizeof(float)));
        }
        std::printf("wrote %s\n", (out_dir / "gong_stills.bin").string().c_str());
    }

    // --- simply-supported modes: FDTD vs analytic sin(m pi x) sin(n pi y) --
    {
        PlateConfig mc;
        mc.nx = 65;
        mc.ny = 65;
        mc.length_x = 1.0;
        mc.length_y = 1.0;
        mc.wave_speed = 200.0;
        mc.stiffness = 0.0;
        mc.t60 = 400.0;
        mc.hf_damping = 0.0;
        mc.boundary = BoundaryCondition::SimplySupported;
        mc.sample_rate = 48000.0;

        Plate2D plate;
        plate.configure(mc);
        const int nx = plate.diagnostics().nx;
        const int ny = plate.diagnostics().ny;
        const int modes[4][2] = {{1, 1}, {1, 2}, {2, 2}, {3, 3}};

        std::ofstream out(out_dir / "modes.bin", std::ios::binary | std::ios::trunc);
        put_u32(out, static_cast<std::uint32_t>(nx));
        put_u32(out, static_cast<std::uint32_t>(ny));
        put_u32(out, 4);
        for (const auto& mode : modes) {
            const int m = mode[0];
            const int n = mode[1];
            put_u32(out, static_cast<std::uint32_t>(m));
            put_u32(out, static_cast<std::uint32_t>(n));

            plate.reset();
            plate.set_modal_state(m, n, 1.0);
            const auto fdtd = snapshot(plate);
            out.write(reinterpret_cast<const char*>(fdtd.data()),
                      static_cast<std::streamsize>(fdtd.size() * sizeof(float)));

            std::vector<float> analytic(static_cast<std::size_t>(nx) * ny);
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    const double x = static_cast<double>(i) / (nx - 1);
                    const double y = static_cast<double>(j) / (ny - 1);
                    analytic[static_cast<std::size_t>(j) * nx + i] =
                        static_cast<float>(std::sin(3.141592653589793 * m * x) *
                                           std::sin(3.141592653589793 * n * y));
                }
            }
            out.write(reinterpret_cast<const char*>(analytic.data()),
                      static_cast<std::streamsize>(analytic.size() * sizeof(float)));
        }
        std::printf("wrote %s\n", (out_dir / "modes.bin").string().c_str());
    }

    return 0;
}
