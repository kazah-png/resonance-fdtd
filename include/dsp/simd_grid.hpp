// SPDX-License-Identifier: MIT
// RESONANCE-FDTD - 32-byte aligned 2D/3D grids and vectorised stencil kernels.
#pragma once

#include <cstddef>
#include <memory>
#include <stdexcept>

namespace resonance {

constexpr std::size_t kSimdAlignment = 32;

struct AlignedDeleter {
    void operator()(float* p) const noexcept;
};
using AlignedFloatBuffer = std::unique_ptr<float[], AlignedDeleter>;

AlignedFloatBuffer make_aligned_buffer(std::size_t count);

// Non-owning description of a padded 2D grid.
struct Grid2DView {
    int nx = 0;
    int ny = 0;
    int pad = 0;
    int stride = 0;

    // Returns the first logical column (i = 0) of row j.  With pad >= 1 the
    // pointer arithmetic row[-1] / row[nx] addresses the ghost columns.
    float* row(float* base, int j) const noexcept {
        return base + static_cast<std::size_t>(j + pad) * static_cast<std::size_t>(stride) +
               static_cast<std::size_t>(pad);
    }
    const float* row(const float* base, int j) const noexcept {
        return base + static_cast<std::size_t>(j + pad) * static_cast<std::size_t>(stride) +
               static_cast<std::size_t>(pad);
    }
};

// Non-owning description of a padded 3D grid (x fastest, then y, then z).
struct Grid3DView {
    int nx = 0;
    int ny = 0;
    int nz = 0;
    int pad = 0;
    int sx = 0;
    int sy = 0;
    int sz = 0;

    std::size_t offset(int i, int j, int k) const noexcept {
        return static_cast<std::size_t>(k + pad) * static_cast<std::size_t>(sz) +
               static_cast<std::size_t>(j + pad) * static_cast<std::size_t>(sy) +
               static_cast<std::size_t>(i + pad);
    }
};

struct PlateUpdateCoefficients {
    float u = 0.0f;    // coefficient for u^n
    float up = 0.0f;   // coefficient for u^{n-1}
    float lap = 0.0f;  // coefficient for the Laplacian
    float bih = 0.0f;  // coefficient for the biharmonic
    float s1 = 0.0f;   // coefficient for (L u^n - L u^{n-1})
};

struct RoomUpdateCoefficients {
    float u = 0.0f;
    float up = 0.0f;
    float lap = 0.0f;
};

class SimdGrid2D {
public:
    SimdGrid2D() = default;
    SimdGrid2D(int nx, int ny, int pad = 2) { resize(nx, ny, pad); }

    void resize(int nx, int ny, int pad = 2);
    void clear() noexcept;
    void fill(float value) noexcept;

    int nx() const noexcept { return nx_; }
    int ny() const noexcept { return ny_; }
    int pad() const noexcept { return pad_; }
    int stride() const noexcept { return stride_; }
    std::size_t elements() const noexcept { return elements_; }

    float* data() noexcept { return data_.get(); }
    const float* data() const noexcept { return data_.get(); }

    float* row(int j) noexcept { return data_.get() + (j + pad_) * stride_ + pad_; }
    const float* row(int j) const noexcept {
        return data_.get() + (j + pad_) * stride_ + pad_;
    }

    float& at(int i, int j) noexcept { return row(j)[i]; }
    float at(int i, int j) const noexcept { return row(j)[i]; }

    Grid2DView view() const noexcept { return {nx_, ny_, pad_, stride_}; }

private:
    int nx_ = 0;
    int ny_ = 0;
    int pad_ = 2;
    int stride_ = 0;
    std::size_t elements_ = 0;
    AlignedFloatBuffer data_{};
};

class SimdGrid3D {
public:
    SimdGrid3D() = default;
    SimdGrid3D(int nx, int ny, int nz, int pad = 1) { resize(nx, ny, nz, pad); }

    void resize(int nx, int ny, int nz, int pad = 1);
    void clear() noexcept;
    void fill(float value) noexcept;

    int nx() const noexcept { return nx_; }
    int ny() const noexcept { return ny_; }
    int nz() const noexcept { return nz_; }
    int pad() const noexcept { return pad_; }
    std::size_t elements() const noexcept { return elements_; }

    float* data() noexcept { return data_.get(); }
    const float* data() const noexcept { return data_.get(); }

    std::size_t offset(int i, int j, int k) const noexcept {
        return static_cast<std::size_t>(k + pad_) * sz_ +
               static_cast<std::size_t>(j + pad_) * sy_ +
               static_cast<std::size_t>(i + pad_);
    }

    float& at(int i, int j, int k) noexcept { return data_[offset(i, j, k)]; }
    float at(int i, int j, int k) const noexcept { return data_[offset(i, j, k)]; }

    Grid3DView view() const noexcept { return {nx_, ny_, nz_, pad_, sx_, sy_, sz_}; }

private:
    int nx_ = 0;
    int ny_ = 0;
    int nz_ = 0;
    int pad_ = 1;
    int sx_ = 0;
    int sy_ = 0;
    int sz_ = 0;
    std::size_t elements_ = 0;
    AlignedFloatBuffer data_{};
};

// ---------------------------------------------------------------------------
// Stencil kernels.  dst and src may alias for the Laplacian? No: callers pass
// separate buffers.  Rows j in [y0, y1) and columns i in [0, nx) are written.
// pad must be >= 1 for the Laplacian and >= 2 for the biharmonic.
// ---------------------------------------------------------------------------
void laplacian2d_scalar(float* dst, const float* src, const Grid2DView& view,
                        float inv_h2, int y0, int y1);
void biharmonic2d_scalar(float* dst, const float* src, const Grid2DView& view,
                         float inv_h4, int y0, int y1);
void plate_combine_scalar(float* un, const float* u, const float* up,
                          const float* lap, const float* lap_prev,
                          const float* bih, const Grid2DView& view,
                          const PlateUpdateCoefficients& c, int y0, int y1);

// Fused plate substep: computes the Laplacian, the optional biharmonic, the
// leapfrog combine and the external force in a single pass.  Writes the new
// state and the current Laplacian (for the next sigma1 term).
void plate_step2d_scalar(float* un, float* lap, const float* u, const float* up,
                         const float* lap_prev, const float* force,
                         const Grid2DView& view, const PlateUpdateCoefficients& c,
                         float inv_h2, float inv_h4, float dt2, bool biharmonic,
                         int y0, int y1);

void laplacian3d_scalar(float* dst, const float* src, const Grid3DView& view,
                        float inv_h2, int z0, int z1);
void room_combine_scalar(float* pn, const float* p, const float* pp,
                         const float* lap, const Grid3DView& view,
                         const RoomUpdateCoefficients& c, int z0, int z1);

void laplacian2d_simd(float* dst, const float* src, const Grid2DView& view,
                      float inv_h2, int y0, int y1);
void biharmonic2d_simd(float* dst, const float* src, const Grid2DView& view,
                       float inv_h4, int y0, int y1);
void plate_combine_simd(float* un, const float* u, const float* up,
                        const float* lap, const float* lap_prev,
                        const float* bih, const Grid2DView& view,
                        const PlateUpdateCoefficients& c, int y0, int y1);
void plate_step2d_simd(float* un, float* lap, const float* u, const float* up,
                       const float* lap_prev, const float* force,
                       const Grid2DView& view, const PlateUpdateCoefficients& c,
                       float inv_h2, float inv_h4, float dt2, bool biharmonic,
                       int y0, int y1);
void laplacian3d_simd(float* dst, const float* src, const Grid3DView& view,
                      float inv_h2, int z0, int z1);
void room_combine_simd(float* pn, const float* p, const float* pp,
                       const float* lap, const Grid3DView& view,
                       const RoomUpdateCoefficients& c, int z0, int z1);

bool simd_available() noexcept;
const char* simd_backend() noexcept;

// Inline dispatch used by the solvers.
inline void laplacian2d(float* dst, const float* src, const Grid2DView& view,
                        float inv_h2, int y0, int y1) {
    laplacian2d_simd(dst, src, view, inv_h2, y0, y1);
}
inline void biharmonic2d(float* dst, const float* src, const Grid2DView& view,
                         float inv_h4, int y0, int y1) {
    biharmonic2d_simd(dst, src, view, inv_h4, y0, y1);
}
inline void plate_combine(float* un, const float* u, const float* up,
                          const float* lap, const float* lap_prev,
                          const float* bih, const Grid2DView& view,
                          const PlateUpdateCoefficients& c, int y0, int y1) {
    plate_combine_simd(un, u, up, lap, lap_prev, bih, view, c, y0, y1);
}
inline void plate_step2d(float* un, float* lap, const float* u, const float* up,
                         const float* lap_prev, const float* force,
                         const Grid2DView& view, const PlateUpdateCoefficients& c,
                         float inv_h2, float inv_h4, float dt2, bool biharmonic,
                         int y0, int y1) {
    plate_step2d_simd(un, lap, u, up, lap_prev, force, view, c, inv_h2, inv_h4,
                      dt2, biharmonic, y0, y1);
}
inline void laplacian3d(float* dst, const float* src, const Grid3DView& view,
                        float inv_h2, int z0, int z1) {
    laplacian3d_simd(dst, src, view, inv_h2, z0, z1);
}
inline void room_combine(float* pn, const float* p, const float* pp,
                         const float* lap, const Grid3DView& view,
                         const RoomUpdateCoefficients& c, int z0, int z1) {
    room_combine_simd(pn, p, pp, lap, view, c, z0, z1);
}

}  // namespace resonance
