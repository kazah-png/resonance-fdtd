// SPDX-License-Identifier: MIT
// Alignment-aware storage and explicit AVX2 / NEON stencil kernels.
#include "dsp/simd_grid.hpp"

#include <algorithm>
#include <cstdlib>
#include <new>

#if defined(_WIN32)
#include <malloc.h>
#endif

#if defined(__AVX2__)
#include <immintrin.h>
#endif

#if defined(__ARM_NEON)
#include <arm_neon.h>
#endif

namespace resonance {
namespace {

std::size_t align_up(std::size_t value, std::size_t alignment) {
    return (value + alignment - 1) & ~(alignment - 1);
}

}  // namespace

void AlignedDeleter::operator()(float* p) const noexcept {
#if defined(_WIN32)
    _aligned_free(p);
#else
    std::free(p);
#endif
}

AlignedFloatBuffer make_aligned_buffer(std::size_t count) {
    if (count == 0) return AlignedFloatBuffer(nullptr);
#if defined(_WIN32)
    void* raw = _aligned_malloc(count * sizeof(float), kSimdAlignment);
#else
    const std::size_t bytes = align_up(count * sizeof(float), kSimdAlignment);
    void* raw = std::aligned_alloc(kSimdAlignment, bytes);
#endif
    if (raw == nullptr) throw std::bad_alloc();
    return AlignedFloatBuffer(static_cast<float*>(raw));
}

// ---------------------------------------------------------------------------
// Grid storage
// ---------------------------------------------------------------------------
void SimdGrid2D::resize(int nx, int ny, int pad) {
    if (nx < 3 || ny < 3) throw std::invalid_argument("SimdGrid2D: grid too small");
    if (pad < 0 || pad > 4) throw std::invalid_argument("SimdGrid2D: invalid pad");
    nx_ = nx;
    ny_ = ny;
    pad_ = pad;
    stride_ = static_cast<int>(align_up(static_cast<std::size_t>(nx + 2 * pad), 8));
    elements_ = static_cast<std::size_t>(stride_) * static_cast<std::size_t>(ny + 2 * pad);
    data_ = make_aligned_buffer(elements_);
    clear();
}

void SimdGrid2D::clear() noexcept {
    if (data_) std::fill_n(data_.get(), elements_, 0.0f);
}

void SimdGrid2D::fill(float value) noexcept {
    if (data_) std::fill_n(data_.get(), elements_, value);
}

void SimdGrid3D::resize(int nx, int ny, int nz, int pad) {
    if (nx < 3 || ny < 3 || nz < 3) {
        throw std::invalid_argument("SimdGrid3D: grid too small");
    }
    if (pad < 0 || pad > 4) throw std::invalid_argument("SimdGrid3D: invalid pad");
    nx_ = nx;
    ny_ = ny;
    nz_ = nz;
    pad_ = pad;
    sx_ = static_cast<int>(align_up(static_cast<std::size_t>(nx + 2 * pad), 8));
    sy_ = sx_;
    sz_ = sx_ * (ny + 2 * pad);
    elements_ = static_cast<std::size_t>(sz_) * static_cast<std::size_t>(nz + 2 * pad);
    data_ = make_aligned_buffer(elements_);
    clear();
}

void SimdGrid3D::clear() noexcept {
    if (data_) std::fill_n(data_.get(), elements_, 0.0f);
}

void SimdGrid3D::fill(float value) noexcept {
    if (data_) std::fill_n(data_.get(), elements_, value);
}

// ---------------------------------------------------------------------------
// Scalar reference kernels
// ---------------------------------------------------------------------------
void laplacian2d_scalar(float* dst, const float* src, const Grid2DView& view,
                        float inv_h2, int y0, int y1) {
    const int nx = view.nx;
    for (int j = y0; j < y1; ++j) {
        const float* s = view.row(src, j);
        const float* sn = view.row(src, j - 1);
        const float* sp = view.row(src, j + 1);
        float* d = view.row(dst, j);
        for (int i = 0; i < nx; ++i) {
            d[i] = (s[i - 1] + s[i + 1] + sn[i] + sp[i] - 4.0f * s[i]) * inv_h2;
        }
    }
}

void biharmonic2d_scalar(float* dst, const float* src, const Grid2DView& view,
                         float inv_h4, int y0, int y1) {
    const int nx = view.nx;
    for (int j = y0; j < y1; ++j) {
        const float* s = view.row(src, j);
        const float* sn = view.row(src, j - 1);
        const float* sp = view.row(src, j + 1);
        const float* sn2 = view.row(src, j - 2);
        const float* sp2 = view.row(src, j + 2);
        float* d = view.row(dst, j);
        for (int i = 0; i < nx; ++i) {
            const float axis = s[i - 1] + s[i + 1] + sn[i] + sp[i];
            const float diagonal = sn[i - 1] + sn[i + 1] + sp[i - 1] + sp[i + 1];
            const float axis2 = s[i - 2] + s[i + 2] + sn2[i] + sp2[i];
            d[i] = (20.0f * s[i] - 8.0f * axis + 2.0f * diagonal + axis2) * inv_h4;
        }
    }
}

void plate_combine_scalar(float* un, const float* u, const float* up,
                          const float* lap, const float* lap_prev,
                          const float* bih, const Grid2DView& view,
                          const PlateUpdateCoefficients& c, int y0, int y1) {
    const int nx = view.nx;
    for (int j = y0; j < y1; ++j) {
        const float* uu = view.row(u, j);
        const float* uu_prev = view.row(up, j);
        const float* ll = view.row(lap, j);
        const float* lp = view.row(lap_prev, j);
        const float* bb = view.row(bih, j);
        float* dst = view.row(un, j);
        for (int i = 0; i < nx; ++i) {
            dst[i] = c.u * uu[i] + c.up * uu_prev[i] + c.lap * ll[i] +
                     c.bih * bb[i] + c.s1 * (ll[i] - lp[i]);
        }
    }
}

void plate_step2d_scalar(float* un, float* lap, const float* u, const float* up,
                         const float* lap_prev, const float* force,
                         const Grid2DView& view, const PlateUpdateCoefficients& c,
                         float inv_h2, float inv_h4, float dt2, bool biharmonic,
                         int y0, int y1) {
    const int nx = view.nx;
    for (int j = y0; j < y1; ++j) {
        const float* s = view.row(u, j);
        const float* sn = view.row(u, j - 1);
        const float* sp = view.row(u, j + 1);
        const float* sn2 = view.row(u, j - 2);
        const float* sp2 = view.row(u, j + 2);
        const float* uu = view.row(up, j);
        const float* lp = view.row(lap_prev, j);
        const float* ff = view.row(force, j);
        float* dst = view.row(un, j);
        float* dl = view.row(lap, j);
        for (int i = 0; i < nx; ++i) {
            const float axis = s[i - 1] + s[i + 1] + sn[i] + sp[i];
            const float l = (axis - 4.0f * s[i]) * inv_h2;
            float b = 0.0f;
            if (biharmonic) {
                const float diagonal = sn[i - 1] + sn[i + 1] + sp[i - 1] + sp[i + 1];
                const float axis2 = s[i - 2] + s[i + 2] + sn2[i] + sp2[i];
                b = (20.0f * s[i] - 8.0f * axis + 2.0f * diagonal + axis2) * inv_h4;
            }
            float acc = c.u * s[i] + c.up * uu[i] + c.lap * l + c.bih * b +
                        c.s1 * (l - lp[i]) + dt2 * ff[i];
            dst[i] = acc;
            dl[i] = l;
        }
    }
}

void laplacian3d_scalar(float* dst, const float* src, const Grid3DView& view,
                        float inv_h2, int z0, int z1) {
    for (int k = z0; k < z1; ++k) {
        for (int j = 0; j < view.ny; ++j) {
            const std::size_t o = view.offset(0, j, k);
            const float* s = src + o;
            const float* sm = src + o - view.sx;
            const float* sp = src + o + view.sx;
            const float* sb = src + o - view.sz;
            const float* sf = src + o + view.sz;
            float* d = dst + o;
            for (int i = 0; i < view.nx; ++i) {
                d[i] = (s[i - 1] + s[i + 1] + sm[i] + sp[i] + sb[i] + sf[i] -
                        6.0f * s[i]) *
                       inv_h2;
            }
        }
    }
}

void room_combine_scalar(float* pn, const float* p, const float* pp,
                         const float* lap, const Grid3DView& view,
                         const RoomUpdateCoefficients& c, int z0, int z1) {
    for (int k = z0; k < z1; ++k) {
        for (int j = 0; j < view.ny; ++j) {
            const std::size_t o = view.offset(0, j, k);
            const float* s = p + o;
            const float* sp = pp + o;
            const float* sl = lap + o;
            float* d = pn + o;
            for (int i = 0; i < view.nx; ++i) {
                d[i] = c.u * s[i] + c.up * sp[i] + c.lap * sl[i];
            }
        }
    }
}

// ---------------------------------------------------------------------------
// AVX2 / FMA kernels
// ---------------------------------------------------------------------------
#if defined(__AVX2__)
namespace {

inline __m256 fma(__m256 a, __m256 b, __m256 c) {
#if defined(__FMA__)
    return _mm256_fmadd_ps(a, b, c);
#else
    return _mm256_add_ps(_mm256_mul_ps(a, b), c);
#endif
}

inline __m256 fnma(__m256 a, __m256 b, __m256 c) {
#if defined(__FMA__)
    return _mm256_fnmadd_ps(a, b, c);
#else
    return _mm256_sub_ps(c, _mm256_mul_ps(a, b));
#endif
}

void laplacian2d_avx2(float* dst, const float* src, const Grid2DView& view,
                      float inv_h2, int y0, int y1) {
    const __m256 four = _mm256_set1_ps(4.0f);
    const __m256 scale = _mm256_set1_ps(inv_h2);
    for (int j = y0; j < y1; ++j) {
        const float* s = view.row(src, j);
        const float* sn = view.row(src, j - 1);
        const float* sp = view.row(src, j + 1);
        float* d = view.row(dst, j);
        int i = 0;
        for (; i + 8 <= view.nx; i += 8) {
            const __m256 v = _mm256_loadu_ps(s + i);
            __m256 sum = _mm256_add_ps(_mm256_loadu_ps(s + i - 1),
                                       _mm256_loadu_ps(s + i + 1));
            sum = _mm256_add_ps(sum, _mm256_add_ps(_mm256_loadu_ps(sn + i),
                                                   _mm256_loadu_ps(sp + i)));
            sum = fnma(four, v, sum);
            _mm256_storeu_ps(d + i, _mm256_mul_ps(sum, scale));
        }
        for (; i < view.nx; ++i) {
            d[i] = (s[i - 1] + s[i + 1] + sn[i] + sp[i] - 4.0f * s[i]) * inv_h2;
        }
    }
}

void biharmonic2d_avx2(float* dst, const float* src, const Grid2DView& view,
                       float inv_h4, int y0, int y1) {
    const __m256 eight = _mm256_set1_ps(8.0f);
    const __m256 two = _mm256_set1_ps(2.0f);
    const __m256 twenty = _mm256_set1_ps(20.0f);
    const __m256 scale = _mm256_set1_ps(inv_h4);
    for (int j = y0; j < y1; ++j) {
        const float* s = view.row(src, j);
        const float* sn = view.row(src, j - 1);
        const float* sp = view.row(src, j + 1);
        const float* sn2 = view.row(src, j - 2);
        const float* sp2 = view.row(src, j + 2);
        float* d = view.row(dst, j);
        int i = 0;
        for (; i + 8 <= view.nx; i += 8) {
            const __m256 v = _mm256_loadu_ps(s + i);
            const __m256 axis = _mm256_add_ps(
                _mm256_add_ps(_mm256_loadu_ps(s + i - 1), _mm256_loadu_ps(s + i + 1)),
                _mm256_add_ps(_mm256_loadu_ps(sn + i), _mm256_loadu_ps(sp + i)));
            const __m256 diag = _mm256_add_ps(
                _mm256_add_ps(_mm256_loadu_ps(sn + i - 1), _mm256_loadu_ps(sn + i + 1)),
                _mm256_add_ps(_mm256_loadu_ps(sp + i - 1), _mm256_loadu_ps(sp + i + 1)));
            const __m256 axis2 = _mm256_add_ps(
                _mm256_add_ps(_mm256_loadu_ps(s + i - 2), _mm256_loadu_ps(s + i + 2)),
                _mm256_add_ps(_mm256_loadu_ps(sn2 + i), _mm256_loadu_ps(sp2 + i)));
            __m256 sum = _mm256_mul_ps(twenty, v);
            sum = fnma(eight, axis, sum);
            sum = fma(two, diag, sum);
            sum = _mm256_add_ps(sum, axis2);
            _mm256_storeu_ps(d + i, _mm256_mul_ps(sum, scale));
        }
        for (; i < view.nx; ++i) {
            const float axis = s[i - 1] + s[i + 1] + sn[i] + sp[i];
            const float diagonal = sn[i - 1] + sn[i + 1] + sp[i - 1] + sp[i + 1];
            const float axis2 = s[i - 2] + s[i + 2] + sn2[i] + sp2[i];
            d[i] = (20.0f * s[i] - 8.0f * axis + 2.0f * diagonal + axis2) * inv_h4;
        }
    }
}

void plate_combine_avx2(float* un, const float* u, const float* up,
                        const float* lap, const float* lap_prev, const float* bih,
                        const Grid2DView& view, const PlateUpdateCoefficients& c,
                        int y0, int y1) {
    const __m256 cu = _mm256_set1_ps(c.u);
    const __m256 cup = _mm256_set1_ps(c.up);
    const __m256 cl = _mm256_set1_ps(c.lap);
    const __m256 cb = _mm256_set1_ps(c.bih);
    const __m256 cs = _mm256_set1_ps(c.s1);
    for (int j = y0; j < y1; ++j) {
        const float* uu = view.row(u, j);
        const float* uup = view.row(up, j);
        const float* ll = view.row(lap, j);
        const float* lp = view.row(lap_prev, j);
        const float* bb = view.row(bih, j);
        float* d = view.row(un, j);
        int i = 0;
        for (; i + 8 <= view.nx; i += 8) {
            const __m256 v = _mm256_loadu_ps(uu + i);
            const __m256 vp = _mm256_loadu_ps(uup + i);
            const __m256 lv = _mm256_loadu_ps(ll + i);
            const __m256 lpv = _mm256_loadu_ps(lp + i);
            const __m256 bv = _mm256_loadu_ps(bb + i);
            __m256 acc = _mm256_mul_ps(cu, v);
            acc = fma(cup, vp, acc);
            acc = fma(cl, lv, acc);
            acc = fma(cb, bv, acc);
            acc = fma(cs, _mm256_sub_ps(lv, lpv), acc);
            _mm256_storeu_ps(d + i, acc);
        }
        for (; i < view.nx; ++i) {
            d[i] = c.u * uu[i] + c.up * uup[i] + c.lap * ll[i] + c.bih * bb[i] +
                   c.s1 * (ll[i] - lp[i]);
        }
    }
}

template <bool Biharmonic>
void plate_step2d_avx2_impl(float* un, float* lap, const float* u, const float* up,
                            const float* lap_prev, const float* force,
                            const Grid2DView& view, const PlateUpdateCoefficients& c,
                            float inv_h2, float inv_h4, float dt2, int y0, int y1) {
    const __m256 cu = _mm256_set1_ps(c.u);
    const __m256 cup = _mm256_set1_ps(c.up);
    const __m256 cl = _mm256_set1_ps(c.lap);
    [[maybe_unused]] const __m256 cb = _mm256_set1_ps(c.bih);
    const __m256 cs = _mm256_set1_ps(c.s1);
    const __m256 dt = _mm256_set1_ps(dt2);
    const __m256 ih2 = _mm256_set1_ps(inv_h2);
    [[maybe_unused]] const __m256 ih4 = _mm256_set1_ps(inv_h4);
    const __m256 four = _mm256_set1_ps(4.0f);
    [[maybe_unused]] const __m256 eight = _mm256_set1_ps(8.0f);
    [[maybe_unused]] const __m256 two = _mm256_set1_ps(2.0f);
    [[maybe_unused]] const __m256 twenty = _mm256_set1_ps(20.0f);
    const __m256 zero = _mm256_setzero_ps();
    for (int j = y0; j < y1; ++j) {
        const float* s = view.row(u, j);
        const float* sn = view.row(u, j - 1);
        const float* sp = view.row(u, j + 1);
        const float* sn2 = view.row(u, j - 2);
        const float* sp2 = view.row(u, j + 2);
        const float* uu = view.row(up, j);
        const float* lp = view.row(lap_prev, j);
        const float* ff = view.row(force, j);
        float* dst = view.row(un, j);
        float* dl = view.row(lap, j);
        int i = 0;
        for (; i + 8 <= view.nx; i += 8) {
            const __m256 v = _mm256_loadu_ps(s + i);
            const __m256 vp = _mm256_loadu_ps(uu + i);
            const __m256 lpv = _mm256_loadu_ps(lp + i);
            const __m256 fv = _mm256_loadu_ps(ff + i);
            const __m256 axis = _mm256_add_ps(
                _mm256_add_ps(_mm256_loadu_ps(s + i - 1), _mm256_loadu_ps(s + i + 1)),
                _mm256_add_ps(_mm256_loadu_ps(sn + i), _mm256_loadu_ps(sp + i)));
            const __m256 l = _mm256_mul_ps(
                _mm256_sub_ps(axis, _mm256_mul_ps(v, four)), ih2);
            [[maybe_unused]] __m256 b = zero;
            if constexpr (Biharmonic) {
                const __m256 diag = _mm256_add_ps(
                    _mm256_add_ps(_mm256_loadu_ps(sn + i - 1),
                                  _mm256_loadu_ps(sn + i + 1)),
                    _mm256_add_ps(_mm256_loadu_ps(sp + i - 1),
                                  _mm256_loadu_ps(sp + i + 1)));
                const __m256 axis2 = _mm256_add_ps(
                    _mm256_add_ps(_mm256_loadu_ps(s + i - 2),
                                  _mm256_loadu_ps(s + i + 2)),
                    _mm256_add_ps(_mm256_loadu_ps(sn2 + i),
                                  _mm256_loadu_ps(sp2 + i)));
                b = _mm256_mul_ps(twenty, v);
                b = fnma(eight, axis, b);
                b = fma(two, diag, b);
                b = _mm256_add_ps(b, axis2);
                b = _mm256_mul_ps(b, ih4);
            }
            __m256 acc = _mm256_mul_ps(cu, v);
            acc = fma(cup, vp, acc);
            acc = fma(cl, l, acc);
            if constexpr (Biharmonic) acc = fma(cb, b, acc);
            acc = fma(cs, _mm256_sub_ps(l, lpv), acc);
            acc = fma(dt, fv, acc);
            _mm256_storeu_ps(dst + i, acc);
            _mm256_storeu_ps(dl + i, l);
        }
        for (; i < view.nx; ++i) {
            const float axis = s[i - 1] + s[i + 1] + sn[i] + sp[i];
            const float l = (axis - 4.0f * s[i]) * inv_h2;
            float b = 0.0f;
            if constexpr (Biharmonic) {
                const float diagonal = sn[i - 1] + sn[i + 1] + sp[i - 1] + sp[i + 1];
                const float axis2 = s[i - 2] + s[i + 2] + sn2[i] + sp2[i];
                b = (20.0f * s[i] - 8.0f * axis + 2.0f * diagonal + axis2) * inv_h4;
            }
            dst[i] = c.u * s[i] + c.up * uu[i] + c.lap * l + c.bih * b +
                     c.s1 * (l - lp[i]) + dt2 * ff[i];
            dl[i] = l;
        }
    }
}

void plate_step2d_avx2(float* un, float* lap, const float* u, const float* up,
                       const float* lap_prev, const float* force,
                       const Grid2DView& view, const PlateUpdateCoefficients& c,
                       float inv_h2, float inv_h4, float dt2, bool biharmonic,
                       int y0, int y1) {
    if (biharmonic) {
        plate_step2d_avx2_impl<true>(un, lap, u, up, lap_prev, force, view, c,
                                     inv_h2, inv_h4, dt2, y0, y1);
    } else {
        plate_step2d_avx2_impl<false>(un, lap, u, up, lap_prev, force, view, c,
                                      inv_h2, inv_h4, dt2, y0, y1);
    }
}

void laplacian3d_avx2(float* dst, const float* src, const Grid3DView& view,
                      float inv_h2, int z0, int z1) {
    const __m256 six = _mm256_set1_ps(6.0f);
    const __m256 scale = _mm256_set1_ps(inv_h2);
    for (int k = z0; k < z1; ++k) {
        for (int j = 0; j < view.ny; ++j) {
            const std::size_t o = view.offset(0, j, k);
            const float* s = src + o;
            const float* sm = s - view.sx;
            const float* sp = s + view.sx;
            const float* sb = s - view.sz;
            const float* sf = s + view.sz;
            float* d = dst + o;
            int i = 0;
            for (; i + 8 <= view.nx; i += 8) {
                const __m256 v = _mm256_loadu_ps(s + i);
                __m256 sum = _mm256_add_ps(_mm256_loadu_ps(s + i - 1),
                                           _mm256_loadu_ps(s + i + 1));
                sum = _mm256_add_ps(sum, _mm256_add_ps(_mm256_loadu_ps(sm + i),
                                                       _mm256_loadu_ps(sp + i)));
                sum = _mm256_add_ps(sum, _mm256_add_ps(_mm256_loadu_ps(sb + i),
                                                       _mm256_loadu_ps(sf + i)));
                sum = fnma(six, v, sum);
                _mm256_storeu_ps(d + i, _mm256_mul_ps(sum, scale));
            }
            for (; i < view.nx; ++i) {
                d[i] = (s[i - 1] + s[i + 1] + sm[i] + sp[i] + sb[i] + sf[i] -
                        6.0f * s[i]) *
                       inv_h2;
            }
        }
    }
}

void room_combine_avx2(float* pn, const float* p, const float* pp, const float* lap,
                       const Grid3DView& view, const RoomUpdateCoefficients& c,
                       int z0, int z1) {
    const __m256 cu = _mm256_set1_ps(c.u);
    const __m256 cup = _mm256_set1_ps(c.up);
    const __m256 cl = _mm256_set1_ps(c.lap);
    for (int k = z0; k < z1; ++k) {
        for (int j = 0; j < view.ny; ++j) {
            const std::size_t o = view.offset(0, j, k);
            const float* s = p + o;
            const float* sp = pp + o;
            const float* sl = lap + o;
            float* d = pn + o;
            int i = 0;
            for (; i + 8 <= view.nx; i += 8) {
                __m256 acc = _mm256_mul_ps(cu, _mm256_loadu_ps(s + i));
                acc = fma(cup, _mm256_loadu_ps(sp + i), acc);
                acc = fma(cl, _mm256_loadu_ps(sl + i), acc);
                _mm256_storeu_ps(d + i, acc);
            }
            for (; i < view.nx; ++i) {
                d[i] = c.u * s[i] + c.up * sp[i] + c.lap * sl[i];
            }
        }
    }
}

}  // namespace
#endif  // __AVX2__

// ---------------------------------------------------------------------------
// ARM NEON kernels (AArch64 / ARMv7 with NEON)
// ---------------------------------------------------------------------------
#if defined(__ARM_NEON)
namespace {

void laplacian2d_neon(float* dst, const float* src, const Grid2DView& view,
                      float inv_h2, int y0, int y1) {
    for (int j = y0; j < y1; ++j) {
        const float* s = view.row(src, j);
        const float* sn = view.row(src, j - 1);
        const float* sp = view.row(src, j + 1);
        float* d = view.row(dst, j);
        int i = 0;
        for (; i + 4 <= view.nx; i += 4) {
            const float32x4_t v = vld1q_f32(s + i);
            float32x4_t sum = vaddq_f32(vld1q_f32(s + i - 1), vld1q_f32(s + i + 1));
            sum = vaddq_f32(sum, vaddq_f32(vld1q_f32(sn + i), vld1q_f32(sp + i)));
            sum = vsubq_f32(sum, vmulq_n_f32(v, 4.0f));
            vst1q_f32(d + i, vmulq_n_f32(sum, inv_h2));
        }
        for (; i < view.nx; ++i) {
            d[i] = (s[i - 1] + s[i + 1] + sn[i] + sp[i] - 4.0f * s[i]) * inv_h2;
        }
    }
}

void biharmonic2d_neon(float* dst, const float* src, const Grid2DView& view,
                       float inv_h4, int y0, int y1) {
    for (int j = y0; j < y1; ++j) {
        const float* s = view.row(src, j);
        const float* sn = view.row(src, j - 1);
        const float* sp = view.row(src, j + 1);
        const float* sn2 = view.row(src, j - 2);
        const float* sp2 = view.row(src, j + 2);
        float* d = view.row(dst, j);
        int i = 0;
        for (; i + 4 <= view.nx; i += 4) {
            const float32x4_t v = vld1q_f32(s + i);
            const float32x4_t axis = vaddq_f32(
                vaddq_f32(vld1q_f32(s + i - 1), vld1q_f32(s + i + 1)),
                vaddq_f32(vld1q_f32(sn + i), vld1q_f32(sp + i)));
            const float32x4_t diag = vaddq_f32(
                vaddq_f32(vld1q_f32(sn + i - 1), vld1q_f32(sn + i + 1)),
                vaddq_f32(vld1q_f32(sp + i - 1), vld1q_f32(sp + i + 1)));
            const float32x4_t axis2 = vaddq_f32(
                vaddq_f32(vld1q_f32(s + i - 2), vld1q_f32(s + i + 2)),
                vaddq_f32(vld1q_f32(sn2 + i), vld1q_f32(sp2 + i)));
            float32x4_t sum = vmulq_n_f32(v, 20.0f);
            sum = vmlaq_n_f32(sum, axis, -8.0f);
            sum = vmlaq_n_f32(sum, diag, 2.0f);
            sum = vaddq_f32(sum, axis2);
            vst1q_f32(d + i, vmulq_n_f32(sum, inv_h4));
        }
        for (; i < view.nx; ++i) {
            const float axis = s[i - 1] + s[i + 1] + sn[i] + sp[i];
            const float diagonal = sn[i - 1] + sn[i + 1] + sp[i - 1] + sp[i + 1];
            const float axis2 = s[i - 2] + s[i + 2] + sn2[i] + sp2[i];
            d[i] = (20.0f * s[i] - 8.0f * axis + 2.0f * diagonal + axis2) * inv_h4;
        }
    }
}

void plate_combine_neon(float* un, const float* u, const float* up,
                        const float* lap, const float* lap_prev, const float* bih,
                        const Grid2DView& view, const PlateUpdateCoefficients& c,
                        int y0, int y1) {
    for (int j = y0; j < y1; ++j) {
        const float* uu = view.row(u, j);
        const float* uup = view.row(up, j);
        const float* ll = view.row(lap, j);
        const float* lp = view.row(lap_prev, j);
        const float* bb = view.row(bih, j);
        float* d = view.row(un, j);
        int i = 0;
        for (; i + 4 <= view.nx; i += 4) {
            const float32x4_t v = vld1q_f32(uu + i);
            const float32x4_t vp = vld1q_f32(uup + i);
            const float32x4_t lv = vld1q_f32(ll + i);
            const float32x4_t lpv = vld1q_f32(lp + i);
            const float32x4_t bv = vld1q_f32(bb + i);
            float32x4_t acc = vmulq_n_f32(v, c.u);
            acc = vmlaq_n_f32(acc, vp, c.up);
            acc = vmlaq_n_f32(acc, lv, c.lap);
            acc = vmlaq_n_f32(acc, bv, c.bih);
            acc = vmlaq_n_f32(acc, vsubq_f32(lv, lpv), c.s1);
            vst1q_f32(d + i, acc);
        }
        for (; i < view.nx; ++i) {
            d[i] = c.u * uu[i] + c.up * uup[i] + c.lap * ll[i] + c.bih * bb[i] +
                   c.s1 * (ll[i] - lp[i]);
        }
    }
}

template <bool Biharmonic>
void plate_step2d_neon_impl(float* un, float* lap, const float* u, const float* up,
                            const float* lap_prev, const float* force,
                            const Grid2DView& view, const PlateUpdateCoefficients& c,
                            float inv_h2, float inv_h4, float dt2, int y0, int y1) {
    (void)inv_h4;
    for (int j = y0; j < y1; ++j) {
        const float* s = view.row(u, j);
        const float* sn = view.row(u, j - 1);
        const float* sp = view.row(u, j + 1);
        const float* sn2 = view.row(u, j - 2);
        const float* sp2 = view.row(u, j + 2);
        const float* uu = view.row(up, j);
        const float* lp = view.row(lap_prev, j);
        const float* ff = view.row(force, j);
        float* dst = view.row(un, j);
        float* dl = view.row(lap, j);
        int i = 0;
        for (; i + 4 <= view.nx; i += 4) {
            const float32x4_t v = vld1q_f32(s + i);
            const float32x4_t vp = vld1q_f32(uu + i);
            const float32x4_t lpv = vld1q_f32(lp + i);
            const float32x4_t fv = vld1q_f32(ff + i);
            const float32x4_t axis = vaddq_f32(
                vaddq_f32(vld1q_f32(s + i - 1), vld1q_f32(s + i + 1)),
                vaddq_f32(vld1q_f32(sn + i), vld1q_f32(sp + i)));
            const float32x4_t l = vmulq_n_f32(
                vsubq_f32(axis, vmulq_n_f32(v, 4.0f)), inv_h2);
            [[maybe_unused]] float32x4_t b = vdupq_n_f32(0.0f);
            if constexpr (Biharmonic) {
                const float32x4_t diag = vaddq_f32(
                    vaddq_f32(vld1q_f32(sn + i - 1), vld1q_f32(sn + i + 1)),
                    vaddq_f32(vld1q_f32(sp + i - 1), vld1q_f32(sp + i + 1)));
                const float32x4_t axis2 = vaddq_f32(
                    vaddq_f32(vld1q_f32(s + i - 2), vld1q_f32(s + i + 2)),
                    vaddq_f32(vld1q_f32(sn2 + i), vld1q_f32(sp2 + i)));
                b = vmulq_n_f32(v, 20.0f);
                b = vmlaq_n_f32(b, axis, -8.0f);
                b = vmlaq_n_f32(b, diag, 2.0f);
                b = vaddq_f32(b, axis2);
                b = vmulq_n_f32(b, inv_h4);
            }
            float32x4_t acc = vmulq_n_f32(v, c.u);
            acc = vmlaq_n_f32(acc, vp, c.up);
            acc = vmlaq_n_f32(acc, l, c.lap);
            if constexpr (Biharmonic) acc = vmlaq_n_f32(acc, b, c.bih);
            acc = vmlaq_n_f32(acc, vsubq_f32(l, lpv), c.s1);
            acc = vmlaq_n_f32(acc, fv, dt2);
            vst1q_f32(dst + i, acc);
            vst1q_f32(dl + i, l);
        }
        for (; i < view.nx; ++i) {
            const float axis = s[i - 1] + s[i + 1] + sn[i] + sp[i];
            const float l = (axis - 4.0f * s[i]) * inv_h2;
            float b = 0.0f;
            if constexpr (Biharmonic) {
                const float diagonal = sn[i - 1] + sn[i + 1] + sp[i - 1] + sp[i + 1];
                const float axis2 = s[i - 2] + s[i + 2] + sn2[i] + sp2[i];
                b = (20.0f * s[i] - 8.0f * axis + 2.0f * diagonal + axis2) * inv_h4;
            }
            dst[i] = c.u * s[i] + c.up * uu[i] + c.lap * l + c.bih * b +
                     c.s1 * (l - lp[i]) + dt2 * ff[i];
            dl[i] = l;
        }
    }
}

void plate_step2d_neon(float* un, float* lap, const float* u, const float* up,
                       const float* lap_prev, const float* force,
                       const Grid2DView& view, const PlateUpdateCoefficients& c,
                       float inv_h2, float inv_h4, float dt2, bool biharmonic,
                       int y0, int y1) {
    if (biharmonic) {
        plate_step2d_neon_impl<true>(un, lap, u, up, lap_prev, force, view, c,
                                     inv_h2, inv_h4, dt2, y0, y1);
    } else {
        plate_step2d_neon_impl<false>(un, lap, u, up, lap_prev, force, view, c,
                                      inv_h2, inv_h4, dt2, y0, y1);
    }
}

void laplacian3d_neon(float* dst, const float* src, const Grid3DView& view,
                      float inv_h2, int z0, int z1) {
    for (int k = z0; k < z1; ++k) {
        for (int j = 0; j < view.ny; ++j) {
            const std::size_t o = view.offset(0, j, k);
            const float* s = src + o;
            const float* sm = s - view.sx;
            const float* sp = s + view.sx;
            const float* sb = s - view.sz;
            const float* sf = s + view.sz;
            float* d = dst + o;
            int i = 0;
            for (; i + 4 <= view.nx; i += 4) {
                const float32x4_t v = vld1q_f32(s + i);
                float32x4_t sum = vaddq_f32(vld1q_f32(s + i - 1), vld1q_f32(s + i + 1));
                sum = vaddq_f32(sum, vaddq_f32(vld1q_f32(sm + i), vld1q_f32(sp + i)));
                sum = vaddq_f32(sum, vaddq_f32(vld1q_f32(sb + i), vld1q_f32(sf + i)));
                sum = vsubq_f32(sum, vmulq_n_f32(v, 6.0f));
                vst1q_f32(d + i, vmulq_n_f32(sum, inv_h2));
            }
            for (; i < view.nx; ++i) {
                d[i] = (s[i - 1] + s[i + 1] + sm[i] + sp[i] + sb[i] + sf[i] -
                        6.0f * s[i]) *
                       inv_h2;
            }
        }
    }
}

void room_combine_neon(float* pn, const float* p, const float* pp, const float* lap,
                       const Grid3DView& view, const RoomUpdateCoefficients& c,
                       int z0, int z1) {
    for (int k = z0; k < z1; ++k) {
        for (int j = 0; j < view.ny; ++j) {
            const std::size_t o = view.offset(0, j, k);
            const float* s = p + o;
            const float* sp = pp + o;
            const float* sl = lap + o;
            float* d = pn + o;
            int i = 0;
            for (; i + 4 <= view.nx; i += 4) {
                float32x4_t acc = vmulq_n_f32(vld1q_f32(s + i), c.u);
                acc = vmlaq_n_f32(acc, vld1q_f32(sp + i), c.up);
                acc = vmlaq_n_f32(acc, vld1q_f32(sl + i), c.lap);
                vst1q_f32(d + i, acc);
            }
            for (; i < view.nx; ++i) {
                d[i] = c.u * s[i] + c.up * sp[i] + c.lap * sl[i];
            }
        }
    }
}

}  // namespace
#endif  // __ARM_NEON

// ---------------------------------------------------------------------------
// Dispatch
// ---------------------------------------------------------------------------
bool simd_available() noexcept {
#if defined(__AVX2__) || defined(__ARM_NEON)
    return true;
#else
    return false;
#endif
}

const char* simd_backend() noexcept {
#if defined(__AVX2__)
#if defined(__FMA__)
    return "AVX2+FMA";
#else
    return "AVX2";
#endif
#elif defined(__ARM_NEON)
    return "NEON";
#else
    return "scalar";
#endif
}

void laplacian2d_simd(float* dst, const float* src, const Grid2DView& view,
                      float inv_h2, int y0, int y1) {
#if defined(__AVX2__)
    laplacian2d_avx2(dst, src, view, inv_h2, y0, y1);
#elif defined(__ARM_NEON)
    laplacian2d_neon(dst, src, view, inv_h2, y0, y1);
#else
    laplacian2d_scalar(dst, src, view, inv_h2, y0, y1);
#endif
}

void biharmonic2d_simd(float* dst, const float* src, const Grid2DView& view,
                       float inv_h4, int y0, int y1) {
#if defined(__AVX2__)
    biharmonic2d_avx2(dst, src, view, inv_h4, y0, y1);
#elif defined(__ARM_NEON)
    biharmonic2d_neon(dst, src, view, inv_h4, y0, y1);
#else
    biharmonic2d_scalar(dst, src, view, inv_h4, y0, y1);
#endif
}

void plate_combine_simd(float* un, const float* u, const float* up,
                        const float* lap, const float* lap_prev, const float* bih,
                        const Grid2DView& view, const PlateUpdateCoefficients& c,
                        int y0, int y1) {
#if defined(__AVX2__)
    plate_combine_avx2(un, u, up, lap, lap_prev, bih, view, c, y0, y1);
#elif defined(__ARM_NEON)
    plate_combine_neon(un, u, up, lap, lap_prev, bih, view, c, y0, y1);
#else
    plate_combine_scalar(un, u, up, lap, lap_prev, bih, view, c, y0, y1);
#endif
}

void plate_step2d_simd(float* un, float* lap, const float* u, const float* up,
                       const float* lap_prev, const float* force,
                       const Grid2DView& view, const PlateUpdateCoefficients& c,
                       float inv_h2, float inv_h4, float dt2, bool biharmonic,
                       int y0, int y1) {
#if defined(__AVX2__)
    plate_step2d_avx2(un, lap, u, up, lap_prev, force, view, c, inv_h2, inv_h4, dt2,
                      biharmonic, y0, y1);
#elif defined(__ARM_NEON)
    plate_step2d_neon(un, lap, u, up, lap_prev, force, view, c, inv_h2, inv_h4, dt2,
                      biharmonic, y0, y1);
#else
    plate_step2d_scalar(un, lap, u, up, lap_prev, force, view, c, inv_h2, inv_h4, dt2,
                        biharmonic, y0, y1);
#endif
}

void laplacian3d_simd(float* dst, const float* src, const Grid3DView& view,
                      float inv_h2, int z0, int z1) {
#if defined(__AVX2__)
    laplacian3d_avx2(dst, src, view, inv_h2, z0, z1);
#elif defined(__ARM_NEON)
    laplacian3d_neon(dst, src, view, inv_h2, z0, z1);
#else
    laplacian3d_scalar(dst, src, view, inv_h2, z0, z1);
#endif
}

void room_combine_simd(float* pn, const float* p, const float* pp, const float* lap,
                       const Grid3DView& view, const RoomUpdateCoefficients& c,
                       int z0, int z1) {
#if defined(__AVX2__)
    room_combine_avx2(pn, p, pp, lap, view, c, z0, z1);
#elif defined(__ARM_NEON)
    room_combine_neon(pn, p, pp, lap, view, c, z0, z1);
#else
    room_combine_scalar(pn, p, pp, lap, view, c, z0, z1);
#endif
}

}  // namespace resonance
