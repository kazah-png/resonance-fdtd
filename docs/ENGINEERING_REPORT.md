# Engineering report — RESONANCE-FDTD 1.4.0

Date: 2026-12-11
Host: Windows 10.0.26300, Intel Core i5-12400F (6 cores / 12 threads)
Toolchain: GCC 16.2.0 (MinGW-w64 UCRT, POSIX threads), CMake 4.4.4, Ninja 1.13
Build: `-O3 -march=native -Wall -Wextra -Wpedantic -Wshadow` (warnings-as-errors
clean in `build_werror`)

---

## 1. Scope delivered

A complete C++20 repository implementing:

* a 2D damped Kirchhoff-Love stiff plate / membrane solver with 5-point and
  13-point stencils, three boundary conditions and automatic CFL sizing;
* a 1D nonlinear Kirchhoff-Carrier string with pluck, mallet and bow friction,
  coupled to a wooden soundboard;
* a 3D FDTD room with frequency-dependent wall absorption and plate radiation;
* binaural pickup (Woodworth ITD, ILD, head shadow, pinna resonance);
* AVX2/FMA and NEON kernels plus portable scalar fallbacks;
* a lock-free SPSC command queue and a zero-allocation audio callback;
* float32/24-bit WAV output, an offline renderer, a Windows real-time backend;
* six test programs, CI, documentation and two rendered demos.

---

## 2. Numerical verification

### 2.1 Analytic CFL polynomial

For the plate scheme the worst-case amplification factors are (see
`docs/ACOUSTICS_MATH.md`):

| material | $A$ | $B$ | $|A|-(1+B)$ |
|----------|-----|-----|--------------|
| membrane | −1.991991 | 0.999979 | −7.988e−03 |
| plate | −1.974391 | 0.987349 | −1.296e−02 |
| gong | −1.958550 | 0.974062 | −1.551e−02 |

All strictly inside the unit circle.

### 2.2 Long-run Lyapunov runs

`test_cfl_stability` (release, AVX2):

| system | samples | energy peak → final | max amplitude |
|--------|---------|---------------------|---------------|
| plate 21×21, free, κ=0.8 | 1,000,000 | 9.82e−07 → 5.28e−15 | 1.77e−06 |
| string 129 nodes, β=3000 | 1,000,000 | 2.05e+00 → 1.15e−62 | 3.96e−03 |
| room 16×14×12, decim 2 | 200,000 frames | 1.09e−09 → 5.62e−37 | 1.49e−18 |

No NaN/Inf; energy decreases monotonically.

### 2.3 Modal frequencies

65×65 simply supported membrane, c=200 m/s, mode-projected FFT
(16,384 points, Hann, parabolic interpolation):

| mode | analytic | measured | error |
|------|----------|----------|-------|
| (1,1) | 141.4214 | 141.4551 | 0.0239 % |
| (1,2) | 223.6068 | 223.5850 | 0.0097 % |
| (2,2) | 282.8427 | 282.7401 | 0.0363 % |
| (1,3) | 316.2278 | 315.9584 | 0.0852 % |
| (2,3) | 360.5551 | 360.3156 | 0.0664 % |
| (1,4) | 412.3106 | 411.7176 | 0.1438 % |
| (3,3) | 424.2641 | 423.8883 | 0.0886 % |
| (2,4) | 447.2136 | 446.6836 | 0.1185 % |

Maximum error 0.144 %, requirement 0.5 %.  A pure (1,1) initial state measures
141.4555 Hz (0.024 %).  The slight negative bias at higher modes matches the
5-point numerical dispersion formula.

### 2.4 SIMD equivalence

AVX2/FMA versus scalar reference:

* Laplacian 2D: 8.9e−06 relative,
* biharmonic 2D: 9.7e−04 relative on the raw $h^{-4}$-scaled output (cancellation),
* plate combine: 7.9e−08,
* Laplacian 3D: 1.8e−05,
* room combine: 1.0e−07.

### 2.5 Queue

3,000,000 messages crossed an SPSC thread boundary with FIFO order, checksum
and payload integrity; overflow/underflow semantics verified.

---

## 3. Bugs found and fixed during bring-up

These are documented because they explain the final design decisions.

1. **2D stencil shifted by two columns.**  `Grid2DView::row()` returned the row
   base without the horizontal padding, so the kernels wrote logical column
   `i` to memory column `i` instead of `i+pad`.  The last two columns were never
   updated and the field was effectively shifted, which produced frequency
   errors around 0.8 % and spurious mode mixing.  Fixed by including the
   horizontal pad in `row()` (and simplifying `at()`); the modal test then
   dropped from 0.8 % to <0.15 % error.

2. **Out-of-bounds biharmonic reads in the string.**  At `i=1` and `i=n-2`
   the 5-point $u_{xxxx}$ stencil indexed `u[-1]` and `u[n]`.  The read past the
   vector produced garbage and the string exploded to 1e9 within 100k samples.
   Fixed by treating the two ghost nodes as zero (fixed ends).

3. **Weakly growing free-edge corner mode.**  Mirror (Neumann) ghosts plus the
   extrapolated 13-point biharmonic stencil form a discrete operator with a
   small negative eigenvalue at 90° corners.  The mode grew by ~0.01 % per
   sample regardless of damping.  Replaced with the natural Kirchhoff ghost
   conditions ($u_{-1}=2u_0-u_1$, $u_{-2}=u_2-4u_1+4u_0$) and a thin lossy
   mounting rim/corner pad.  A 300k-sample free-plate run now decays from 1e−5
   to 1e−10.

4. **CFL formula in the task brief.**  The closed form with the additional
   factor 1/2 inside the square root is a factor √2 too permissive in $h$ and
   admits unstable steps.  The implementation uses the exact von-Neumann root;
   the polynomial test verifies the margin numerically.

5. **Gong voicing.**  A displacement pickup produced a very low-frequency,
   dull spectrum.  Using the plate **velocity** (a contact/piezo pickup is
   velocity-sensitive), a −12 dB notch at the dominant 114 Hz doublet, presence
   and air peaks, and a high-passed room send raised the gong-section spectral
   centroid from 120 Hz to 589 Hz with 52 % of the magnitude in 300–800 Hz and
   23 % in 800–2000 Hz.

---

## 4. Audio verification

`docs/audio/demo_gong_and_string.wav`:

```
2 ch, 48000 Hz, 307200 frames, 6.400 s, IEEE float32
peak 0.900000
RMS -23.67 dBFS
DC -9.0e-06
stereo correlation 0.660
per-second RMS: -23.7 -36.1 -21.1 -20.8 -25.7 -23.9 -34.0 dBFS
gong section (2.45 s): centroid 604 Hz
  0-100 0.1% | 100-300 22.5% | 300-800 52.0% | 800-2000 24.7%
  partials: 252, 258, 334, 592, 598, 686, 691, 891 Hz
```

The file is normalised to 0.9, has a 20 ms fade-out, finite samples, no clipping
and a valid RIFF header (`tools/analyze_wav.py` asserts these properties in CI).

---

## 5. Performance

Default patch (gong 59×59 free, board 57×43 clamped, string 129 nodes, room
32×24×20 at decimation 2):

* demo render: 6.4 s audio in **5.8 s** wall time on one core
  (≈0.91× real-time CPU, AVX2+FMA);
* gong preset: 7.0 s audio in 6.4 s;
* peak memory: all working sets fit in L2 (< 1 MB per plate, ~0.5 MB room).

The explicit biharmonic stencil dominates.  Fusing the two stencil passes and
running the soundboard at half rate are the next optimisations; neither changes
the audible model.

---

## 6. Reproducibility

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DRESONANCE_NATIVE=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/resonance-fdtd --render-demo demo.wav
python3 tools/analyze_wav.py demo.wav 2.45
```

The same commands run in `.github/workflows/ci.yml` on Ubuntu (AVX2) and macOS
(Apple silicon NEON, `RESONANCE_NATIVE=OFF`).

---

## 7. v1.1 polyphony and MIDI

* Four octave pools (A1–A5), four preallocated `StringNL` voices each, with
  least-residual then oldest-voice allocation and no allocation in the callback.
* Per-voice damper on note-off; released tails keep exciting the shared
  soundboard.
* Per-voice Woodworth binaural panners, two soundboard pickups and a
  two-microphone room pair.
* Standard MIDI File reader (format 0/1, tempo map, running status) and
  `--render-midi`.

Measured polyphonic demo (`docs/audio/demo_polyphony.wav`, 11 s, 92 note events / 46 notes):

```
peak 0.900000, RMS -23.21 dBFS, DC -1.0e-05, stereo corr 0.879
centroid 704 Hz
  0-100 19.0% | 100-300 26.8% | 300-800 35.7% | 800-2000 9.8% | 2-5k 7.0%
```

Performance after the real-time retune (gong 49², board 49×37, room decimation
3): 6.4 s gong demo in 4.0 s (0.62×) and 11 s / 16-voice MIDI in 7.7 s (0.70×).
The six-test suite passes in 5.9 s.

## 8. v1.2 sustain, CC and live MIDI

* CC64 sustain with `pending_release` voices; CC120/123 all-notes-off.
* Re-striking a pedalled key reuses its voice; out-of-range notes are
  octave-folded into A1–A5.
* `--midi-input` opens a WinMM `midiIn` device and feeds a second SPSC queue
  from the driver callback thread; the audio callback still performs no
  allocation, locking or syscalls.
* Windows x64 / MSVC CI job now builds the WinMM paths and runs the full test
  suite plus both demo renders.

The polyphonic demo now contains 8 pedal CC events (4 intervals); measured output:

```
peak 0.900000, RMS -22.51 dBFS, stereo corr 0.886
centroid 706 Hz
  0-100 18.6% | 100-300 26.2% | 300-800 36.5% | 800-2000 10.1% | 2-5k 6.9%
```

## 9. v1.3 pitch bend and modulation

* Pitch bend ±2 semitones retunes every held voice by changing `c0` in place.
* CC1 modulation drives a 5.2 Hz, 0.15-semitone vibrato at a 1.5 kHz control
  rate.
* SMF pitch-bend parsing and WinMM pitch-bend/CC1 handling; the demo adds three
  bend events in the last bar.
* Measured demo: RMS −22.50 dBFS, stereo correlation 0.886, centroid 706 Hz.

## 10. v1.4 fused plate kernel

The Laplacian, biharmonic, leapfrog combine and force injection are now one
pass (`plate_step2d`) with scalar, AVX2/FMA and NEON implementations.  The
biharmonic branch is selected at compile time.

Controlled benchmark (59×59, 20,000 steps, AVX2):

```
three-pass: 0.092 s
fused:      0.050 s   (1.84×)
```

The 8-mode modal table and the 1M-sample energy/CFL results are identical to the
previous implementation; only float reassociation differs.  `test_simd_kernels`
compares the scalar and vector fused kernels with and without κ.  The demo
renders in ≈4–5 s for 6.4 s and the 11 s MIDI in ≈8 s on this host.

## 11. Conclusion

The solver meets the numerical targets (CFL margins, 10^6-sample stability,
<0.5 % modal error), the real-time constraints (lock-free, allocation-free
callback, SIMD) and the deliverable requirements (demo WAV, CI, documentation).
The remaining limitations are inherent to explicit audio-rate FDTD: stiff plates
force coarser grids, and the free-edge corner condition needs a physical
mounting loss for unconditional stability.
