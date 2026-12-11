# Changelog

All notable changes to RESONANCE-FDTD are documented here.

## 1.0.0 — 2026-12-11

Initial public release.

### Added

- 2D damped stiff-plate / membrane FDTD solver with clamped, simply
  supported and free edges (Kirchhoff moment/shear ghost conditions).
- 1D nonlinear Kirchhoff-Carrier string with pluck, mallet and stick-slip bow
  excitation, and bridge coupling into the soundboard.
- 3D FDTD room with frequency-dependent wall impedance, decimated stepping and
  CFL-checked configuration.
- Binaural output: Woodworth ITD, fractional delay, head-shadow low-pass, ILD
  and pinna resonance.
- Explicit AVX2/FMA and ARM NEON stencil kernels with scalar fallback for the
  5-point Laplacian, 13-point biharmonic, plate combine, 7-point 3D Laplacian
  and room combine.
- Wait-free SPSC command ring buffer, cache-line padded, with a 3M-message
  multi-threaded stress test.
- `AudioEngine` with a zero-allocation, zero-lock real-time callback; offline
  32-bit float WAV renderer; Windows waveOut real-time backend with keyboard
  control.
- IEEE float32 and 24-bit PCM RIFF/WAVE writer.
- Automatic CFL grid sizing/coarsening with separate safety margins for free and
  supported edges.
- Test suite: CFL/von-Neumann verification, 1M-sample Lyapunov runs, modal FFT
  verification against analytical membrane frequencies, SIMD equivalence and
  ring-buffer integrity.
- Six-second stereo demo (`docs/audio/demo_gong_and_string.wav`) and a pure
  Python WAV analyser used by CI.
- Documentation: acoustics derivations and real-time DSP engineering notes.
