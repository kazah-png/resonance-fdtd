# Changelog

All notable changes to RESONANCE-FDTD are documented here.

## Unreleased

### Added

- Expose framing-only `inspect_midi_file` and `--inspect-midi` JSON
  diagnostics. Reuse the checked regular-file snapshot reader, but
  do not decode event payloads, initialize audio or render anything.
  Inert SMF/RMID prefix and path checks preserve the previous
  inventory on failure; CLI tests verify every scalar field.

- Add `inspect_midi_container` for scalar SMF/RMID framing metadata:
  embedded offset/extent, format, time division, header/track extents,
  declared track count and opaque chunk counts. Share the complete
  framing preflight with the event parser, before any event-vector
  growth. Inspection does not decode track contents or imply that they
  are valid. 676 accepted and 57,073 rejected inert span inventories
  verify unaligned bounds, extended headers, opaque chunks, the
  65,535-track boundary and transactional output.


- Expose `parse_midi_bytes` for callers holding SMF/RMID bytes in memory.
  The checked file reader delegates to this same bounded parser; an
  exact read-only span needs no file access, payload copy or retained
  input reference. Forty unaligned/bounded valid views and 3,431 malformed
  views (including prefixes with complete bytes still in their backing
  allocation) verify complete metadata, transactional output and input
  ownership without rendering.

- SMF format 0/1 SMPTE timing (24/25/29.97/30 fps) alongside PPQN tempo maps.
- Test coverage for every frame-rate code and format 1 tempo/track duration.
- Import legacy RIFF RMID wrappers around one complete SMF data chunk.
  Validate the entire little-endian wrapper, including odd-size child
  padding and duplicate/missing data; parse the embedded bytes through
  the existing reader without a copy. 193 valid and 149 malformed
  wrapper fixtures compare timing/controller metadata and preserve the
  previous result on failure. Other RIFF chunks remain opaque.

### Changed

- Index accumulated PPQN tempo times once, then use logarithmic lookups
  for event timestamps and duration rather than repeated linear scans.
  Preserve default tempo, stable duplicate-tick ordering and SMPTE
  timing. A parser-only fixture with 37,450 tempo entries and 65,537
  control/bend timestamps checks every timestamp against an integer
  oracle. On one local GCC 14.2 -O2 run set (three runs per binary),
  the full MIDI parser test executable's median wall time went from
  3.81 s to 0.017 s. This is a fixture measurement, not an audio/render
  benchmark or a CI timing threshold.

### Fixed

- Bound MIDI file reads to the size of one observed regular-file handle.
  POSIX nonblocking open plus fstat prevents a substituted FIFO from
  waiting for input; Windows verifies the disk handle and metadata.
  Require the complete extent and a clean EOF probe, reject observed
  metadata changes and close before parsing. Eighteen short-read
  schedules and eight rejected extent/read states exercise the common
  loop with opaque bytes; regular and dangling links, FIFO and device
  checks preserve the previous parser result. This is best-effort
  observation, not an atomic snapshot or pathname lock.

- Make MIDI import return false for non-regular paths, embedded NULs
  and stream read errors rather than throwing or parsing a truncated
  prefix. Read in checked 16 KiB blocks until clean EOF. Directory and
  NUL-path regressions plus seven complete/truncated boundary pairs
  preserve previous metadata on failure; stable inputs remain required.

- Validate the complete SMF chunk inventory instead of stopping at the
  declared track count. Skip complete opaque extensions before, between
  and after tracks, including odd lengths; reject truncated chunk headers
  and bodies, duplicate headers and extra or missing track chunks before
  replacing the previous parsed result. Cover 216 valid layouts and 49
  malformed inventories.

- Validate all channel-event data bytes, including ignored program and
  pressure messages. Clear running status at meta and SysEx/escape
  boundaries; reject bare system statuses and invalid meta types.
  Test every channel, both payload widths, legal opaque data and
  malformed framing without changing the last successfully parsed file.

- Schedule CC1 modulation in the offline SMF renderer, using the same
  normalized wheel depth as live MIDI input. A generated-MIDI CLI test
  checks the rendered waveform at three depths and a same-tick reset.

- Preserve the latest End of Track time, including trailing rests.
- Reject invalid format/division, incomplete track counts and missing or
  malformed End of Track events without replacing the prior parsed result.
- Reserve the fixed demo schedule up front, avoiding vector growth and a
  GCC 14 diagnostic during the warnings-as-errors build.

## 1.4.0 — 2026-12-14

### Changed

- Plate substep fused into a single Laplacian + biharmonic + combine + force
  pass with scalar, AVX2/FMA and NEON kernels.
- 1.84× faster plate substep in a controlled 59×59 benchmark; identical modal
  frequencies and long-run energy behaviour.
- `test_simd_kernels` now compares the fused kernel with and without stiffness.
- Version 1.4.0 in CMake and `build_info`.

## 1.3.0 — 2026-12-14

### Added

- Pitch bend (±2 semitones) for all held voices and the lead string, applied by
  retuning `c0` in place.
- Modulation wheel (CC1) mapped to a 5.2 Hz, 0.15-semitone vibrato at a
  1.5 kHz control rate.
- Pitch-bend parsing in the SMF reader, scheduling in `--render-midi`, and
  handling in the live WinMM input.
- A pitch-bend gesture in the last bar of the polyphonic demo.
- Pitch-bend / modulation coverage in `test_polyphony`; pitch-bend parsing in
  `test_midi`.

### Changed

- Demo metrics: RMS −22.50 dBFS, stereo correlation 0.886.
- Version 1.3.0 in CMake and `build_info`.

## 1.2.0 — 2026-12-14

### Added

- Sustain pedal (CC64): `SustainOn`/`SustainOff` commands; released voices
  keep ringing until the pedal goes up, and re-striking a pedalled key reuses
  its voice.
- MIDI CC parsing (`CC64`, `CC120`, `CC123`) in the SMF reader and renderer.
- Live MIDI input on Windows (`--midi-input`) through WinMM `midiIn`; the
  callback thread feeds a **second SPSC queue**, so the audio callback remains
  allocation- and lock-free.
- Octave folding for notes outside A1–A5 instead of hard clamping.
- Windows x64 / MSVC CI job including the WinMM code paths.
- Sustain coverage in `test_polyphony` and CC coverage in `test_midi`.
- Eight pedal CC events in the polyphonic demo.

### Changed

- Polyphonic demo metrics: RMS −22.51 dBFS, stereo correlation 0.886.
- Version 1.2.0 in CMake and `build_info`.

## 1.1.0 — 2026-12-11

### Added

- 16-voice polyphonic string section: four octave pools (A1–A5), four
  preallocated `StringNL` voices per pool, least-ringing allocation and
  oldest-voice stealing.
- Per-voice damper (`set_damper`) for note-off and all-notes-off gestures.
- Per-voice binaural panning, stereo soundboard pickups and a two-microphone
  room pair for a decorrelated stereo image.
- Standard MIDI File reader (format 0/1, tempo map, running status, note
  on/off) and `--render-midi <in.mid> <out.wav>`.
- `tools/make_demo_midi.py` and an 11 s polyphonic demo
  (`docs/audio/demo_polyphony.wav`).
- `test_polyphony` (allocation, stealing, damper, output) and `test_midi`
  (SMF header, tempo map, event timing).
- Stereo width controls (`EngineConfig::stereo_width`).

### Changed

- Default plate grids and room decimation retuned for real-time headroom with
  the 16-voice bank (gong 49², board 49×37, room updates every 3 frames).
- `build_info` reports 1.1.0 and `--info` lists the voice map.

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
