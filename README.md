<img src="docs/icon.png" width="88" align="left" alt="RESONANCE-FDTD icon" hspace="18">

# RESONANCE-FDTD

[![CI](https://github.com/kazah-png/resonance-fdtd/actions/workflows/ci.yml/badge.svg)](https://github.com/kazah-png/resonance-fdtd/actions/workflows/ci.yml)
[![release](https://img.shields.io/github/v/release/kazah-png/resonance-fdtd)](https://github.com/kazah-png/resonance-fdtd/releases)

A real-time **2D/3D finite-difference time-domain (FDTD) acoustic wave solver and
physical-modelling synthesizer** written from scratch in C++20.  It integrates
the damped stiff-plate equation, a nonlinear Kirchhoff-Carrier string and a 3D
room at audio rate, with explicit AVX2/FMA and NEON stencil kernels, a wait-free
SPSC command path and a binaural (Woodworth ITD + head-shadow) output stage.
It also includes a **16-voice polyphonic string section**, a **Standard MIDI
File renderer**, a **sustain pedal**, **pitch bend / modulation** and **live MIDI
input** on Windows.

`#audio-dsp` `#dsp` `#fdtd` `#physical-modeling` `#synthesizer` `#acoustics`
`#cpp20` `#simd` `#avx2` `#neon` `#real-time-audio` `#binaural`

<br clear="left">

The headline verification: **eight analytical membrane eigenmodes reproduced to
within 0.15 %** (requirement: < 0.5 %), **1,000,000-sample Lyapunov runs** with
monotone energy decay, and a 6.4 s stereo demo that renders **faster than
real time** on a single core.

---

## Quick start

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DRESONANCE_NATIVE=ON
cmake --build build -j
ctest --test-dir build --output-on-failure

./build/resonance-fdtd --render-demo demo_gong_and_string.wav
./build/resonance-fdtd --render-midi docs/audio/demo_polyphony.mid poly.wav
./build/resonance-fdtd --midi-input       # Windows: play from a MIDI keyboard
./build/resonance-fdtd --info
./build/resonance-fdtd --realtime          # Windows: waveOut + keyboard
```

Presets: `gong`, `string`, `bow`, `demo`.

```
./build/resonance-fdtd --render gong gong.wav
./build/resonance-fdtd --render string string.wav
```

`--info` prints the generated grids, CFL margins, SIMD backend and room
decimation.  On Windows the binary is statically linked against the GCC runtime.

---

## Visual demos

### Wave field of the struck gong

<p align="center"><img src="docs/visuals/gong_wave.gif" width="380" alt="Animated gong displacement field"></p>

A free-edge gong plate after a mallet strike: 72 frames covering 0.48 s of
simulated time, played at ~7.5× slow motion.  Cyan is negative displacement,
amber positive; the dark bands are nodal lines.

<img src="docs/visuals/gong_stills.png" width="820" alt="Six gong displacement snapshots">

### FDTD modes vs analytical eigenfunctions

<img src="docs/visuals/modal_shapes.png" width="900" alt="FDTD and analytic mode shapes">

Top row: FDTD state; bottom row: $\sin(m\pi x)\sin(n\pi y)$.  The relative RMS
error is printed per mode (approximately zero because the test initialises the
exact discrete eigenvector).

### The polyphonic demo

<img src="docs/visuals/demo_piano_roll.png" width="900" alt="Piano roll of the polyphonic demo">

Piano roll of the 8 s MIDI demo: 46 notes, 4 pedal intervals and the ±2 semitone
pitch-bend gesture in the last bar.

<img src="docs/visuals/demo_spectrogram.png" width="900" alt="Waveform and spectrogram">

### Engine architecture

<img src="docs/visuals/architecture.svg" width="900" alt="Architecture diagram">

Every figure is generated from the actual solver or audio data.  To rebuild
them:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DRESONANCE_TOOLS=ON
cmake --build build -j
./build/dump_plate_frames build/visuals
python tools/plot_visuals.py --raw build/visuals --wav docs/audio/demo_polyphony.wav --mid docs/audio/demo_polyphony.mid --out docs/visuals
```

---

## What is simulated

### Damped stiff plate / membrane

The 2D soundboard and gong integrate

$$
\frac{\partial^2 u}{\partial t^2}
 = c^2 \nabla^2 u - \kappa^2 \nabla^4 u
 - 2\sigma_0 \frac{\partial u}{\partial t}
 + 2\sigma_1 \frac{\partial}{\partial t}\nabla^2 u
 + F(x,y,t)
$$

on an isotropic grid.  The 5-point Laplacian and the 13-point biharmonic stencil
give the Chladni-like inharmonic partials; `sigma0` sets the global $T_{60}$ and
`sigma1` adds frequency-dependent material loss.  Clamped, simply supported and
free edges are supported.

### Nonlinear Kirchhoff-Carrier string

$$
\frac{\partial^2 u}{\partial t^2}
 = \left(c_0^2 + \frac{EA}{2\rho L}\int_0^L\left(\frac{\partial u}{\partial x}\right)^2 dx\right)
   \frac{\partial^2 u}{\partial x^2}
 - \kappa_s^2 \frac{\partial^4 u}{\partial x^4}
 - 2\sigma_0 \frac{\partial u}{\partial t}
$$

The stretching integral raises the tension during the attack, producing the
characteristic **pitch glide** that settles as the amplitude decays.  Excitation
supports a triangular pluck, a raised-cosine mallet strike and a stick-slip bow
friction model.  The string drives the wooden soundboard through its bridge
velocity.

### 3D room, radiation and binaural pickup

The plate velocity field is sent through a high-passed radiation bus into a
$32\times24\times20$ 3D FDTD room ($p_{tt}=c^2\nabla^2 p-2\sigma_0 p_t$) with
locally reacting walls.  Each face has a one-pole reflection filter, so high
frequencies are absorbed more than lows.  A virtual head inside the room is
rendered with Woodworth ITD (fractional delay), interaural level difference,
head-shadow low-pass and a pinna resonance.

### Real-time constraints

* The audio callback performs **no allocation, no locking and no syscalls**.
* UI events travel through a 256-slot cache-line-padded wait-free SPSC ring
  buffer.
* Grids are 32-byte aligned with a padded stride so AVX2 loads are cheap.
* Denormals are flushed on x86.
* The room runs at a decimated internal rate (2× at 48 kHz) with a CFL-checked
  time step.
* Free-plate edges use the natural Kirchhoff ghost conditions plus a thin lossy
  rim/corner pad (a physical mounting loss) to remove a weakly growing
  corner mode of the extrapolated biharmonic stencil.

---

## Polyphony and MIDI

The engine keeps four octave pools (A1–A5, 55–880 Hz), each with four
preallocated `StringNL` voices.  A note is assigned to the least-ringing voice
in its pool; when all four are held, the oldest voice is stolen.  Note-off
applies a per-step velocity damper, and the released tail still excites the
shared soundboard.  Every voice has its own binaural panner, while two
soundboard pickups and a two-microphone room pair add a decorrelated stereo
image.  The whole voice bank is allocated in `AudioEngine::init`, so the audio
callback remains allocation-free.

A Standard MIDI File reader (format 0/1, tempo map, running status, note
on/off, CC1 modulation, CC64 sustain, CC120/123 all-notes-off, pitch bend)
feeds the same lock-free command queue. The reader supports musical PPQN tempo maps and
[SMPTE time division](https://learn.microsoft.com/en-us/windows/win32/multimedia/timing-information)
at 24, 25, 29.97 (30 drop-frame) and 30 frames/s. SMPTE timestamps use the
fixed frame rate independently of tempo events. PPQN changes are stably
sorted and indexed with accumulated elapsed seconds, so each timestamp uses
a binary search instead of rescanning every previous tempo change. A
duplicate tick keeps the last tempo in the established track/event order;
the default before the first change is 500,000 µs per quarter. Notes,
controls, pitch bends and End of Track share that same index.
The latest End of Track
sets the musical duration, including trailing rests, before the renderer adds
its three-second decay tail.
Channel payload bytes must be seven-bit values, even in messages the
synthesizer ignores. Running status survives delta-times within a track,
but is cleared by meta and SysEx/escape events; bare system statuses are
rejected rather than misread as channel events. Unknown meta and
length-delimited SysEx payloads remain opaque. The parser rejects invalid
framing before replacing the previous successfully parsed file, following
the [Standard MIDI Files 1.0 specification](https://midi.org/standard-midi-files),
section “Track Chunks”.
The reader also walks the full chunk inventory, skipping complete unknown
chunks even after the last declared track and honouring extended header
lengths. It rejects truncated chunk headers/bodies, a second MThd, or a
track count that differs from the initial header. Opaque extension payloads
are not interpreted as events or nested chunks.
The same reader accepts legacy
[RIFF RMID](https://learn.microsoft.com/en-us/windows/win32/multimedia/media-control-interface--mci)
containers by content, not filename: an exact RIFF length and RMID form,
one top-level `data` chunk containing the SMF, complete little-endian
child lengths, and the alignment byte after every odd-sized RIFF child.
Only the declared data bytes enter the existing SMF parser; other
RIFF chunks (including embedded instrument data) remain opaque.
Duplicate or missing data, short child headers/bodies/padding and
trailing bytes outside the declared RIFF size are rejected before the
previous result is replaced. This is read-only import, not a DLS reader
or a change to the synthesizer.
The reader checks regular-file paths (including links to regular files)
and rejects embedded NULs. It validates the opened handle itself and
reads only its initially observed extent, accepting short positive
reads and requiring a clean one-byte EOF probe. On POSIX, the descriptor
is opened nonblocking so a replaced FIFO cannot stall before the kind
check; Windows uses a checked disk handle. Size and handle metadata are
compared before and after the read, and the handle is closed before
parsing. Failed reads leave the previous result intact. These are
best-effort checks of the opened object, not a file lock or an atomic
snapshot: the input file and path must still remain stable.
For container diagnostics, `resonance::inspect_midi_container`
returns a scalar `MidiContainerInfo` inventory from an exact read-only
span: SMF/RMID kind, embedded SMF offset/extent, format, declared track
count, raw and decoded time division, header extent, total track payload
bytes and counts of opaque SMF/RIFF chunks. It validates complete framing
and supported header fields without decoding any track events or
allocating an event list. A successful inspection is **not** proof that
event contents are valid. Both inspection and the full parser share
the same framing validation, and the full parser completes it before
growing its raw event/tempo vectors. Failed inspections leave the
previous inventory unchanged; the input must remain stable and no
references to it are retained.

For a path rather than an in-memory span, `resonance::inspect_midi_file`
uses the same checked regular-file snapshot as the full loader without
decoding tracks. The command-line version emits a single schema-1 JSON
object with the above scalar fields and `"events_validated":false`:

```bash
./build/resonance-fdtd --inspect-midi song.mid
```

It creates no output file, initializes no audio engine and does not
publish the path or event payload. Invalid framing, unreadable paths
or incorrect argument counts return 2 with a diagnostic on stderr and
no JSON on stdout. The framing-only CLI regression runs through CTest
when Python is available, or directly with
`python tools/test_midi_inspect.py ./build/resonance-fdtd`.


Embedding code that already owns SMF/RMID bytes can instead call
`resonance::parse_midi_bytes(std::span<const std::uint8_t>, MidiFile&)`
from `io/midi_file.hpp`. It parses exactly that immutable span (including
unaligned subspans), uses the same validation as the file loader, does
not access the filesystem or retain any references to the input, and
replaces the output only on successful parsing.

```bash
./build/resonance-fdtd --render-midi song.mid song.wav
```

On Windows, `--midi-input` opens the default WinMM MIDI input.  The callback
thread writes into a second single-producer queue, so the audio callback still
never locks or allocates.  Notes outside A1–A5 are octave-folded instead of
clamped.  The sustain pedal keeps released voices ringing until CC64 goes up;
re-striking a pedalled key reuses its voice.  Pitch bend (±2 semitones) and the
modulation wheel (CC1, 5.2 Hz vibrato) work in both the offline SMF renderer
and live MIDI input. They retune every held string by changing
`c0` in place, without resetting its state.  `--realtime` also maps keys `1`–`8`
to notes and `0` to all-notes-off.

The demo MIDI is generated by `tools/make_demo_midi.py`; the resulting
`docs/audio/demo_polyphony.wav` is an 11 s arrangement with 46 notes (92 note
events), 8 pedal CC events and a pitch-bend gesture in the last bar. The checked-in
WAV predates the End of Track fix; rendering the same MIDI now lasts 11.5 s,
including the final half-second rest.

---

## Numerical verification

### Analytical eigenfrequencies

A $1\,\mathrm{m}\times1\,\mathrm{m}$ simply supported membrane ($c=200$ m/s,
65×65 nodes) is struck and the field is projected onto each analytical mode
shape $\sin(m\pi x)\sin(n\pi y)$; each modal coordinate is FFT-analysed with
parabolic peak interpolation.  Point-microphone spectra mix degenerate modes and
bias naive peak picking, so the projection is essential.

| mode | analytical (Hz) | measured (Hz) | error |
|------|-----------------|---------------|-------|
| (1,1) | 141.4214 | 141.4551 | 0.0239 % |
| (1,2) | 223.6068 | 223.5850 | 0.0097 % |
| (2,2) | 282.8427 | 282.7401 | 0.0363 % |
| (1,3) | 316.2278 | 315.9584 | 0.0852 % |
| (2,3) | 360.5551 | 360.3156 | 0.0664 % |
| (1,4) | 412.3106 | 411.7176 | 0.1438 % |
| (3,3) | 424.2641 | 423.8883 | 0.0886 % |
| (2,4) | 447.2136 | 446.6836 | 0.1185 % |

The residual negative error is the expected numerical dispersion of the 5-point
Laplacian, which lowers the discrete frequency by an amount that grows with
$k h$.  The closed-form dispersion relation used to predict this is documented
in [docs/ACOUSTICS_MATH.md](docs/ACOUSTICS_MATH.md).

### Long-run stability

`test_cfl_stability` checks the von-Neumann amplification polynomial at the
worst-case eigenvalues, then runs 1,000,000 samples of the plate and the string
and 200,000 frames of the 3D room:

```
plate  : energy 9.82e-07 -> 5.28e-15, max|u| 1.77e-06
string : energy 2.05e+00 -> 1.15e-62, max|u| 3.96e-03
room   : energy 1.09e-09 -> 5.62e-37, max|p| 1.49e-18
```

No NaN/Inf, no growth, and the numerical energy decays monotonically over the
run.

### SIMD equivalence

The AVX2/FMA and scalar kernels agree to float reassociation error
($<10^{-5}$ relative for the Laplacian, $<10^{-3}$ for the raw 13-point
biharmonic because its fourth difference is scaled by $1/h^4$).

CI builds and runs the full suite and both demo renders on Ubuntu (AVX2),
macOS arm64 (NEON) and Windows x64 (MSVC + WinMM).

---

## Demo audio

`docs/audio/demo_gong_and_string.wav` — 6.4 s, 48 kHz, stereo, IEEE float32,
peak normalised to 0.90.

* nonlinear plucked string with pitch glide into a clamped wooden soundboard;
* bowed string gesture;
* two metallic free-edge plate strikes with evolving inharmonic partials;
* 3D room reverb and binaural head shadow.

Measured with `tools/analyze_wav.py`:

```
peak 0.900000, RMS -22.76 dBFS, DC 6.0e-06, stereo corr 0.619
gong section (2.45 s): centroid 596 Hz
  100-300 Hz 22.5% | 300-800 Hz 54.9% | 800-2000 Hz 21.7%
  partials: 252, 258, 334, 592, 686, 691, 885 Hz
```

`docs/audio/demo_polyphony.wav` — 11 s, 46 notes (92 note events) + 8 pedal CC + 3 pitch bends, 16-voice polyphony:

```
peak 0.900000, RMS -22.50 dBFS, stereo corr 0.886
centroid 706 Hz
  0-100 18.6% | 100-300 26.2% | 300-800 36.5% | 800-2000 10.1% | 2-5k 6.9%
```

The plate substep is now a single fused AVX2/NEON pass (Laplacian + biharmonic +
combine + force), **1.84× faster** than the previous three-pass version in a
controlled 59×59 benchmark.  Both demos render faster than real time on one
core: ≈4–5 s for the 6.4 s gong scene and ≈8 s for the 11 s polyphonic MIDI
(single thread, AVX2+FMA; timings vary with host load).

---

## Repository layout

```
include/dsp/        ring buffer, aligned grids + SIMD kernels, biquads, FFT
include/physics/    CFL helpers, plate, string, room
include/spatial/    binaural HRTF
include/io/         WAV writer, MIDI reader, lock-free audio engine
src/                implementations (AVX2/NEON + scalar fallbacks)
tests/              CFL, modal FFT, SIMD, queue, polyphony and MIDI parser
docs/               acoustics math, real-time DSP notes, engineering report, icon
docs/visuals/       generated GIF/PNG/SVG README figures
tools/              WAV analyser, demo MIDI and visualisation generators
```

## Build options

| option | default | meaning |
|--------|---------|---------|
| `RESONANCE_NATIVE` | `ON` | `-march=native` (disable for portable binaries) |
| `RESONANCE_WERROR` | `OFF` | warnings as errors |
| `RESONANCE_TOOLS` | `OFF` | build `dump_plate_frames` for the README figures |
| `BUILD_TESTING` | `ON` | build the CTest suite |

Requires CMake ≥ 3.20 and a C++20 compiler.  Tested with GCC 16.2 (MinGW-w64)
and CI on Linux/macOS.

## Known limitations

* The explicit biharmonic scheme is expensive for very stiff plates: the CFL
  spacing scales as $\sqrt{4\kappa\Delta t}$, so stiff gongs use coarser grids.
* The 3D room is intentionally compact (1.92 × 1.44 × 1.2 m); its modal density
  is low, hence the high-passed radiation bus and wall absorption.
* The free-edge boundary is the natural Kirchhoff condition with a thin lossy
  mounting rim; this is a deliberate stabilisation of the extrapolated
  biharmonic stencil.
* `--realtime` uses waveOut on Windows; other platforms should use the headless
  renderer.

## License

MIT — see [LICENSE](LICENSE).
