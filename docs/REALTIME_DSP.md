# Real-time DSP engineering notes

The audio path is designed so that the callback never allocates, never locks and
never performs a syscall.  This document describes the mechanisms and the
places where that contract could be broken.

---

## 1. Threading model

```
UI / scheduler thread                 audio thread
----------------------                ------------
Command (trivially copyable)  --->    SpscRingBuffer<Command, 256> (UI)
Command (MIDI callback)       --->    SpscRingBuffer<Command, 256> (MIDI)
                                      pops both queues once per frame
                                      strings -> soundboard -> room -> binaural
                                      writes left[] / right[] in place
```

Each queue has exactly one producer and one consumer.  In `--realtime` mode the
Windows message loop (keyboard) is the producer and the waveOut fill loop is the
consumer.  In `--render-demo` the scheduler runs in the same thread as the
engine, but still goes through the same queue, so the real-time path is
exercised.

### SPSC ring buffer

* `std::atomic<std::size_t>` write/read indices, each on its own 64-byte cache
  line (`alignas(64)`).
* Producer: `write.load(relaxed)`, `read.load(acquire)`, store payload, then
  `write.store(release)`.
* Consumer: `read.load(relaxed)`, `write.load(acquire)`, load payload, then
  `read.store(release)`.
* Capacity is a power of two (256 commands); the modulo is a mask.
* The payload must be trivially copyable; `Command` is a 1-byte enum plus four
  floats.

The 3,000,000-message stress test crosses thread boundaries with sequence
numbers and checksum payloads, and verifies overflow/underflow semantics.

### Command set

| command | fields |
|---------|--------|
| `StrikeGong` | x, y, force, duration ms |
| `StrikeBoard` | x, y, force, duration ms |
| `PluckString` | position, amplitude |
| `BowString` | position, speed, force, duration ms |
| `Retune` | fundamental Hz |
| `Azimuth` | degrees |
| `Reset` | — |
| `SetMasterGain` | gain |
| `SustainOn` / `SustainOff` | — |
| `PitchBend` | semitones (−2..+2) |
| `Modulation` | depth 0..1 |

Commands are applied at the start of a frame (or at a 64-frame block boundary
during offline rendering), which is sample-accurate enough for percussion
gestures and keeps the hot loop branch-free in the common case.

### Voice allocation

`NoteOn` selects one of four preallocated voices in the matching octave pool
(least residual amplitude, then oldest), retunes it by changing `c0`, resets its
state and plucks it.  No allocation or growth occurs.  `NoteOff` sets a damper
coefficient that is applied as a velocity loss per step; the released voice
keeps running until it is stolen, and its bridge velocity continues to excite
the shared soundboard.  `AllNotesOff` damps every held note.

With the sustain pedal down, `NoteOff` only marks the voice `pending_release`;
the string keeps ringing until `SustainOff`, which applies the damper to every
pending voice.  Re-striking a pedalled key reuses that voice instead of
allocating a duplicate.  Notes outside the A1–A5 range are octave-folded, so
arbitrary MIDI files keep their pitch class.

### Expression: pitch bend and modulation

Pitch bend shifts every held voice (and the lead string) by retuning `c0` in
place, so the string state is preserved and the pitch glides without a
retrigger.  The modulation wheel sets a depth for a 5.2 Hz, ±0.15-semitone
vibrato.  The LFO is advanced per sample but the voices are retuned every 32
samples (1.5 kHz control rate), which keeps the cost negligible. Both the
live WinMM callback and the SMF renderer translate CC1 values 0–127 to
depth 0–1. In the file renderer the commands retain their event times and
same-controller order, using the existing 64-sample scheduling blocks.
`tools/test_midi_render.py` generates MIDI files independently and compares
rendered held-note waveforms at depths 0, 64 and 127; a same-tick reset to
zero must match the zero-depth render.

### Fused plate substep

`plate_step2d` computes the 5-point Laplacian, the optional 13-point
biharmonic, the leapfrog combine and the external force in one pass.  It reads
`u`, `u_prev`, `lap_prev` and `force`, and writes `u_next` and the new
Laplacian in a single sweep.  The biharmonic is a compile-time template
parameter, so a κ=0 membrane skips its extra loads.  Measured on a 59×59 grid:
0.092 s → 0.050 s for 20,000 steps (1.84×).  The modal and CFL results are
bit-identical to the three-pass version.

### Live MIDI input (Windows)

`--midi-input` opens the default WinMM `midiIn` device with a function
callback.  The callback runs on a system thread and only calls
`AudioEngine::queue_midi`, i.e. a wait-free push into the second SPSC queue.
Note on/off, CC64 (sustain), CC1 (modulation), CC120/123 and pitch bend are
translated; aftertouch and other controllers are ignored.  No allocation, mutex or file I/O occurs on the
MIDI callback thread.

---

## 2. Allocation policy

All grids, filter states, delay lines and the command queue are allocated in
`AudioEngine::init` / `configure`.  The callback only:

* pops commands,
* calls `step()` on preallocated grids,
* performs arithmetic and writes to the caller's buffers.

`std::vector` is used inside the string and room **configuration** only.  No
container grows during `process`.  `std::function` is not used in the callback.
No `new`, `malloc`, `mutex`, `fstream`, `printf` or OS call occurs in
`AudioEngine::process`.

The only platform call in the real-time path is the waveOut driver reading the
prepared buffers; the fill loop calls `Sleep(2)` only when no buffer is ready.

---

## 3. Memory layout and SIMD

`SimdGrid2D` / `SimdGrid3D`:

* base pointer allocated with 32-byte alignment (`std::aligned_alloc` on
  POSIX, `_aligned_malloc` on Windows),
* row stride padded to a multiple of 8 floats (32 bytes) so every row start is
  aligned and AVX2 does not split cache lines,
* `pad` ghost cells on each side (2 for the 13-point stencil, 1 for the room),
* logical node `(i,j)` lives at `row(j)[i]`, where `row(j)` already includes the
  vertical and horizontal padding.  `row[-1]`, `row[nx]` are valid ghost cells.

The kernels are compiled three times:

```
#if defined(__AVX2__)     -> 8-wide _mm256_* + FMA
#elif defined(__ARM_NEON) -> 4-wide float32x4_t + vmlaq_n_f32
#else                     -> scalar reference
#endif
```

The AVX2 loop processes 8 columns per iteration with unaligned loads (rows are
aligned, but the `i-1` / `i+1` accesses are not) and a scalar tail.  The FMA
helpers fall back to `mul + add` if `__FMA__` is not defined.

Kernels:

* `laplacian2d` — 5-point,
* `biharmonic2d` — 13-point,
* `plate_combine` — the 6-array update,
* `laplacian3d` — 7-point,
* `room_combine` — the 4-array update.

`test_simd_kernels` compares every vector kernel against the scalar reference on
random smooth fields, including the padding.

`RESONANCE_NATIVE=OFF` still builds and runs correctly; it simply selects the
scalar path.

---

## 4. Denormals and numerical hygiene

On x86 the engine sets FTZ/DAZ (`_mm_setcsr(_mm_getcsr() | 0x8040)`) in
`enable_denormal_flush()`.  A decaying gong tail of several minutes otherwise
lands in denormal range and can cost an order of magnitude in CPU time.

Every output sample is checked with `std::isfinite` before the soft clipper; a
non-finite value is replaced by zero instead of poisoning the output buffer.

The soft clipper is a Padé approximation of tanh,

$$
\mathrm{clip}(x)=\frac{x(27+x^2)}{27+9x^2},\qquad |x|\le3,
$$

which maps ±3 to ±1 and is monotone and cheap.

---

## 5. Real-time backend (Windows)

`--realtime` uses `waveOut` with:

* 16-bit PCM, 2 channels, 48 kHz,
* 4 buffers of 512 frames (42 ms total latency),
* `CALLBACK_NULL`, polled from the main loop,
* `WHDR_DONE` polling with `Sleep(2)` when no buffer is ready,
* keyboard control (`g`, `p`, `b`, `a`/`d`, `r`, `q`) through `_kbhit`.

The demo schedule is also played automatically, so the mode is immediately
audible.  On non-Windows platforms the flag prints a headless message; the
engine itself is platform-neutral.

Offline rendering uses the same `process()` function, a 64-frame block schedule
and a second pass that normalises the peak to 0.9 and applies a 20 ms fade-out.
No dither is applied because the demo is 32-bit float; the 24-bit writer rounds
and clamps.

---

## 6. Performance envelope

Default demo patch on an Intel i5-12400F (6 cores, but the engine is single
threaded), GCC 16.2, `-O3 -march=native`:

| stage | grid | cost |
|-------|------|------|
| gong plate | 49×49, free | 5-point + 13-point + combine, every sample |
| soundboard | 49×37, clamped | 5-point + 13-point + combine, every sample |
| lead string | 129 nodes | 3-point + 5-point, every sample |
| polyphonic bank | 4×(129+65+33+17) nodes | 16 voices, every sample |
| room | 32×24×20 | 7-point, every 3 frames |
| binaural | 1 master + 16 voice panners | delay reads + filters |

The 6.4 s gong demo renders in ≈4–5 s wall time and the 11 s, 16-voice MIDI
demo in ≈8 s on this host (load-dependent).  The plate substep is a single
fused pass: Laplacian + biharmonic + combine + force, 1.84× faster than the
previous three-pass version on a 59×59 grid.  The voice bank costs well under
10 % of the budget.  Ideas for further gains:

1. fuse the Laplacian and biharmonic loops to halve memory traffic,
2. run the soundboard at half rate (its highest meaningful modes are below
   2 kHz),
3. process the plate and room on separate threads with a lock-free barrier
   (the current engine is deliberately single-threaded for determinism).

---

## 7. Safety checklist

- [x] No allocation in `process()`
- [x] No mutex / condition variable
- [x] No syscall in `process()`
- [x] Lock-free SPSC command queue
- [x] 32-byte aligned grids, padded strides
- [x] Scalar fallback for non-AVX2/NEON CPUs
- [x] Denormal flush on x86
- [x] Non-finite guard and soft clip
- [x] CFL check at configure time, automatic coarsening
- [x] Long-run stability tests (10^6 samples)
