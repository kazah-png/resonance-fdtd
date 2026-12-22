#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Exercise the actual SMF renderer with independently generated CC1 files."""

import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

from analyze_wav import read_wav


def melody(depth, cancel=False):
    # Format 0, 100 ticks per quarter, default 120 BPM. One sustained
    # A4 note; change the wheel at 0.1 s, release the note at 0.6 s.
    track = bytearray((0, 0x90, 69, 100, 20, 0xB0, 1, depth))
    if cancel:
        # Same-tick messages must keep their order: cancel before rendering.
        track.extend((0, 0xB0, 1, 0))
    track.extend((100, 0x80, 69, 0, 0, 0xFF, 0x2F, 0))
    return (b"MThd" + struct.pack(">IHHH", 6, 0, 1, 100)
            + b"MTrk" + struct.pack(">I", len(track)) + track)


def render(exe, directory, name, depth, cancel=False):
    midi = directory / (name + ".mid")
    wav = directory / (name + ".wav")
    midi.write_bytes(melody(depth, cancel))
    subprocess.run([str(exe), "--render-midi", str(midi), str(wav)], check=True)
    rate, channels, left, right = read_wav(wav)
    if (rate, channels, len(left), len(right)) != (48000, 2, 172800, 172800):
        raise AssertionError(f"{name}: unexpected WAV dimensions")
    if not all(math.isfinite(x) and abs(x) <= 0.99 for x in left + right):
        raise AssertionError(f"{name}: non-finite or clipped samples")
    if max(map(abs, left)) < 0.01:
        raise AssertionError(f"{name}: silent render")
    return left, right


def shape_difference(a, b):
    # Independent peak normalization of entire output may change its scale.
    # Measure relative residual energy in the held-note interval after
    # removing a constant gain, so the test observes a waveform change.
    start, end = 9600, 24000
    a, b = a[start:end], b[start:end]
    aa = sum(x * x for x in a)
    bb = sum(y * y for y in b)
    if min(aa, bb) <= 0.0:
        raise AssertionError("silent held-note interval")
    ab = sum(x * y for x, y in zip(a, b))
    return math.sqrt(sum((x - ab / bb * y) ** 2 for x, y in zip(a, b)) / aa)


def main():
    if len(sys.argv) != 2:
        raise SystemExit("usage: test_midi_render.py <resonance-fdtd executable>")
    exe = Path(sys.argv[1]).resolve()
    with tempfile.TemporaryDirectory() as temp:
        directory = Path(temp)
        zero = render(exe, directory, "zero", 0)
        mid = render(exe, directory, "mid", 64)
        full = render(exe, directory, "full", 127)
        cancelled = render(exe, directory, "cancelled", 127, cancel=True)
    if cancelled != zero:
        raise AssertionError("same-tick CC1=0 did not cancel the depth")
    for first, second, label in ((zero, mid, "zero/64"),
                                 (mid, full, "64/127"),
                                 (zero, full, "zero/127")):
        difference = shape_difference(first[0], second[0])
        print(f"CC1 {label}: relative held-note waveform difference {difference:.6f}")
        if difference < 1e-3:
            raise AssertionError(f"CC1 {label}: wheel depth did not change waveform")


if __name__ == "__main__":
    main()
