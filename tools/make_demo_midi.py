#!/usr/bin/env python3
"""Writes the polyphonic demo MIDI (format 0) used by RESONANCE-FDTD."""
import struct
from pathlib import Path

TPQ = 480
TEMPO_US = 500000  # 120 BPM
BARS = 4
PROGRESSION = [
    [57, 60, 64],  # Am
    [53, 57, 60],  # F
    [48, 52, 55],  # C
    [55, 59, 62],  # G
]
PATTERN = [0, 1, 2, 1, 2, 1, 0, 1]

events = [(0, 0, bytes([0xFF, 0x51, 0x03]) + TEMPO_US.to_bytes(3, "big"))]
events.append((0, 1, bytes([0xC0, 0x00])))


def note_on(tick, note, vel):
    events.append((tick, 2, bytes([0x90, note & 0x7F, vel & 0x7F])))


def note_off(tick, note):
    events.append((tick, 1, bytes([0x80, note & 0x7F, 0x40])))


def control(tick, controller, value):
    events.append((tick, 1, bytes([0xB0, controller & 0x7F, value & 0x7F])))


def pitch_bend(tick, semitones):
    value = max(0, min(16383, int(8192 + semitones / 2.0 * 8192)))
    events.append((tick, 1, bytes([0xE0, value & 0x7F, (value >> 7) & 0x7F])))


for bar, chord in enumerate(PROGRESSION[:BARS]):
    bar_tick = bar * 4 * TPQ
    control(bar_tick, 64, 127)
    control(bar_tick + 4 * TPQ - 30, 64, 0)
    bass = chord[0] - 12
    note_on(bar_tick, bass, 82)
    note_off(bar_tick + 4 * TPQ, bass)

    for i, idx in enumerate(PATTERN):
        tick = bar_tick + i * TPQ // 2
        note = chord[idx]
        if i == 6:
            note += 12
        vel = 70 + (i % 3) * 10 + (6 if bar % 2 else 0)
        note_on(tick, note, vel)
        note_off(tick + TPQ // 2 - 24, note)

    if bar % 2 == 0:
        for note in chord:
            note_on(bar_tick, note, 58)
            note_off(bar_tick + 2 * TPQ, note)

    high = chord[2] + 12
    note_on(bar_tick + 7 * TPQ // 2, high, 64)
    note_off(bar_tick + 4 * TPQ, high)

    if bar == 3:
        pitch_bend(bar_tick, 0.0)
        pitch_bend(bar_tick + TPQ, 2.0)
        pitch_bend(bar_tick + 2 * TPQ, 0.0)

end_tick = BARS * 4 * TPQ + TPQ
events.append((end_tick, 3, bytes([0xFF, 0x2F, 0x00])))
events.sort(key=lambda e: (e[0], e[1]))

track = bytearray()
last = 0
for tick, _, payload in events:
    delta = tick - last
    last = tick
    value = delta
    vlq = [value & 0x7F]
    value >>= 7
    while value:
        vlq.append((value & 0x7F) | 0x80)
        value >>= 7
    track.extend(reversed(vlq))
    track.extend(payload)

header = b"MThd" + struct.pack(">IHHH", 6, 0, 1, TPQ)
chunk = b"MTrk" + struct.pack(">I", len(track)) + bytes(track)
out = Path(__file__).resolve().parents[1] / "docs" / "audio" / "demo_polyphony.mid"
out.parent.mkdir(parents=True, exist_ok=True)
out.write_bytes(header + chunk)
print(f"wrote {out} ({len(header + chunk)} bytes, {last / TPQ * TEMPO_US / 1e6:.2f} s)")
