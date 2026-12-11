#!/usr/bin/env python3
"""Minimal RIFF/WAVE inspector used by the CI demo check.

Supports IEEE float32 and 16/24-bit PCM.  Prints peak/RMS levels, per-second
RMS, stereo correlation and a coarse spectral summary (Hann-windowed FFT).
"""
import cmath
import math
import struct
import sys


def read_wav(path):
    data = open(path, "rb").read()
    if data[:4] != b"RIFF" or data[8:12] != b"WAVE":
        raise SystemExit(f"{path}: not a RIFF/WAVE file")
    pos = 12
    fmt = None
    raw = None
    while pos + 8 <= len(data):
        cid = data[pos : pos + 4]
        size = struct.unpack("<I", data[pos + 4 : pos + 8])[0]
        body = data[pos + 8 : pos + 8 + size]
        if cid == b"fmt ":
            tag, channels, rate, _, align, bits = struct.unpack("<HHIIHH", body[:16])
            fmt = (tag, channels, rate, align, bits)
        elif cid == b"data":
            raw = body
        pos += 8 + size + (size & 1)
    if fmt is None or raw is None:
        raise SystemExit(f"{path}: missing fmt/data chunk")
    tag, channels, rate, align, bits = fmt
    frames = len(raw) // align
    samples = []
    if tag == 3 and bits == 32:
        n = frames * channels
        samples = list(struct.unpack("<%df" % n, raw[: n * 4]))
    elif tag == 1 and bits == 16:
        n = frames * channels
        samples = [v / 32768.0 for v in struct.unpack("<%dh" % n, raw[: n * 2])]
    elif tag == 1 and bits == 24:
        for i in range(frames * channels):
            b = raw[i * 3 : i * 3 + 3]
            v = b[0] | (b[1] << 8) | (b[2] << 16)
            if v & 0x800000:
                v -= 0x1000000
            samples.append(v / 8388608.0)
    else:
        raise SystemExit(f"{path}: unsupported format tag={tag} bits={bits}")
    left = samples[0::channels]
    right = samples[1::channels] if channels > 1 else left
    return rate, channels, left, right


def fft(a):
    n = len(a)
    j = 0
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            a[i], a[j] = a[j], a[i]
    length = 2
    while length <= n:
        wm = cmath.exp(-2j * math.pi / length)
        for base in range(0, n, length):
            w = 1.0
            for k in range(length // 2):
                u = a[base + k]
                v = a[base + k + length // 2] * w
                a[base + k] = u + v
                a[base + k + length // 2] = u - v
                w *= wm
        length *= 2


def main():
    if len(sys.argv) < 2:
        raise SystemExit("usage: analyze_wav.py <file.wav> [time_seconds]")
    path = sys.argv[1]
    rate, channels, left, right = read_wav(path)
    frames = len(left)
    peak = max(max(abs(v) for v in left), max(abs(v) for v in right))
    rms = math.sqrt(sum(v * v for v in left) / max(1, frames) + 1e-30)
    dc = sum(left) / max(1, frames)
    finite = all(math.isfinite(v) for v in left[::97])
    corr_num = sum(left[i] * right[i] for i in range(0, frames, 7))
    corr_l = sum(left[i] * left[i] for i in range(0, frames, 7))
    corr_r = sum(right[i] * right[i] for i in range(0, frames, 7))
    corr = corr_num / math.sqrt(corr_l * corr_r + 1e-30)

    print(f"file      : {path}")
    print(f"format    : {channels} ch, {rate} Hz, {frames} frames, {frames / rate:.3f} s")
    print(f"peak      : {peak:.6f}")
    print(f"rms       : {20 * math.log10(rms + 1e-30):.2f} dBFS")
    print(f"dc offset : {dc:.3e}   finite={finite}   stereo corr={corr:.3f}")
    print("per-second RMS (dBFS):")
    for second in range(int(frames / rate) + 1):
        a = second * rate
        b = min(frames, (second + 1) * rate)
        if a >= b:
            break
        r = math.sqrt(sum(left[i] * left[i] for i in range(a, b)) / (b - a) + 1e-30)
        print(f"  {second:2d}s  {20 * math.log10(r + 1e-30):7.1f}")

    t0 = float(sys.argv[2]) if len(sys.argv) > 2 else min(2.5, max(0.0, frames / rate - 0.2))
    n = 8192
    start = int(t0 * rate)
    if start + n > frames:
        start = max(0, frames - n)
    mono = [0.5 * (left[start + i] + right[start + i]) for i in range(n)]
    for i in range(n):
        mono[i] *= 0.5 - 0.5 * math.cos(2 * math.pi * i / (n - 1))
    spectrum = [complex(v, 0.0) for v in mono]
    fft(spectrum)
    mag = [abs(spectrum[i]) for i in range(n // 2)]
    total = sum(mag) + 1e-30
    centroid = sum(i * rate / n * mag[i] for i in range(len(mag))) / total
    bands = [(0, 100), (100, 300), (300, 800), (800, 2000), (2000, 5000), (5000, 12000)]
    print(f"spectrum  : {t0:.2f} s, centroid {centroid:.0f} Hz")
    for lo, hi in bands:
        energy = sum(mag[int(lo * n / rate) : int(hi * n / rate)]) / total * 100.0
        print(f"  {lo:5d}-{hi:5d} Hz : {energy:5.1f}%")
    top = sorted(range(3, len(mag) - 1), key=lambda i: mag[i], reverse=True)[:8]
    print("  peaks (Hz): " + ", ".join(f"{i * rate / n:.1f}" for i in top))

    if not finite:
        raise SystemExit("non-finite samples detected")
    if peak > 0.99:
        raise SystemExit("clipping detected")


if __name__ == "__main__":
    main()
