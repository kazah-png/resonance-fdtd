#!/usr/bin/env python3
"""Builds the README visualisations from dumped solver data and the demo audio.

Dependencies: Pillow only (pure-Python FFT for the spectrogram).

    dump_plate_frames build/visuals
    python tools/plot_visuals.py --raw build/visuals \
        --wav docs/audio/demo_polyphony.wav \
        --mid docs/audio/demo_polyphony.mid \
        --out docs/visuals
"""
import argparse
import cmath
import math
import struct
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

# ---------------------------------------------------------------------------
# Fonts / colours
# ---------------------------------------------------------------------------
FONT_CANDIDATES = [
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    "/usr/share/fonts/dejavu/DejaVuSans.ttf",
    "/System/Library/Fonts/Supplemental/Arial.ttf",
    "C:/Windows/Fonts/segoeui.ttf",
    "DejaVuSans.ttf",
]
FONTB_CANDIDATES = [
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    "/usr/share/fonts/dejavu/DejaVuSans-Bold.ttf",
    "/System/Library/Fonts/Supplemental/Arial Bold.ttf",
    "C:/Windows/Fonts/segoeuib.ttf",
    "DejaVuSans-Bold.ttf",
]

BG = (5, 8, 12)
PANEL = (11, 17, 24)
GRID = (28, 43, 54)
TEXT = (220, 235, 245)
MUTED = (125, 150, 165)
CYAN = (45, 212, 238)
AMBER = (245, 158, 11)


def load_font(size, bold=False, override=None):
    if override:
        try:
            return ImageFont.truetype(override, size)
        except OSError:
            pass
    for path in FONTB_CANDIDATES if bold else FONT_CANDIDATES:
        try:
            return ImageFont.truetype(path, size)
        except OSError:
            continue
    return ImageFont.load_default()


def lerp(a, b, t):
    return tuple(int(a[i] + (b[i] - a[i]) * t) for i in range(3))


def cmap_div(v):
    """Diverging map: negative cyan, zero near-black, positive amber."""
    t = max(-1.0, min(1.0, v))
    if t < 0.0:
        return lerp((6, 10, 14), CYAN, (-t) ** 0.75)
    return lerp((6, 10, 14), AMBER, t ** 0.75)


HEAT_STOPS = [
    (0.00, (0, 0, 4)),
    (0.18, (40, 11, 84)),
    (0.38, (101, 21, 110)),
    (0.56, (159, 42, 99)),
    (0.70, (212, 72, 66)),
    (0.84, (245, 125, 21)),
    (0.94, (250, 193, 39)),
    (1.00, (252, 255, 164)),
]


def cmap_heat(t):
    t = max(0.0, min(1.0, t))
    for i in range(len(HEAT_STOPS) - 1):
        p0, c0 = HEAT_STOPS[i]
        p1, c1 = HEAT_STOPS[i + 1]
        if t <= p1:
            return lerp(c0, c1, (t - p0) / (p1 - p0 + 1e-12))
    return HEAT_STOPS[-1][1]


# ---------------------------------------------------------------------------
# Binary readers
# ---------------------------------------------------------------------------
def read_u32(f):
    return struct.unpack("<I", f.read(4))[0]


def read_frames(path):
    with open(path, "rb") as f:
        nx, ny, count = read_u32(f), read_u32(f), read_u32(f)
        frames = []
        n = nx * ny
        for _ in range(count):
            frames.append(list(struct.unpack("<%df" % n, f.read(n * 4))))
    return nx, ny, frames


def read_stills(path):
    with open(path, "rb") as f:
        nx, ny, count = read_u32(f), read_u32(f), read_u32(f)
        times = [struct.unpack("<f", f.read(4))[0] for _ in range(count)]
        n = nx * ny
        frames = [list(struct.unpack("<%df" % n, f.read(n * 4))) for _ in range(count)]
    return nx, ny, times, frames


def read_modes(path):
    with open(path, "rb") as f:
        nx, ny, count = read_u32(f), read_u32(f), read_u32(f)
        n = nx * ny
        modes = []
        for _ in range(count):
            m, k = read_u32(f), read_u32(f)
            fdtd = list(struct.unpack("<%df" % n, f.read(n * 4)))
            analytic = list(struct.unpack("<%df" % n, f.read(n * 4)))
            modes.append((m, k, fdtd, analytic))
    return nx, ny, modes


def read_wav(path):
    data = Path(path).read_bytes()
    pos, fmt, raw = 12, None, None
    while pos + 8 <= len(data):
        cid = data[pos : pos + 4]
        size = struct.unpack("<I", data[pos + 4 : pos + 8])[0]
        body = data[pos + 8 : pos + 8 + size]
        if cid == b"fmt ":
            fmt = struct.unpack("<HHIIHH", body[:16])
        elif cid == b"data":
            raw = body
        pos += 8 + size + (size & 1)
    tag, channels, rate, byte_rate, align, bits = fmt
    frames = len(raw) // align
    if tag == 3 and bits == 32:
        values = struct.unpack("<%df" % (frames * channels), raw[: frames * channels * 4])
    elif tag == 1 and bits == 16:
        values = [v / 32768.0 for v in struct.unpack("<%dh" % (frames * channels),
                                                      raw[: frames * channels * 2])]
    else:
        raise SystemExit("plot_visuals: only float32/16-bit PCM WAV is supported")
    mono = [sum(values[i : i + channels]) / channels
            for i in range(0, frames * channels, channels)]
    return rate, mono


# ---------------------------------------------------------------------------
# Tiny SMF reader (for the piano roll)
# ---------------------------------------------------------------------------
def read_midi(path):
    data = Path(path).read_bytes()
    pos = 8
    header_len = struct.unpack(">I", data[4:8])[0]
    tpq = struct.unpack(">H", data[12:14])[0]
    pos = 8 + header_len
    raw_notes, raw_cc, raw_pb, tempos = [], [], [], []

    def vlq(buf, p):
        v = 0
        while True:
            b = buf[p]
            p += 1
            v = (v << 7) | (b & 0x7F)
            if not (b & 0x80):
                return v, p

    while pos + 8 <= len(data):
        size = struct.unpack(">I", data[pos + 4 : pos + 8])[0]
        body = data[pos + 8 : pos + 8 + size]
        if data[pos : pos + 4] == b"MTrk":
            p, end, tick, running = 0, len(body), 0, 0
            while p < end:
                delta, p = vlq(body, p)
                tick += delta
                b = body[p]
                if b & 0x80:
                    status = b
                    p += 1
                    if status < 0xF0:
                        running = status
                else:
                    status = running
                if status == 0xFF:
                    typ = body[p]
                    p += 1
                    length, p = vlq(body, p)
                    if typ == 0x51 and length == 3:
                        us = (body[p] << 16) | (body[p + 1] << 8) | body[p + 2]
                        tempos.append((tick, us))
                    if typ == 0x2F:
                        break
                    p += length
                elif status in (0xF0, 0xF7):
                    length, p = vlq(body, p)
                    p += length
                else:
                    hi = status & 0xF0
                    if hi in (0xC0, 0xD0):
                        if p + 1 > len(body):
                            break
                        p += 1
                    else:
                        if p + 2 > len(body):
                            break
                        d1, d2 = body[p], body[p + 1]
                        p += 2
                        if hi == 0x90 and d2 > 0:
                            raw_notes.append((tick, d1, d2, True))
                        elif hi in (0x80, 0x90):
                            raw_notes.append((tick, d1, d2, False))
                        elif hi == 0xB0:
                            raw_cc.append((tick, d1, d2))
                        elif hi == 0xE0:
                            value = (d2 << 7) | d1
                            raw_pb.append((tick, (value - 8192) / 8192.0 * 2.0))
        pos += 8 + size

    tempos.sort()
    if not tempos or tempos[0][0] > 0:
        tempos.insert(0, (0, 500000))

    def seconds(tick):
        last, us, total = 0, 500000, 0.0
        for t, u in tempos:
            if t > tick:
                break
            total += (t - last) * us / 1e6 / tpq
            last, us = t, u
        return total + (tick - last) * us / 1e6 / tpq

    active, notes = {}, []
    for tick, note, vel, on in sorted(raw_notes, key=lambda e: (e[0], e[3])):
        if on:
            active.setdefault(note, []).append((seconds(tick), vel))
        elif active.get(note):
            start, v = active[note].pop(0)
            notes.append((start, seconds(tick), note, v))

    pedals, pedal_start = [], None
    for tick, cc, value in sorted(raw_cc):
        if cc == 64:
            t = seconds(tick)
            if value >= 64 and pedal_start is None:
                pedal_start = t
            elif value < 64 and pedal_start is not None:
                pedals.append((pedal_start, t))
                pedal_start = None
    bends = [(seconds(t), v) for t, v in sorted(raw_pb)]
    duration = max([n[1] for n in notes] + [p[1] for p in pedals] + [b[0] for b in bends] +
                   [0.0])
    return notes, pedals, bends, duration


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def percentile(values, q):
    if not values:
        return 0.0
    ordered = sorted(abs(v) for v in values)
    return ordered[min(len(ordered) - 1, int(q * (len(ordered) - 1)))]


def field_image(nx, ny, frame, scale, size):
    pixels = []
    for j in range(ny):
        for i in range(nx):
            v = frame[j * nx + i] / scale if scale > 0 else 0.0
            pixels.append(cmap_div(v))
    img = Image.new("RGB", (nx, ny))
    img.putdata(pixels)
    return img.resize((size, size), Image.BICUBIC)


def frame_label(draw, xy, text, font):
    draw.text(xy, text, font=font, fill=TEXT)


# ---------------------------------------------------------------------------
# Plots
# ---------------------------------------------------------------------------
def plot_gong_gif(raw_dir, out_dir, fps=20, size=360):
    nx, ny, frames = read_frames(raw_dir / "gong_frames.bin")
    font = load_font(15)
    small = load_font(12)
    rendered = []
    for index, frame in enumerate(frames):
        scale = percentile(frame, 0.99) or 1.0
        field = field_image(nx, ny, frame, scale, size)
        card = Image.new("RGB", (size + 40, size + 64), BG)
        card.paste(field, (20, 12))
        draw = ImageDraw.Draw(card)
        draw.rectangle([20, 12, 20 + size, 12 + size], outline=(24, 60, 74))
        t_ms = (index + 1) * 320 / 48.0
        draw.text((22, size + 24), f"t = {t_ms:5.1f} ms", font=font, fill=AMBER)
        draw.text((size - 88, size + 24), "RESONANCE-FDTD", font=small, fill=MUTED)
        rendered.append(card.convert("P", palette=Image.ADAPTIVE, colors=128))
    out = out_dir / "gong_wave.gif"
    rendered[0].save(out, save_all=True, append_images=rendered[1:],
                     duration=int(1000 / fps), loop=0, optimize=True)
    print(f"wrote {out} ({out.stat().st_size / 1e6:.2f} MB)")


def plot_gong_stills(raw_dir, out_dir):
    nx, ny, times, frames = read_stills(raw_dir / "gong_stills.bin")
    panel, gap, top = 360, 22, 92
    cols = 3
    rows = 2
    width = cols * panel + (cols + 1) * gap
    height = top + rows * (panel + 34) + 78
    canvas = Image.new("RGB", (width, height), BG)
    draw = ImageDraw.Draw(canvas)
    title = load_font(26, bold=True)
    label = load_font(17)
    small = load_font(13)
    draw.text((gap, 24), "Free-edge gong plate — displacement field (FDTD)",
              font=title, fill=TEXT)
    draw.text((gap, 58), "struck at (0.38, 0.42); per-frame 99th-percentile scale",
              font=small, fill=MUTED)
    for index, (t, frame) in enumerate(zip(times, frames)):
        row, col = divmod(index, cols)
        x = gap + col * (panel + gap)
        y = top + row * (panel + 34)
        scale = percentile(frame, 0.99) or 1.0
        canvas.paste(field_image(nx, ny, frame, scale, panel), (x, y))
        draw.rectangle([x, y, x + panel, y + panel], outline=(24, 60, 74))
        draw.text((x, y + panel + 8), f"t = {t:g} ms", font=label, fill=AMBER)
    # colour bar
    bar_y = height - 46
    bar_x = gap
    bar_w = width - 2 * gap
    pixels = [cmap_div(-1.0 + 2.0 * i / (bar_w - 1)) for i in range(bar_w)]
    bar = Image.new("RGB", (bar_w, 12))
    bar.putdata(pixels)
    canvas.paste(bar, (bar_x, bar_y))
    draw.text((bar_x, bar_y - 18), "− displacement  /  + displacement", font=small,
              fill=MUTED)
    out = out_dir / "gong_stills.png"
    canvas.save(out, optimize=True)
    print(f"wrote {out}")


def plot_modes(raw_dir, out_dir):
    nx, ny, modes = read_modes(raw_dir / "modes.bin")
    panel, gap, top = 270, 20, 110
    cols, rows = 4, 2
    width = cols * panel + (cols + 1) * gap + 74
    height = top + rows * (panel + 48) + 40
    canvas = Image.new("RGB", (width, height), BG)
    draw = ImageDraw.Draw(canvas)
    title = load_font(25, bold=True)
    label = load_font(15)
    small = load_font(12)
    draw.text((gap, 20), "FDTD mode shapes vs analytic sin(mπx) sin(nπy)",
              font=title, fill=TEXT)
    draw.text((gap, 52), "65×65 simply-supported membrane, c = 200 m/s, κ = 0",
              font=small, fill=MUTED)
    draw.text((10, top + panel // 2 - 8), "FDTD", font=label, fill=CYAN)
    draw.text((10, top + panel + 48 + panel // 2 - 8), "analytic", font=label, fill=AMBER)
    for index, (m, n, fdtd, analytic) in enumerate(modes):
        col = index
        scale = max(max(abs(v) for v in fdtd), max(abs(v) for v in analytic), 1e-9)
        err = math.sqrt(sum((a - b) ** 2 for a, b in zip(fdtd, analytic)) /
                        (sum(b * b for b in analytic) + 1e-30))
        f = 0.5 * 200.0 * math.sqrt(m * m + n * n)
        x = 74 + gap + col * (panel + gap)
        for row, data in enumerate((fdtd, analytic)):
            y = top + row * (panel + 48)
            canvas.paste(field_image(nx, ny, data, scale, panel), (x, y))
            draw.rectangle([x, y, x + panel, y + panel], outline=(24, 60, 74))
        draw.text((x, top + panel + 8), f"({m},{n})  {f:.1f} Hz", font=label, fill=TEXT)
        draw.text((x, top + panel + 27), f"err {100 * err:.3f} %", font=small, fill=MUTED)
    out = out_dir / "modal_shapes.png"
    canvas.save(out, optimize=True)
    print(f"wrote {out}")


# --- spectrogram -----------------------------------------------------------
def make_fft(n):
    cos = [math.cos(2 * math.pi * i / n) for i in range(n // 2)]
    sin = [math.sin(2 * math.pi * i / n) for i in range(n // 2)]
    bits = n.bit_length() - 1
    rev = [0] * n
    for i in range(n):
        r = 0
        for b in range(bits):
            if i & (1 << b):
                r |= 1 << (bits - 1 - b)
        rev[i] = r
    return rev, cos, sin


def fft_fixed(a, rev, cos, sin):
    n = len(a)
    for i in range(n):
        j = rev[i]
        if i < j:
            a[i], a[j] = a[j], a[i]
    length = 2
    while length <= n:
        half = length // 2
        step = n // length
        for base in range(0, n, length):
            for k in range(half):
                wr, wi = cos[k * step], -sin[k * step]
                u = a[base + k]
                v = a[base + k + half] * complex(wr, wi)
                a[base + k] = u + v
                a[base + k + half] = u - v
        length *= 2


def plot_spectrogram(wav_path, out_dir):
    rate, mono = read_wav(wav_path)
    # Trim the silent tail so the figure uses the musical duration.
    last = len(mono) - 1
    while last > 0 and abs(mono[last]) < 1.0e-4:
        last -= 1
    mono = mono[: min(len(mono), last + int(0.25 * rate))]
    n_fft, hop = 1024, 512
    rev, cos, sin = make_fft(n_fft)
    window = [0.5 - 0.5 * math.cos(2 * math.pi * i / (n_fft - 1))
              for i in range(n_fft)]
    frames = max(1, (len(mono) - n_fft) // hop)
    specs, env_lo, env_hi = [], [], []
    for f in range(frames):
        start = f * hop
        block = mono[start : start + n_fft]
        env_lo.append(min(block))
        env_hi.append(max(block))
        a = [complex(block[i] * window[i], 0.0) for i in range(n_fft)]
        fft_fixed(a, rev, cos, sin)
        specs.append([abs(a[i]) for i in range(n_fft // 2)])
    peak = max(max(s) for s in specs) + 1e-30
    wave_peak = max(max(abs(v) for v in env_lo), max(abs(v) for v in env_hi), 1e-12)

    fmin, fmax = 40.0, 12000.0
    height = 480
    mapping = []
    for y in range(height):
        f = fmin * (fmax / fmin) ** (1.0 - y / (height - 1))
        bin_f = f * n_fft / rate
        i0 = min(n_fft // 2 - 2, int(bin_f))
        frac = bin_f - i0
        mapping.append((i0, frac))

    small = Image.new("RGB", (frames, height))
    pixels = []
    for spec in specs:
        for i0, frac in mapping:
            mag = spec[i0] * (1 - frac) + spec[i0 + 1] * frac
            db = 20 * math.log10(mag / peak + 1e-12)
            pixels.append(cmap_heat((db + 80.0) / 80.0))
    small.putdata(pixels)
    spec_img = small.resize((1360, height), Image.BICUBIC)

    width, top = 1500, 92
    canvas = Image.new("RGB", (width, top + 110 + height + 54), BG)
    draw = ImageDraw.Draw(canvas)
    title = load_font(24, bold=True)
    small_f = load_font(12)
    label = load_font(13)
    draw.text((74, 20), "demo_polyphony.wav — waveform and spectrogram", font=title,
              fill=TEXT)
    draw.text((74, 52), "16 voices, 46 notes (92 events), 8 pedal CC, 3 pitch-bends",
              font=small_f, fill=MUTED)

    # waveform
    wave_y, wave_h = top, 86
    draw.rectangle([74, wave_y, 74 + 1360, wave_y + wave_h], fill=PANEL)
    upper, lower = [], []
    for i in range(len(env_lo)):
        x = 74 + (1360 * i / max(1, len(env_lo) - 1))
        mid = wave_y + wave_h / 2
        upper.append((x, mid - (env_hi[i] / wave_peak) * (wave_h / 2 - 6)))
        lower.append((x, mid - (env_lo[i] / wave_peak) * (wave_h / 2 - 6)))
    draw.polygon(upper + lower[::-1], fill=(245, 158, 11, 255))

    spec_y = wave_y + wave_h + 18
    canvas.paste(spec_img, (74, spec_y))
    draw.rectangle([74, spec_y, 74 + 1360, spec_y + height], outline=(24, 60, 74))

    # frequency ticks
    for f in (50, 100, 200, 500, 1000, 2000, 5000, 10000):
        y = spec_y + (1.0 - math.log(f / fmin) / math.log(fmax / fmin)) * (height - 1)
        draw.line([(60, y), (74, y)], fill=MUTED)
        text = f"{f // 1000}k" if f >= 1000 else str(f)
        draw.text((16, y - 7), text, font=small_f, fill=MUTED)
    # time ticks
    duration = len(mono) / rate
    for second in range(0, int(duration) + 1):
        x = 74 + 1360 * second / duration
        draw.line([(x, spec_y + height), (x, spec_y + height + 5)], fill=MUTED)
        draw.text((x - 4, spec_y + height + 10), f"{second}", font=small_f, fill=MUTED)
    draw.text((74, spec_y + height + 28), "time (s)", font=label, fill=MUTED)
    draw.text((16, spec_y + height + 28), "dB", font=label, fill=MUTED)
    out = out_dir / "demo_spectrogram.png"
    canvas.save(out, optimize=True)
    print(f"wrote {out}")


def plot_piano_roll(mid_path, out_dir):
    notes, pedals, bends, duration = read_midi(mid_path)
    width, height = 1500, 650
    left, right, top, bottom = 86, 1440, 88, 470
    canvas = Image.new("RGB", (width, height), BG)
    draw = ImageDraw.Draw(canvas)
    title = load_font(24, bold=True)
    label = load_font(13)
    small = load_font(11)
    draw.text((left, 20), "demo_polyphony.mid — piano roll", font=title, fill=TEXT)
    draw.text((left, 52),
              f"{len(notes)} notes · {len(pedals)} pedal intervals · {len(bends)} pitch-bends",
              font=small, fill=MUTED)

    lo, hi = 33, 81
    def y_of(note):
        return bottom - (note - lo + 0.5) / (hi - lo + 1) * (bottom - top)

    # octave lines
    for note in range(36, 85, 12):
        if not (lo <= note <= hi):
            continue
        y = y_of(note)
        draw.line([(left, y), (right, y)], fill=GRID)
        draw.text((left - 34, y - 7), f"C{note // 12 - 1}", font=small, fill=MUTED)
    # beat grid (120 BPM -> 0.5 s)
    beat = 0.0
    while beat <= duration:
        x = left + (right - left) * beat / duration
        draw.line([(x, top), (x, bottom)], fill=(18, 28, 36))
        beat += 0.5
    for second in range(0, int(duration) + 1):
        x = left + (right - left) * second / duration
        draw.line([(x, bottom), (x, bottom + 5)], fill=MUTED)
        draw.text((x - 3, bottom + 10), f"{second}", font=small, fill=MUTED)

    # pedal bands
    for a, b in pedals:
        x0 = left + (right - left) * a / duration
        x1 = left + (right - left) * b / duration
        draw.rectangle([x0, bottom + 34, x1, bottom + 52], fill=(90, 58, 12))

    # notes, colour by velocity
    for start, end, note, vel in notes:
        x0 = left + (right - left) * start / duration
        x1 = max(x0 + 3, left + (right - left) * end / duration)
        y = y_of(note)
        t = vel / 127.0
        colour = lerp(CYAN, AMBER, t ** 0.8)
        draw.rounded_rectangle([x0, y - 3, x1, y + 3], radius=2, fill=colour)

    # pitch bend
    by0, by1 = bottom + 76, height - 28
    draw.line([(left, (by0 + by1) / 2), (right, (by0 + by1) / 2)], fill=GRID)
    points = [(left, (by0 + by1) / 2)]
    for t, semi in bends:
        x = left + (right - left) * t / duration
        y = (by0 + by1) / 2 - semi / 2.0 * (by1 - by0) / 2
        points.append((x, y))
    if len(points) > 1:
        draw.line(points, fill=CYAN, width=2)
    draw.text((left, by0 - 16), "pitch bend (±2 st)", font=small, fill=MUTED)
    draw.text((left, bottom + 34), "pedal", font=small, fill=MUTED)
    draw.text((right - 30, bottom + 10), "s", font=small, fill=MUTED)

    out = out_dir / "demo_piano_roll.png"
    canvas.save(out, optimize=True)
    print(f"wrote {out}")


# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--raw", default="build/visuals")
    parser.add_argument("--wav", default="docs/audio/demo_polyphony.wav")
    parser.add_argument("--mid", default="docs/audio/demo_polyphony.mid")
    parser.add_argument("--out", default="docs/visuals")
    parser.add_argument("--font", default=None)
    parser.add_argument("--font-bold", default=None)
    args = parser.parse_args()

    raw = Path(args.raw)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    global load_font
    base_load = load_font

    def load_font_with_override(size, bold=False, override=None):
        return base_load(size, bold, args.font_bold if bold else args.font)

    load_font = load_font_with_override

    plot_gong_gif(raw, out)
    plot_gong_stills(raw, out)
    plot_modes(raw, out)
    plot_spectrogram(Path(args.wav), out)
    plot_piano_roll(Path(args.mid), out)


if __name__ == "__main__":
    main()
