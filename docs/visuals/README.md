# Visual demos

Figures generated from the actual solver and demo data (no mock-ups).

| file | what it shows |
|------|----------------|
| `gong_wave.gif` | 72 displacement frames of the free-edge gong plate, 0.48 s of simulated time at ~7.5× slow motion |
| `gong_stills.png` | six snapshots at 4, 12, 30, 80, 200 and 500 ms |
| `modal_shapes.png` | 65×65 simply-supported FDTD modes versus `sin(mπx) sin(nπy)` |
| `demo_piano_roll.png` | 46 notes, 4 pedal intervals and the pitch-bend gesture of `demo_polyphony.mid` |
| `demo_spectrogram.png` | waveform and log-frequency spectrogram of `demo_polyphony.wav` |
| `architecture.svg` | engine/queue/room/binaural signal flow |

## Regeneration

```bash
# 1. Build the frame dumper and the solver
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
      -DRESONANCE_NATIVE=ON -DRESONANCE_TOOLS=ON
cmake --build build -j

# 2. Dump raw plate fields
./build/dump_plate_frames build/visuals

# 3. Render GIF/PNG with Pillow (pure-Python FFT for the spectrogram)
python tools/plot_visuals.py \
    --raw build/visuals \
    --wav docs/audio/demo_polyphony.wav \
    --mid docs/audio/demo_polyphony.mid \
    --out docs/visuals
```

`plot_visuals.py` accepts `--font` / `--font-bold` to point at a TTF if the
system does not provide DejaVu Sans.
