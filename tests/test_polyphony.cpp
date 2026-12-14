// SPDX-License-Identifier: MIT
// Polyphonic voice allocation, sustain pedal, damper and output checks.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "io/audio_engine.hpp"

namespace {

int failures = 0;

void require(bool condition, const char* message) {
    if (!condition) {
        std::printf("[poly] FAIL: %s\n", message);
        ++failures;
    }
}

double render_rms(resonance::AudioEngine& engine, int frames) {
    std::vector<float> left(static_cast<std::size_t>(frames));
    std::vector<float> right(static_cast<std::size_t>(frames));
    engine.process(left.data(), right.data(), frames);
    double sum = 0.0;
    for (float v : left) sum += static_cast<double>(v) * v;
    return std::sqrt(sum / static_cast<double>(frames) + 1e-30);
}

float render_peak(resonance::AudioEngine& engine, int frames) {
    std::vector<float> left(static_cast<std::size_t>(frames));
    std::vector<float> right(static_cast<std::size_t>(frames));
    engine.process(left.data(), right.data(), frames);
    float p = 0.0f;
    for (float v : left) p = std::max(p, std::abs(v));
    return p;
}

}  // namespace

int main() {
    using namespace resonance;

    AudioEngine engine;
    if (!engine.init(default_engine_config())) {
        std::printf("[poly] engine init failed\n");
        return 1;
    }

    Command c;
    c.type = Command::Type::NoteOn;
    c.b = 0.9f;
    const int chord[] = {60, 64, 67, 72};
    for (int note : chord) {
        c.a = static_cast<float>(note);
        engine.queue(c);
    }
    const double chord_rms = render_rms(engine, 48000);
    require(engine.held_notes() == 4, "four notes should be held");
    std::printf("[poly] chord held=%d rms=%.5f\n", engine.held_notes(), chord_rms);
    require(chord_rms > 1.0e-3, "chord is silent");

    c.type = Command::Type::NoteOff;
    for (int note : chord) {
        c.a = static_cast<float>(note);
        engine.queue(c);
    }
    const double released_rms = render_rms(engine, 48000);
    std::printf("[poly] after note-off held=%d rms=%.6f\n", engine.held_notes(),
                released_rms);
    require(engine.held_notes() == 0, "notes should be released");
    require(released_rms < chord_rms * 0.25, "damper did not reduce the level");

    // Eight notes inside one octave pool of four voices: stealing must keep the
    // held count at four.
    c.type = Command::Type::NoteOn;
    for (int note = 60; note <= 67; ++note) {
        c.a = static_cast<float>(note);
        engine.queue(c);
    }
    (void)render_rms(engine, 4096);
    std::printf("[poly] after 8-note steal held=%d\n", engine.held_notes());
    require(engine.held_notes() <= 4, "pool exceeded its voice count");

    c.type = Command::Type::AllNotesOff;
    engine.queue(c);
    (void)render_rms(engine, 1024);
    require(engine.held_notes() == 0, "all-notes-off failed");

    // Sustain pedal: note-off releases the key but the voice keeps ringing until
    // the pedal goes up.
    c.type = Command::Type::SustainOn;
    engine.queue(c);
    c.type = Command::Type::NoteOn;
    c.a = 60.0f;
    c.b = 0.9f;
    engine.queue(c);
    const double sustained_before = render_rms(engine, 24000);
    c.type = Command::Type::NoteOff;
    c.a = 60.0f;
    engine.queue(c);
    const double sustained_after = render_rms(engine, 24000);
    std::printf("[poly] sustain held=%d before=%.5f after-off=%.5f\n",
                engine.held_notes(), sustained_before, sustained_after);
    require(engine.held_notes() == 0, "sustained key should be released");
    require(sustained_after > sustained_before * 0.1,
            "sustain pedal did not hold the note");

    c.type = Command::Type::SustainOff;
    engine.queue(c);
    const double pedal_up = render_rms(engine, 24000);
    std::printf("[poly] after pedal-up rms=%.6f\n", pedal_up);
    require(sustained_after > pedal_up * 5.0, "sustain released too early");
    require(pedal_up < sustained_after * 0.25, "pedal-up did not damp the note");

    // Extreme notes are octave-folded into the instrument range.
    c.type = Command::Type::NoteOn;
    c.a = 127.0f;
    c.b = 1.0f;
    engine.queue(c);
    const float extreme_peak = render_peak(engine, 4096);
    std::printf("[poly] extreme note peak=%.4f held=%d\n", extreme_peak,
                engine.held_notes());
    require(std::isfinite(extreme_peak), "extreme note produced NaN/Inf");
    require(extreme_peak < 1.0f, "extreme note clipped");

    // The MIDI callback uses the second SPSC queue; exercise that path.
    c.type = Command::Type::AllNotesOff;
    engine.queue(c);
    (void)render_rms(engine, 1024);
    c.type = Command::Type::NoteOn;
    c.a = 60.0f;
    c.b = 0.8f;
    engine.queue_midi(c);
    (void)render_rms(engine, 4096);
    require(engine.held_notes() == 1, "queue_midi note was not applied");

    // Pitch bend ±2 st and modulation-wheel vibrato.
    c.type = Command::Type::PitchBend;
    c.a = 2.0f;
    engine.queue(c);
    c.type = Command::Type::Modulation;
    c.a = 0.7f;
    engine.queue(c);
    const float bend_peak = render_peak(engine, 24000);
    require(std::isfinite(bend_peak) && bend_peak < 1.0f,
            "pitch bend/modulation produced an invalid signal");
    c.type = Command::Type::PitchBend;
    c.a = 0.0f;
    engine.queue(c);
    c.type = Command::Type::Modulation;
    c.a = 0.0f;
    engine.queue(c);
    (void)render_rms(engine, 1024);

    if (failures == 0) {
        std::printf("[poly] OK - allocation, stealing, sustain, damper and output valid\n");
    }
    return failures == 0 ? 0 : 1;
}
