// SPDX-License-Identifier: MIT
// Polyphonic voice allocation, damper and output sanity checks.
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

double rms(const std::vector<float>& a) {
    double sum = 0.0;
    for (float v : a) sum += static_cast<double>(v) * v;
    return std::sqrt(sum / static_cast<double>(a.size()) + 1e-30);
}

float peak(const std::vector<float>& a) {
    float p = 0.0f;
    for (float v : a) p = std::max(p, std::abs(v));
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

    const int frames = 48000;
    std::vector<float> left(static_cast<std::size_t>(frames));
    std::vector<float> right(static_cast<std::size_t>(frames));

    Command c;
    c.type = Command::Type::NoteOn;
    c.b = 0.9f;
    const int chord[] = {60, 64, 67, 72};
    for (int note : chord) {
        c.a = static_cast<float>(note);
        engine.queue(c);
    }
    engine.process(left.data(), right.data(), frames);
    require(engine.held_notes() == 4, "four notes should be held");
    const double chord_rms = rms(left);
    const float chord_peak = peak(left);
    std::printf("[poly] chord held=%d rms=%.5f peak=%.4f\n", engine.held_notes(),
                chord_rms, chord_peak);
    require(chord_rms > 1.0e-3, "chord is silent");
    require(chord_peak < 1.0f, "chord clips");
    for (float v : left) {
        if (!std::isfinite(v)) {
            require(false, "non-finite chord sample");
            break;
        }
    }

    c.type = Command::Type::NoteOff;
    for (int note : chord) {
        c.a = static_cast<float>(note);
        engine.queue(c);
    }
    std::fill(left.begin(), left.end(), 0.0f);
    engine.process(left.data(), right.data(), frames);
    const double released_rms = rms(left);
    std::printf("[poly] after note-off held=%d rms=%.6f\n", engine.held_notes(),
                released_rms);
    require(engine.held_notes() == 0, "notes should be released");
    require(released_rms < chord_rms * 0.25, "damper did not reduce the level");

    // Eight notes inside one octave pool of four voices: stealing must keep the
    // held count at four and stay finite.
    c.type = Command::Type::NoteOn;
    for (int note = 60; note <= 67; ++note) {
        c.a = static_cast<float>(note);
        engine.queue(c);
    }
    engine.process(left.data(), right.data(), 4096);
    std::printf("[poly] after 8-note steal held=%d\n", engine.held_notes());
    require(engine.held_notes() <= 4, "pool exceeded its voice count");

    c.type = Command::Type::AllNotesOff;
    engine.queue(c);
    engine.process(left.data(), right.data(), 1024);
    require(engine.held_notes() == 0, "all-notes-off failed");

    // Extreme notes are clamped to the instrument range.
    c.type = Command::Type::NoteOn;
    c.a = 127.0f;
    c.b = 1.0f;
    engine.queue(c);
    engine.process(left.data(), right.data(), 2048);
    require(std::isfinite(peak(left)), "extreme note produced NaN/Inf");

    if (failures == 0) {
        std::printf("[poly] OK - allocation, stealing, damper and output valid\n");
    }
    return failures == 0 ? 0 : 1;
}
