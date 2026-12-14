// SPDX-License-Identifier: MIT
// Minimal Standard MIDI File (SMF) reader: tempo map + note on/off events.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace resonance {

struct MidiNoteEvent {
    double time = 0.0;  // seconds from the start of the file
    int note = 0;       // MIDI note number
    int velocity = 0;   // 1..127
    bool on = false;
};

struct MidiControlEvent {
    double time = 0.0;
    int controller = 0;
    int value = 0;
};

struct MidiPitchEvent {
    double time = 0.0;
    double semitones = 0.0;  // -2..+2 by default
};

struct MidiFile {
    int format = 0;
    int ticks_per_quarter = 480;
    double duration = 0.0;
    std::vector<MidiNoteEvent> notes;
    std::vector<MidiControlEvent> controls;
    std::vector<MidiPitchEvent> pitch_bends;
};

// Returns false on malformed files or unsupported SMPTE time division.
bool load_midi_file(const std::string& path, MidiFile& out);

}  // namespace resonance
