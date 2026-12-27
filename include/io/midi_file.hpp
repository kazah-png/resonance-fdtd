// SPDX-License-Identifier: MIT
// Standard MIDI File (SMF/RMID) reader: PPQN/SMPTE timing + channel events.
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
    int ticks_per_quarter = 480;  // 0 for SMPTE time division
    double duration = 0.0;
    std::vector<MidiNoteEvent> notes;
    std::vector<MidiControlEvent> controls;
    std::vector<MidiPitchEvent> pitch_bends;
    double smpte_frames_per_second = 0.0;  // 0 for PPQN
    int ticks_per_frame = 0;
};

// Returns false on unreadable/non-regular paths, malformed files or unsupported formats (only 0/1).
// The caller must keep the input file and path stable during import.
// PPQN tempo changes are indexed once; SMPTE ignores tempo events.
// Validate the complete chunk inventory; skip complete unknown chunks.
// Accept a RIFF RMID form with exactly one top-level data chunk containing SMF.
// Running status is local to channel-event sequences; meta/SysEx clears it.
// The output is replaced only after successful parsing.
bool load_midi_file(const std::string& path, MidiFile& out);

}  // namespace resonance
