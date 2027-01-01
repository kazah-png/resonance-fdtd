// SPDX-License-Identifier: MIT
// Standard MIDI File (SMF/RMID) reader: PPQN/SMPTE timing + channel events.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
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

// Framing-only metadata; offsets refer to the supplied outer byte span.
// No event payload, borrowed reference or file handle is retained.
struct MidiContainerInfo {
    bool rmid = false;
    std::uint16_t format = 0;
    std::uint16_t track_count = 0;
    std::uint16_t division = 0;
    std::uint32_t header_payload_bytes = 0;
    std::size_t smf_offset = 0;
    std::size_t smf_bytes = 0;
    std::size_t track_payload_bytes = 0;
    std::size_t opaque_smf_chunks = 0;
    std::size_t opaque_riff_chunks = 0;
    int ticks_per_quarter = 0;
    int ticks_per_frame = 0;
    double smpte_frames_per_second = 0.0;

    bool operator==(const MidiContainerInfo&) const = default;
};

// Inspect an exact SMF/RMID span without interpreting MTrk events or
// allocating an event list. Validates the wrapper, supported header/time
// division and complete declared chunk inventory. An accepted framing
// does NOT imply valid event content; use parse_midi_bytes for that.
// Input must remain stable; failure leaves the output unchanged.
bool inspect_midi_container(std::span<const std::uint8_t> bytes,
                            MidiContainerInfo& out);

// Read the observed complete regular-file extent using the same snapshot
// checks as load_midi_file, then inspect framing only. No event decoding or
// retained bytes/handle; failure leaves the output unchanged.
bool inspect_midi_file(const std::string& path, MidiContainerInfo& out);

// Parse exactly the supplied read-only bytes; no file access or borrowed output.
// Returns false on malformed data or unsupported formats (only 0/1).
// The caller must keep the supplied byte span stable during the call.
// PPQN tempo changes are indexed once; SMPTE ignores tempo events.
// Validate the complete chunk inventory; skip complete unknown chunks.
// Accept a RIFF RMID form with exactly one top-level data chunk containing SMF.
// Running status is local to channel-event sequences; meta/SysEx clears it.
// The output is replaced only after successful parsing.
bool parse_midi_bytes(std::span<const std::uint8_t> bytes, MidiFile& out);

// Read the observed extent of one opened regular file, require clean EOF and
// check handle metadata before delegating to parse_midi_bytes.
// These checks are best effort; the caller must keep the file and path stable.
// Returns false on unreadable paths, read errors or invalid data; out is unchanged.
bool load_midi_file(const std::string& path, MidiFile& out);

}  // namespace resonance
