// SPDX-License-Identifier: MIT
// Standard MIDI File parser checks: header, tempo map, note pairing, duration.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <vector>

#include "io/midi_file.hpp"

namespace {

int failures = 0;

void require(bool condition, const char* message) {
    if (!condition) {
        std::printf("[midi] FAIL: %s\n", message);
        ++failures;
    }
}

void put32(std::vector<std::uint8_t>& b, std::uint32_t v) {
    b.push_back(static_cast<std::uint8_t>(v >> 24));
    b.push_back(static_cast<std::uint8_t>(v >> 16));
    b.push_back(static_cast<std::uint8_t>(v >> 8));
    b.push_back(static_cast<std::uint8_t>(v));
}

}  // namespace

int main() {
    using namespace resonance;

    // Format 0, one track, 480 ticks/quarter, 500 ms per quarter.
    std::vector<std::uint8_t> track = {
        0x00, 0xFF, 0x51, 0x03, 0x07, 0xA1, 0x20,  // tempo 500000 us
        0x00, 0xB0, 0x40, 0x7F,                    // sustain on
        0x00, 0xE0, 0x00, 0x60,                    // pitch bend +1 st
        0x00, 0x90, 0x3C, 0x64,                    // note on 60
        0x83, 0x60, 0x80, 0x3C, 0x40,              // +480: note off 60
        0x00, 0xB0, 0x40, 0x00,                    // sustain off
        0x83, 0x60, 0x90, 0x40, 0x5A,              // +480: note on 64
        0x83, 0x60, 0x80, 0x40, 0x40,              // +480: note off 64
        0x00, 0xFF, 0x2F, 0x00                     // end of track
    };

    std::vector<std::uint8_t> bytes = {'M', 'T', 'h', 'd'};
    put32(bytes, 6);
    bytes.push_back(0x00);
    bytes.push_back(0x00);  // format 0
    bytes.push_back(0x00);
    bytes.push_back(0x01);  // one track
    bytes.push_back(0x01);
    bytes.push_back(0xE0);  // 480 tpq
    bytes.push_back('M');
    bytes.push_back('T');
    bytes.push_back('r');
    bytes.push_back('k');
    put32(bytes, static_cast<std::uint32_t>(track.size()));
    bytes.insert(bytes.end(), track.begin(), track.end());

    const auto path = std::filesystem::temp_directory_path() / "resonance_test.mid";
    {
        std::ofstream file(path, std::ios::binary | std::ios::trunc);
        file.write(reinterpret_cast<const char*>(bytes.data()),
                   static_cast<std::streamsize>(bytes.size()));
    }

    MidiFile midi;
    require(load_midi_file(path.string(), midi), "parser rejected a valid SMF");
    std::printf("[midi] format=%d tpq=%d events=%zu cc=%zu pb=%zu duration=%.3f s\n",
                midi.format, midi.ticks_per_quarter, midi.notes.size(),
                midi.controls.size(), midi.pitch_bends.size(), midi.duration);
    require(midi.format == 0, "format");
    require(midi.ticks_per_quarter == 480, "ticks per quarter");
    require(midi.notes.size() == 4, "note event count");
    require(midi.controls.size() == 2, "controller event count");
    require(midi.pitch_bends.size() == 1, "pitch bend count");
    require(std::abs(midi.duration - 1.5) < 1.0e-6, "duration");
    if (midi.pitch_bends.size() == 1) {
        require(std::abs(midi.pitch_bends[0].time) < 1.0e-6, "pitch bend time");
        require(std::abs(midi.pitch_bends[0].semitones - 1.0) < 1.0e-6,
                "pitch bend value");
    }
    if (midi.controls.size() == 2) {
        require(midi.controls[0].controller == 64 && midi.controls[0].value == 127,
                "sustain on event");
        require(midi.controls[1].controller == 64 && midi.controls[1].value == 0,
                "sustain off event");
        require(std::abs(midi.controls[0].time) < 1.0e-6, "sustain on time");
        require(std::abs(midi.controls[1].time - 0.5) < 1.0e-6, "sustain off time");
    }

    const double expected_times[4] = {0.0, 0.5, 1.0, 1.5};
    const int expected_notes[4] = {60, 60, 64, 64};
    const bool expected_on[4] = {true, false, true, false};
    for (int i = 0; i < 4 && i < static_cast<int>(midi.notes.size()); ++i) {
        const auto& e = midi.notes[static_cast<std::size_t>(i)];
        std::printf("[midi] #%d t=%.3f note=%d vel=%d on=%d\n", i, e.time, e.note,
                    e.velocity, static_cast<int>(e.on));
        require(std::abs(e.time - expected_times[i]) < 1.0e-6, "event time");
        require(e.note == expected_notes[i], "event note");
        require(e.on == expected_on[i], "event type");
    }

    require(!load_midi_file((path.parent_path() / "does_not_exist_1234.mid").string(),
                            midi),
            "missing file accepted");

    std::filesystem::remove(path);
    if (failures == 0) {
        std::printf("[midi] OK - SMF tempo map and note events verified\n");
    }
    return failures == 0 ? 0 : 1;
}
