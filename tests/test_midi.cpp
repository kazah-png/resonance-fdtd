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

void put_vlq(std::vector<std::uint8_t>& b, std::uint32_t v) {
    std::uint8_t reversed[4] = {static_cast<std::uint8_t>(v & 0x7Fu)};
    int n = 1;
    while ((v >>= 7) != 0) reversed[n++] = static_cast<std::uint8_t>((v & 0x7Fu) | 0x80u);
    while (n > 0) b.push_back(reversed[--n]);
}

std::vector<std::uint8_t> make_smf(
    std::uint16_t format, std::uint16_t division,
    const std::vector<std::vector<std::uint8_t>>& tracks) {
    std::vector<std::uint8_t> bytes = {'M', 'T', 'h', 'd'};
    put32(bytes, 6);
    bytes.insert(bytes.end(), {static_cast<std::uint8_t>(format >> 8),
                               static_cast<std::uint8_t>(format),
                               static_cast<std::uint8_t>(tracks.size() >> 8),
                               static_cast<std::uint8_t>(tracks.size()),
                               static_cast<std::uint8_t>(division >> 8),
                               static_cast<std::uint8_t>(division)});
    for (const auto& track : tracks) {
        bytes.insert(bytes.end(), {'M', 'T', 'r', 'k'});
        put32(bytes, static_cast<std::uint32_t>(track.size()));
        bytes.insert(bytes.end(), track.begin(), track.end());
    }
    return bytes;
}

bool load_bytes(const std::filesystem::path& path,
                const std::vector<std::uint8_t>& bytes, resonance::MidiFile& midi) {
    {
        std::ofstream file(path, std::ios::binary | std::ios::trunc);
        file.write(reinterpret_cast<const char*>(bytes.data()),
                   static_cast<std::streamsize>(bytes.size()));
        if (!file) return false;
    }
    return resonance::load_midi_file(path.string(), midi);
}

void test_smpte(const std::filesystem::path& path) {
    using namespace resonance;
    for (int code : {24, 25, 29, 30}) {
        // One nominal second, at 100 ticks/frame. Drop frame is 1001 ms.
        const std::uint32_t interval = static_cast<std::uint32_t>((code == 29 ? 30 : code) * 100);
        std::vector<std::uint8_t> track = {
            0, 0xFF, 0x51, 3, 0x0F, 0x42, 0x40,  // tempo 1000000, ignored for SMPTE
            0, 0x90, 60, 100
        };
        put_vlq(track, interval);
        track.insert(track.end(), {0x80, 60, 0, 0, 0xB0, 64, 127,
                                   0, 0xE0, 0, 0x60});
        put_vlq(track, interval);  // Preserve the second, silent interval.
        track.insert(track.end(), {0xFF, 0x2F, 0});
        const auto division = static_cast<std::uint16_t>(((256 - code) << 8) | 100);
        MidiFile midi;
        require(load_bytes(path, make_smf(0, division, {track}), midi), "SMPTE load");
        const double seconds = code == 29 ? 1.001 : 1.0;
        require(midi.ticks_per_quarter == 0 && midi.ticks_per_frame == 100,
                "SMPTE division fields");
        const double fps = code == 29 ? 30000.0 / 1001.0 : code;
        require(std::abs(midi.smpte_frames_per_second - fps) < 1e-10, "SMPTE frame rate");
        require(midi.notes.size() == 2 && midi.controls.size() == 1 &&
                    midi.pitch_bends.size() == 1, "SMPTE event counts");
        if (midi.notes.size() == 2 && midi.controls.size() == 1 && midi.pitch_bends.size() == 1) {
            require(std::abs(midi.notes.back().time - seconds) < 1e-8, "SMPTE note time");
            require(std::abs(midi.controls[0].time - seconds) < 1e-8, "SMPTE CC time");
            require(std::abs(midi.pitch_bends[0].time - seconds) < 1e-8, "SMPTE bend time");
        }
        require(std::abs(midi.duration - 2 * seconds) < 1e-8, "SMPTE trailing interval");
    }
}

void test_ppqn_end_tick_and_invalid_headers(const std::filesystem::path& path) {
    using namespace resonance;
    // Format 1: tempo doubles at tick 480; conductor ends at tick 1440.
    std::vector<std::uint8_t> conductor = {
        0, 0xFF, 0x51, 3, 0x07, 0xA1, 0x20,
        0x83, 0x60, 0xFF, 0x51, 3, 0x0F, 0x42, 0x40,
        0x87, 0x40, 0xFF, 0x2F, 0
    };
    std::vector<std::uint8_t> melody = {0, 0x90, 60, 100, 0x87, 0x40, 0x80, 60, 0,
                                         0, 0xFF, 0x2F, 0};
    MidiFile midi;
    const auto valid = make_smf(1, 480, {conductor, melody});
    require(load_bytes(path, valid, midi), "format 1 load");
    require(midi.ticks_per_quarter == 480 && midi.ticks_per_frame == 0, "PPQN fields");
    require(midi.notes.size() == 2, "format 1 note count");
    if (midi.notes.size() == 2) {
        require(std::abs(midi.notes.back().time - 1.5) < 1e-8, "PPQN tempo change");
    }
    require(std::abs(midi.duration - 2.5) < 1e-8, "conductor End of Track included");

    // A bad load does not partially replace the valid file's metadata or events.
    auto bad_count = valid;
    bad_count[11] = 3;
    auto bad_length = valid;
    bad_length[4] = bad_length[5] = bad_length[6] = bad_length[7] = 0xFF;
    for (const auto& invalid : {
            bad_count, bad_length, make_smf(2, 480, {melody}),
            make_smf(0, 480, {conductor, melody}),
            make_smf(0, 0, {melody}), make_smf(0, 0xE700, {melody}),
            make_smf(0, 0xE664, {melody}),     // unsupported -26 fps
            make_smf(0, 480, {{0, 0x90, 60, 100}}),  // no End of Track
            make_smf(0, 480, {{0, 0xFF, 0x2F, 1, 0}})}) {
        require(!load_bytes(path, invalid, midi), "malformed timing/track accepted");
        require(midi.format == 1 && midi.notes.size() == 2 &&
                    std::abs(midi.duration - 2.5) < 1e-8,
                "failed load changed previous result");
    }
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

    test_smpte(path);
    test_ppqn_end_tick_and_invalid_headers(path);
    std::filesystem::remove(path);
    if (failures == 0) {
        std::printf("[midi] OK - PPQN/SMPTE timing, channel events and track ends verified\n");
    }
    return failures == 0 ? 0 : 1;
}
