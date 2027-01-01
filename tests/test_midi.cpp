// SPDX-License-Identifier: MIT
// Standard MIDI File parser checks: header, tempo map, note pairing, duration.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <span>
#include <vector>

#include "io/midi_file.hpp"
#include "../src/midi_read.hpp"
#ifndef _WIN32
#include <sys/stat.h>
#endif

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

void append_tempo(std::vector<std::uint8_t>& track, std::uint32_t delta,
                  std::uint32_t us) {
    put_vlq(track, delta);
    track.insert(track.end(), {0xFF, 0x51, 3,
                               static_cast<std::uint8_t>(us >> 16),
                               static_cast<std::uint8_t>(us >> 8),
                               static_cast<std::uint8_t>(us)});
}

void test_tempo_index(const std::filesystem::path& path) {
    using namespace resonance;
    constexpr std::uint32_t count = 32768;
    constexpr std::uint32_t tpq = 997;
    constexpr std::uint32_t stride = 9;
    constexpr double denominator = 1000000.0 * tpq;
    std::vector<std::uint8_t> conductor;
    std::vector<std::uint8_t> control = {0, 0xB0, 1, 0};
    std::vector<std::uint64_t> at_boundary = {0};
    std::vector<std::uint64_t> after_boundary;
    std::uint64_t tick_us = 0;
    std::uint32_t previous = 500000;
    // The oracle accumulates integer tick*microsecond products, independent
    // of the parser's floating point segment arithmetic.
    for (std::uint32_t n = 0; n < count; ++n) {
        const std::uint32_t elapsed = n == 0 ? 3 : stride;
        tick_us += static_cast<std::uint64_t>(elapsed) * previous;
        std::uint32_t next = 250000 + (n * 17u) % 700001;
        append_tempo(conductor, elapsed, next);
        if (n % 7 == 0) {
            // Last tempo at a duplicate tick governs the following interval.
            next += 137;
            append_tempo(conductor, 0, next);
        }
        put_vlq(control, n == 0 ? 3 : stride - 1);
        control.insert(control.end(), {0xB0, 1, static_cast<std::uint8_t>(n % 128)});
        put_vlq(control, 1);
        control.insert(control.end(), {0xE0, 0, 64});
        at_boundary.push_back(tick_us);
        after_boundary.push_back(tick_us + next);
        previous = next;
    }
    put_vlq(conductor, 20);  // latest track end is beyond the last event
    conductor.insert(conductor.end(), {0xFF, 0x2F, 0});
    control.insert(control.end(), {0, 0xFF, 0x2F, 0});
    MidiFile midi;
    require(load_bytes(path, make_smf(1, tpq, {conductor, control}), midi),
            "large tempo index load");
    require(midi.controls.size() == at_boundary.size() &&
                midi.pitch_bends.size() == after_boundary.size() && midi.notes.empty(),
            "large tempo index counts");
    if (midi.controls.size() == at_boundary.size() &&
        midi.pitch_bends.size() == after_boundary.size()) {
        for (std::size_t n = 0; n < at_boundary.size(); ++n) {
            require(std::abs(midi.controls[n].time -
                             static_cast<double>(at_boundary[n]) / denominator) < 1e-8,
                    "indexed CC at exact tempo boundary");
        }
        for (std::size_t n = 0; n < after_boundary.size(); ++n) {
            require(std::abs(midi.pitch_bends[n].time -
                             static_cast<double>(after_boundary[n]) / denominator) < 1e-8,
                    "indexed bend inside tempo interval");
        }
    }
    require(std::abs(midi.duration -
                     static_cast<double>(tick_us + 20u * previous) / denominator) < 1e-8,
            "indexed End of Track beyond last event");

    // Preserve the established stable order of same-tick tempo entries
    // across tracks, including before the first change and at the change.
    std::vector<std::uint8_t> first;
    append_tempo(first, 4, 600000);
    append_tempo(first, 0, 700000);
    first.insert(first.end(), {8, 0xFF, 0x2F, 0});
    std::vector<std::uint8_t> second = {0, 0xB0, 1, 1, 3, 0xB0, 1, 2};
    append_tempo(second, 1, 800000);
    second.insert(second.end(), {0, 0xB0, 1, 3, 1, 0xB0, 1, 4,
                                 0, 0xB0, 1, 5, 0, 0xFF, 0x2F, 0});
    require(load_bytes(path, make_smf(1, 100, {first, second}), midi),
            "same-tick cross-track tempo index load");
    require(midi.controls.size() == 5, "same-tick controls retained");
    if (midi.controls.size() == 5) {
        const double expected[] = {0.0, 0.015, 0.020, 0.028, 0.028};
        for (std::size_t n = 0; n < 5; ++n) {
            require(midi.controls[n].value == static_cast<int>(n+1) &&
                        std::abs(midi.controls[n].time - expected[n]) < 1e-10,
                    "same-tick stable order or tempo value");
        }
    }
    require(std::abs(midi.duration - 0.084) < 1e-10, "duplicate tempo duration");
}

void test_event_framing(const std::filesystem::path& path) {
    using namespace resonance;
    // Running status crosses delta-times, but a new status is mandatory
    // after a meta or SysEx event. Even ignored channel messages must
    // consume the correct one- or two-byte payload.
    const std::vector<std::uint8_t> good = {
        0, 0x92, 60, 127,
        0x83, 0x60, 60, 0,                          // running note-off
        0, 0xC2, 1, 0, 127,                        // program, running program
        0, 0xD2, 0, 0, 127,                        // pressure, running pressure
        0, 0xA2, 60, 12, 0, 60, 13,                // poly pressure (ignored)
        0, 0xB2, 1, 64, 0x83, 0x60, 1, 0,          // running CC
        0, 0xE2, 0, 0, 0, 127, 127,                // running pitch
        0, 0xFF, 0x7F, 4, 0x01, 0x80, 0xFF, 0x00, // opaque meta payload
        0, 0xF0, 2, 0x7D, 0xF7,                    // complete SysEx
        0, 0xF7, 3, 0xF8, 0xF1, 0x12,              // opaque escape payload
        0, 0x82, 61, 64,
        0, 62, 64,                                 // running explicit note-off
        0, 0x92, 63, 1,
        0x83, 0x60, 63, 0,
        0, 0xFF, 0x2F, 0
    };
    MidiFile midi;
    require(load_bytes(path, make_smf(0, 480, {good}), midi),
            "valid running/meta/SysEx framing");
    require(midi.notes.size() == 6 && midi.controls.size() == 2 &&
                midi.pitch_bends.size() == 2, "framed event counts");
    if (midi.notes.size() == 6 && midi.controls.size() == 2 && midi.pitch_bends.size() == 2) {
        const int notes[] = {60, 60, 61, 62, 63, 63};
        const double times[] = {0, 0.5, 1.0, 1.0, 1.0, 1.5};
        for (std::size_t n = 0; n < 6; ++n) {
            require(midi.notes[n].note == notes[n] &&
                        std::abs(midi.notes[n].time - times[n]) < 1e-8,
                    "framed note value/time");
        }
        require(midi.controls[0].value == 64 && midi.controls[1].value == 0 &&
                    std::abs(midi.controls[1].time - 1.0) < 1e-8,
                "running CC values/time");
        require(midi.pitch_bends[0].semitones == -2.0 &&
                    std::abs(midi.pitch_bends[1].semitones -
                             (8191.0 / 8192.0 * 2.0)) < 1e-8,
                "running pitch data bounds");
    }
    const auto preserved = [&] {
        return midi.format == 0 && midi.ticks_per_quarter == 480 &&
               midi.notes.size() == 6 && midi.controls.size() == 2 &&
               midi.pitch_bends.size() == 2 && std::abs(midi.duration - 1.5) < 1e-8 &&
               midi.notes.front().note == 60 && midi.controls.front().value == 64 &&
               midi.pitch_bends.front().semitones == -2.0;
    };
    const auto reject = [&](std::vector<std::uint8_t> track, const char* message) {
        require(load_bytes(path, make_smf(0, 480, {good}), midi), "restore valid framing");
        track.insert(track.end(), {0, 0xFF, 0x2F, 0});
        require(!load_bytes(path, make_smf(0, 480, {track}), midi), message);
        require(preserved(), "failed event load changed previous result");
    };

    for (const auto& event : std::vector<std::vector<std::uint8_t>>{
             {0, 0xFF, 1, 0}, {0, 0xF0, 2, 0x7D, 0xF7}, {0, 0xF7, 1, 0xF8}}) {
        std::vector<std::uint8_t> track = {0, 0x90, 60, 100};
        track.insert(track.end(), event.begin(), event.end());
        track.insert(track.end(), {0, 61, 100});    // stale running status
        reject(track, "running status survived non-channel event");
    }
    for (int type = 0x80; type <= 0xE0; type += 0x10) {
        for (int channel = 0; channel < 16; ++channel) {
            const auto status = static_cast<std::uint8_t>(type + channel);
            const bool short_event = type == 0xC0 || type == 0xD0;
            std::vector<std::uint8_t> first = {0, status, 0x80};
            if (!short_event) first.push_back(1);
            reject(first, "status byte used as first channel data byte");
            if (!short_event) {
                reject({0, status, 1, 0xFF}, "status byte used as second channel data byte");
                reject({0, status, 1, 2, 0, 3, 0x90},
                       "invalid second data byte under running status");
            }
        }
    }
    for (int status = 0xF1; status <= 0xFE; ++status) {
        if (status == 0xF7) continue;
        reject({0, static_cast<std::uint8_t>(status), 1, 2},
               "bare system status treated as channel event");
    }
    reject({0, 0xFF, 0x80, 0}, "invalid meta-event type");
    reject({0, 60, 100}, "running status without initial channel event");
    // A channel status does not carry across MTrk chunks.
    require(!load_bytes(path, make_smf(1, 480, {
                {0, 0x90, 60, 100, 0, 0xFF, 0x2F, 0},
                {0, 61, 100, 0, 0xFF, 0x2F, 0}}), midi), "cross-track running status");
    require(preserved(), "cross-track rejection changed previous result");
}


void test_chunk_inventory(const std::filesystem::path& path) {
    using namespace resonance;
    using Bytes = std::vector<std::uint8_t>;
    const Bytes cc = {0, 0xB0, 1, 37, 0x83, 0x60, 0xFF, 0x2F, 0};
    const Bytes bend = {0x83, 0x60, 0xE0, 0, 0x60, 0x83, 0x60, 0xFF, 0x2F, 0};
    const auto chunk = [](const char* type, const Bytes& payload) {
        Bytes bytes = {static_cast<std::uint8_t>(type[0]),
                       static_cast<std::uint8_t>(type[1]),
                       static_cast<std::uint8_t>(type[2]),
                       static_cast<std::uint8_t>(type[3])};
        put32(bytes, static_cast<std::uint32_t>(payload.size()));
        bytes.insert(bytes.end(), payload.begin(), payload.end());
        return bytes;
    };
    const auto append = [](Bytes& bytes, const Bytes& more) {
        bytes.insert(bytes.end(), more.begin(), more.end());
    };
    const auto track_a = chunk("MTrk", cc);
    const auto track_b = chunk("MTrk", bend);
    const auto header = [&](int format, int count, std::size_t extra) {
        Bytes payload = {0, static_cast<std::uint8_t>(format), 0,
                         static_cast<std::uint8_t>(count), 1, 0xE0};
        payload.insert(payload.end(), extra, 0xFF);
        return chunk("MThd", payload);
    };
    const auto same_events = [](const MidiFile& midi, int format) {
        if (midi.format != format || midi.ticks_per_quarter != 480 ||
            midi.ticks_per_frame != 0 || midi.smpte_frames_per_second != 0.0 ||
            !midi.notes.empty() || midi.controls.size() != 1 ||
            midi.pitch_bends.size() != static_cast<std::size_t>(format)) {
            return false;
        }
        const auto& c = midi.controls[0];
        if (c.time != 0.0 || c.controller != 1 || c.value != 37) return false;
        if (format == 1) {
            const auto& b = midi.pitch_bends[0];
            return b.time == 0.5 && b.semitones == 1.0 && midi.duration == 1.0;
        }
        return midi.duration == 0.5;
    };
    // Unknown chunk payloads can contain apparent track/header markers:
    // only the declared length advances the parser, including odd lengths.
    const Bytes opaque = {'M', 'T', 'r', 'k', 0, 0, 0, 0,
                          'M', 'T', 'h', 'd', 0xFF, 0x80, 0, 0x2F, 0};
    MidiFile midi;
    for (int format : {0, 1}) {
        for (std::size_t extra : {0u, 1u, 9u}) {
            for (std::size_t size : {0u, 1u, 7u, 8u, 17u, 257u}) {
                Bytes payload;
                for (std::size_t i = 0; i < size; ++i) {
                    payload.push_back(opaque[i % opaque.size()]);
                }
                const auto alien = chunk("xtra", payload);
                const int tracks = format + 1;
                // All subsets of the positions before, between and after tracks.
                for (unsigned mask = 0; mask < (1u << (tracks + 1)); ++mask) {
                    auto bytes = header(format, tracks, extra);
                    for (int i = 0; i <= tracks; ++i) {
                        if ((mask & (1u << i)) != 0u) append(bytes, alien);
                        if (i == 0) append(bytes, track_a);
                        if (i == 1 && format == 1) append(bytes, track_b);
                    }
                    require(load_bytes(path, bytes, midi), "valid chunk inventory rejected");
                    require(same_events(midi, format), "opaque chunk changed parsed events");
                }
            }
        }
    }

    auto base = header(1, 2, 0);
    append(base, track_a);
    const auto between = base.size();
    append(base, track_b);
    require(load_bytes(path, base, midi), "restore valid chunk inventory");
    // Use the canonical parsed object as a sentinel. Every rejected file
    // must leave its metadata, controller, bend and duration intact.
    int rejected = 0;
    const auto reject = [&](Bytes bytes) {
        ++rejected;
        require(load_bytes(path, base, midi), "restore sentinel before rejected inventory");
        require(!load_bytes(path, bytes, midi), "malformed chunk inventory accepted");
        require(same_events(midi, 1), "failed chunk load changed previous result");
    };
    for (std::size_t position : {std::size_t{14}, between, base.size()}) {
        for (const auto& addition : {track_a, track_b, header(1, 2, 0),
                                     header(0, 1, 9)}) {
            auto bytes = base;
            bytes.insert(bytes.begin() + static_cast<std::ptrdiff_t>(position),
                         addition.begin(), addition.end());
            reject(bytes);
        }
    }
    // A final incomplete header or body was previously ignored once
    // the declared track count was reached.
    const auto alien = chunk("xtra", opaque);
    for (std::size_t length = 1; length < alien.size(); ++length) {
        auto bytes = base;
        bytes.insert(bytes.end(), alien.begin(),
                     alien.begin() + static_cast<std::ptrdiff_t>(length));
        reject(bytes);
    }
    // Check overlong sizes before, between and after tracks, including
    // the largest unsigned chunk length. No allocation uses that length.
    for (std::size_t position : {std::size_t{14}, between, base.size()}) {
        for (std::uint32_t len : {0xFFFFFFFFu, 0x80000000u, 0x10000u}) {
            auto bytes = base;
            Bytes overlong = {'x', 't', 'r', 'a'};
            put32(overlong, len);
            bytes.insert(bytes.begin() + static_cast<std::ptrdiff_t>(position),
                         overlong.begin(), overlong.end());
            reject(bytes);
        }
    }
    for (int count : {1, 3, 255}) {
        auto bytes = base;
        bytes[11] = static_cast<std::uint8_t>(count);
        reject(bytes);
    }
    // Format zero must not silently accept a second track.
    auto format_zero = header(0, 1, 0);
    append(format_zero, track_a);
    append(format_zero, track_b);
    reject(format_zero);
    std::printf("[midi] chunk inventory: 216 valid layouts, %d invalid layouts\n", rejected);
}

// RIFF lengths are little-endian and alignment belongs to the wrapper,
// not the embedded big-endian SMF. These fixtures contain only timing,
// controller and pitch metadata (no musical note events).
void put_le32(std::vector<std::uint8_t>& bytes, std::uint32_t value) {
    for (unsigned shift : {0u, 8u, 16u, 24u}) {
        bytes.push_back(static_cast<std::uint8_t>(value >> shift));
    }
}

using RiffBytes = std::vector<std::uint8_t>;

void set_riff_size(RiffBytes& bytes) {
    RiffBytes size;
    put_le32(size, static_cast<std::uint32_t>(bytes.size() - 8));
    for (std::size_t i = 0; i < size.size(); ++i) bytes[4+i] = size[i];
}

RiffBytes riff_chunk(const char* type, const RiffBytes& payload) {
    RiffBytes result;
    result.insert(result.end(), type, type+4);
    put_le32(result, static_cast<std::uint32_t>(payload.size()));
    result.insert(result.end(), payload.begin(), payload.end());
    if (payload.size() % 2 != 0) result.push_back(0);
    return result;
}

RiffBytes rmid(const std::vector<RiffBytes>& chunks) {
    RiffBytes body = {'R','M','I','D'};
    for (const auto& chunk : chunks) body.insert(body.end(), chunk.begin(), chunk.end());
    RiffBytes outer = {'R','I','F','F'};
    put_le32(outer, static_cast<std::uint32_t>(body.size()));
    outer.insert(outer.end(), body.begin(), body.end());
    return outer;
}

bool same_metadata(const resonance::MidiFile& a, const resonance::MidiFile& b) {
    if (a.format != b.format || a.ticks_per_quarter != b.ticks_per_quarter ||
        a.ticks_per_frame != b.ticks_per_frame ||
        a.smpte_frames_per_second != b.smpte_frames_per_second ||
        a.duration != b.duration || !a.notes.empty() || !b.notes.empty() ||
        a.controls.size() != b.controls.size() || a.pitch_bends.size() != b.pitch_bends.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.controls.size(); ++i) {
        const auto& x = a.controls[i];
        const auto& y = b.controls[i];
        if (x.time != y.time || x.controller != y.controller || x.value != y.value) return false;
    }
    for (std::size_t i = 0; i < a.pitch_bends.size(); ++i) {
        const auto& x = a.pitch_bends[i];
        const auto& y = b.pitch_bends[i];
        if (x.time != y.time || x.semitones != y.semitones) return false;
    }
    return true;
}

void test_rmid(const std::filesystem::path& path) {
    using namespace resonance;
    int accepted = 0, rejected = 0;
    for (std::uint16_t format : {std::uint16_t{0},std::uint16_t{1}}) {
        for (std::uint16_t division : {std::uint16_t{480},std::uint16_t{0xe764}}) {
            for (std::uint8_t length : {std::uint8_t{0},std::uint8_t{1}}) {
                RiffBytes metadata;
                append_tempo(metadata, 0, 1000000);
                metadata.insert(metadata.end(), {0,0xff,0x7f,length});
                if (length != 0) metadata.push_back(0xab);
                metadata.insert(metadata.end(), {0x83,0x60,0xb0,1,37,0,0xe0,0,0x60,
                                                  0x83,0x60,0xff,0x2f,0});
                std::vector<RiffBytes> tracks = {metadata};
                if (format == 1) tracks.push_back({0x87,0x40,0xff,0x2f,0});
                const auto smf = make_smf(format, division, tracks);
                MidiFile reference;
                require(load_bytes(path, smf, reference), "bare metadata SMF rejected");
                require(reference.notes.empty() && reference.controls.size() == 1 &&
                            reference.pitch_bends.size() == 1, "RMID reference metadata count");
                for (std::size_t n : {0u,1u,7u,8u,17u,257u}) {
                    RiffBytes opaque(n,0xa5);
                    // A misleading data marker is not a top-level chunk.
                    if (n >= 8) {
                        opaque[0]='d';opaque[1]='a';opaque[2]='t';opaque[3]='a';
                    }
                    const auto alien = riff_chunk("JUNK",opaque);
                    const auto data = riff_chunk("data",smf);
                    for (int mask=0;mask<4;++mask) {
                        std::vector<RiffBytes> chunks;
                        if ((mask&1)!=0) chunks.push_back(alien);
                        chunks.push_back(data);
                        if ((mask&2)!=0) chunks.push_back(alien);
                        MidiFile parsed;
                        ++accepted;
                        require(load_bytes(path,rmid(chunks),parsed), "valid RMID rejected");
                        require(same_metadata(reference,parsed), "RMID changed embedded SMF metadata");
                    }
                }
            }
        }
    }

    const auto smf = make_smf(0,480,{{0,0xb0,1,41,0,0xe0,0,0x20,0x7f,0xff,0x2f,0}});
    const auto data = riff_chunk("data",smf);
    const auto junk = riff_chunk("LIST",{'I','N','F','O',1,2,3});
    const auto valid = rmid({junk,data,junk});
    MidiFile baseline, parsed;
    require(load_bytes(path,smf,baseline), "restore bare RMID sentinel");
    parsed=baseline;
    const auto reject = [&](RiffBytes bytes) {
        ++rejected;
        parsed=baseline;
        require(!load_bytes(path,bytes,parsed), "malformed RMID accepted");
        require(same_metadata(baseline,parsed), "failed RMID replaced previous result");
    };
    require(load_bytes(path,valid,parsed), "canonical RMID rejected");
    require(same_metadata(baseline,parsed), "canonical RMID differs");
    for (std::size_t n=0;n<valid.size();++n) {
        RiffBytes prefix(valid.begin(),valid.begin()+static_cast<std::ptrdiff_t>(n));
        reject(prefix);
        // Keep the outer length consistent, so inner header, body and pad
        // validation are independently exercised instead of failing early.
        if (n>=12 && n%2==0) {
            set_riff_size(prefix);
            // These are complete chunk inventories with a single data chunk.
            if (n!=12+junk.size()+data.size()) reject(prefix);
        }
    }
    for (auto bytes : {rmid({}),rmid({junk}),rmid({data,data}),rmid({data,junk,data}),
                       rmid({riff_chunk("data",{})}),
                       rmid({riff_chunk("data",{'M','T','h','d'})}),
                       rmid({riff_chunk("data",valid)}),
                       rmid({riff_chunk("LIST",data)})}) {
        reject(bytes);
    }
    auto bad_form=valid;bad_form[8]='W';bad_form[9]='A';bad_form[10]='V';bad_form[11]='E';
    reject(bad_form);
    auto bad_magic=valid;bad_magic[3]='X';reject(bad_magic);
    for (std::uint32_t value : {0u,3u,0x80000000u,0xffffffffu}) {
        auto wrong=valid;RiffBytes size;put_le32(size,value);
        for (std::size_t i=0;i<4;++i) wrong[4+i]=size[i];
        reject(wrong);
    }
    for (std::size_t offset : {std::size_t{16},12+junk.size()+4,12+junk.size()+data.size()+4}) {
        for (std::uint32_t len : {0x10000u,0x80000000u,0xffffffffu}) {
            auto wrong=valid;RiffBytes size;put_le32(size,len);
            for (std::size_t i=0;i<4;++i) wrong[offset+i]=size[i];
            reject(wrong);
        }
    }
    auto tail=valid;tail.push_back(0);reject(tail);
    auto missing_pad=valid;
    missing_pad.pop_back();set_riff_size(missing_pad);reject(missing_pad);
    auto embedded_extra=smf;embedded_extra.push_back(0);
    reject(rmid({riff_chunk("data",embedded_extra)}));
    // The data chunk itself can be odd-sized. Its RIFF pad must not
    // be handed to the SMF parser or silently omitted at EOF.
    const auto odd_smf = make_smf(0,480,{{0,0xff,0x7f,1,0xab,0,0xff,0x2f,0}});
    require(odd_smf.size()%2==1,"odd SMF fixture should have a pad");
    auto odd_wrapper = rmid({riff_chunk("data",odd_smf)});
    MidiFile odd_reference;
    require(load_bytes(path,odd_smf,odd_reference),"odd bare SMF rejected");
    require(load_bytes(path,odd_wrapper,parsed),"odd padded RMID rejected");
    require(same_metadata(odd_reference,parsed),"pad changed odd SMF metadata");
    ++accepted;
    odd_wrapper.pop_back();set_riff_size(odd_wrapper);reject(odd_wrapper);
    std::printf("[midi] RMID wrapper: %d valid layouts, %d invalid layouts\n",accepted,rejected);
}

void test_container_inspection() {
    using namespace resonance;
    int accepted = 0, rejected = 0;
    const auto alien_smf = [](std::size_t n) {
        RiffBytes chunk = {'x','t','r','a'};
        put32(chunk, static_cast<std::uint32_t>(n));
        constexpr std::uint8_t marker[] = {'M','T','r','k',0,0,0,0,
                                           'M','T','h','d',0xff};
        for (std::size_t i = 0; i < n; ++i) chunk.push_back(marker[i % sizeof marker]);
        return chunk;
    };
    const RiffBytes end = {0,0xff,0x2f,0};
    const RiffBytes meta_end = {0,0xff,0x7f,1,0x80,0,0xff,0x2f,0};
    for (std::uint16_t format : {std::uint16_t{0},std::uint16_t{1}}) {
        for (std::uint16_t division : {std::uint16_t{1},std::uint16_t{480},
                                     std::uint16_t{32767},std::uint16_t{0xe864},
                                     std::uint16_t{0xe764},std::uint16_t{0xe364},
                                     std::uint16_t{0xe264}}) {
            for (std::size_t extra : {0u,1u,7u}) {
                for (std::size_t opaque : {0u,1u,8u,19u}) {
                    std::vector<RiffBytes> tracks = {end};
                    if (format == 1) tracks.push_back(meta_end);
                    auto smf = make_smf(format,division,tracks);
                    // Insert an extended header and an opaque chunk before
                    // the first track; its payload is not a nested chunk.
                    smf[7] = static_cast<std::uint8_t>(6 + extra);
                    smf.insert(smf.begin()+14,extra,0xa5);
                    const auto alien = alien_smf(opaque);
                    smf.insert(smf.begin()+static_cast<std::ptrdiff_t>(14+extra),
                               alien.begin(),alien.end());
                    const auto junk = riff_chunk("JUNK", RiffBytes(opaque,0x80));
                    const auto wrapper = rmid({junk,riff_chunk("data",smf),junk});
                    for (bool wrapped : {false,true}) {
                        const auto& fixture = wrapped ? wrapper : smf;
                        MidiContainerInfo want;
                        want.rmid = wrapped;
                        want.format = format;
                        want.track_count = static_cast<std::uint16_t>(tracks.size());
                        want.division = division;
                        want.header_payload_bytes = static_cast<std::uint32_t>(6+extra);
                        want.smf_offset = wrapped ? 12+junk.size()+8 : 0;
                        want.smf_bytes = smf.size();
                        want.track_payload_bytes = end.size()+(format == 1 ? meta_end.size() : 0);
                        want.opaque_smf_chunks = 1;
                        want.opaque_riff_chunks = wrapped ? 2 : 0;
                        if (division < 0x8000) want.ticks_per_quarter = division;
                        else {
                            want.ticks_per_frame = 100;
                            const int code = 256-(division>>8);
                            want.smpte_frames_per_second = code == 29 ? 30000.0/1001.0 : code;
                        }
                        for (std::size_t offset : {0u,3u}) {
                            RiffBytes storage(offset,0x55);
                            storage.insert(storage.end(),fixture.begin(),fixture.end());
                            storage.insert(storage.end(),7,0xa5);
                            const auto original = storage;
                            const std::span<const std::uint8_t> view(storage.data()+offset,fixture.size());
                            MidiContainerInfo got;
                            require(inspect_midi_container(view,got),"valid framing inspection");
                            require(got==want,"incorrect container inventory");
                            require(storage==original,"inspection modified input");
                            ++accepted;
                            MidiFile decoded;
                            require(parse_midi_bytes(view,decoded),"framing and parser disagree");
                            require(decoded.format==got.format &&
                                    decoded.ticks_per_quarter==got.ticks_per_quarter &&
                                    decoded.ticks_per_frame==got.ticks_per_frame &&
                                    decoded.smpte_frames_per_second==got.smpte_frames_per_second &&
                                    decoded.notes.empty() && decoded.controls.empty() &&
                                    decoded.pitch_bends.empty(),"header projection changed");
                            // The final track ends exactly at the SMF end:
                            // every shorter span must fail, even with its
                            // bytes still present in the backing allocation.
                            for (std::size_t n=0;n<view.size();++n) {
                                require(!inspect_midi_container(view.first(n),got),
                                        "partial container inspection accepted");
                                require(got==want,"partial inspection changed output");
                                ++rejected;
                            }
                            for (std::size_t n=1;n<=7;++n) {
                                const auto over=std::span<const std::uint8_t>(storage)
                                                    .subspan(offset,fixture.size()+n);
                                require(!inspect_midi_container(over,got),"trailing short chunk accepted");
                                require(got==want,"trailing inspection changed output");
                                ++rejected;
                            }
                            std::fill(storage.begin(),storage.end(),0);
                            require(got==want,"inventory borrowed input");
                        }
                    }
                }
            }
        }
    }

    // Framing and event validation are intentionally distinct. These
    // payloads are opaque invalid event bytes, not musical fixtures.
    MidiContainerInfo framing;
    MidiFile sentinel;
    sentinel.duration = 17.0;
    for (const RiffBytes& payload : {RiffBytes{},RiffBytes{0xff},
                                     RiffBytes{0,0xff,0x2f,1,0}}) {
        const auto smf=make_smf(0,480,{payload});
        require(inspect_midi_container(smf,framing),"opaque track framing rejected");
        require(framing.track_payload_bytes==payload.size(),"opaque payload extent");
        require(!parse_midi_bytes(smf,sentinel),"invalid track decoded after framing");
        require(sentinel.duration==17.0,"failed event parse replaced result");
        ++accepted;
    }
    const auto save = framing;
    auto duplicate=make_smf(0,480,{end});
    duplicate.insert(duplicate.end(),{'M','T','h','d',0,0,0,0});
    auto excessive=make_smf(0,480,{end});
    excessive.insert(excessive.end(),{'M','T','r','k',0,0,0,0});
    const auto wrapped_duplicate=rmid({riff_chunk("data",duplicate),
                                       riff_chunk("data",duplicate)});
    for (const auto& invalid : {duplicate,excessive,wrapped_duplicate,
                               make_smf(1,480,{}),make_smf(2,480,{end}),
                               make_smf(0,0,{end}),make_smf(0,0xe564,{end}),
                               make_smf(0,0xe700,{end})}) {
        require(!inspect_midi_container(invalid,framing),"invalid inventory accepted");
        require(framing==save,"invalid inventory replaced output");
        ++rejected;
    }
    // Maximum declared format-1 track count, each an opaque empty extent;
    // no event allocation or recursive interpretation is needed to inspect it.
    RiffBytes many={'M','T','h','d',0,0,0,6,0,1,0xff,0xff,1,0xe0};
    for (unsigned i=0;i<65535;++i) {
        many.insert(many.end(),{'M','T','r','k',0,0,0,0});
    }
    require(inspect_midi_container(many,framing),"maximum track inventory rejected");
    require(framing.track_count==65535 && framing.track_payload_bytes==0 &&
                framing.smf_bytes==many.size(),"maximum track inventory fields");
    ++accepted;
    const auto maximum=framing;
    many.insert(many.end(),{'M','T','r','k',0,0,0,0});
    require(!inspect_midi_container(many,framing) && framing==maximum,
            "excess maximum track inventory accepted");
    ++rejected;
    std::printf("[midi] container inspection: %d valid, %d invalid spans\n",accepted,rejected);
}

void test_memory_spans(const std::filesystem::path& path) {
    using namespace resonance;
    int accepted = 0, rejected = 0;
    for (std::uint16_t format : {std::uint16_t{0},std::uint16_t{1}}) {
        for (std::uint16_t division : {std::uint16_t{480},std::uint16_t{0xe364}}) {
            RiffBytes metadata;
            append_tempo(metadata, 0, 1000000);
            metadata.insert(metadata.end(), {0x83,0x60,0xb0,1,37,0,0xe0,0,0x60,
                                              0,0xff,0x7f,1,0xab,
                                              0x83,0x60,0xff,0x2f,0});
            std::vector<RiffBytes> tracks = {metadata};
            if (format == 1) tracks.push_back({0x8b,0x20,0xff,0x2f,0});
            const auto smf = make_smf(format, division, tracks);
            const auto junk = riff_chunk("JUNK",{0x80,0xff,0});
            const auto wrapper = rmid({junk,riff_chunk("data",smf),junk});
            MidiFile reference;
            require(load_bytes(path,smf,reference), "file reference for byte-span import");
            const double seconds_per_tick = division == 480
                ? 1.0/480.0 : 1001.0/3000000.0;
            require(reference.notes.empty() && reference.controls.size() == 1 &&
                        reference.pitch_bends.size() == 1, "span reference event counts");
            require(std::abs(reference.duration-(format == 1 ? 1440 : 960)*
                                                 seconds_per_tick)<1e-10,
                    "span reference duration");
            if (reference.controls.size() == 1 && reference.pitch_bends.size() == 1) {
                require(reference.controls[0].controller == 1 &&
                            reference.controls[0].value == 37 &&
                            std::abs(reference.controls[0].time-480*seconds_per_tick)<1e-10,
                        "span reference controller");
                require(reference.pitch_bends[0].semitones == 1.0 &&
                            std::abs(reference.pitch_bends[0].time-480*seconds_per_tick)<1e-10,
                        "span reference bend");
            }
            for (const auto& fixture : {smf,wrapper}) {
                for (std::size_t offset : {0u,1u,7u,15u,31u}) {
                    RiffBytes storage(offset,0xa5);
                    storage.insert(storage.end(),fixture.begin(),fixture.end());
                    storage.insert(storage.end(),9,0xff);
                    const std::span<const std::uint8_t> bounded(storage.data()+offset,fixture.size());
                    const auto before = storage;
                    MidiFile parsed;
                    parsed.notes.push_back({1.0,12,34,true});
                    parsed.duration = 17.0;
                    require(parse_midi_bytes(bounded,parsed), "unaligned bounded span rejected");
                    require(same_metadata(reference,parsed), "span and file metadata differ");
                    require(storage == before, "parser modified input storage");
                    ++accepted;
                    // Every proper prefix is missing part of the only SMF
                    // or declared RIFF inventory. Full bytes still exist
                    // in the backing allocation outside the supplied span.
                    for (std::size_t n=0;n<bounded.size();++n) {
                        require(!parse_midi_bytes(bounded.first(n),parsed),
                                "prefix read outside the supplied span");
                        require(same_metadata(reference,parsed), "failed span replaced output");
                        ++rejected;
                    }
                    // Suffix bytes supplied explicitly are part of the
                    // parse and cannot be ignored as backing capacity.
                    for (std::size_t n=1;n<=9;++n) {
                        require(!parse_midi_bytes(
                                    std::span<const std::uint8_t>(storage).subspan(offset,fixture.size()+n),
                                    parsed), "explicit trailing span data accepted");
                        require(same_metadata(reference,parsed), "trailing span changed output");
                        ++rejected;
                    }
                    std::fill(storage.begin(),storage.end(),0);
                    require(same_metadata(reference,parsed), "output borrowed input storage");
                }
            }
        }
    }
    MidiFile sentinel;
    sentinel.duration = 17.0;
    sentinel.notes.push_back({1.0,12,34,true});
    require(!parse_midi_bytes({},sentinel), "null empty span accepted");
    require(sentinel.duration == 17.0 && sentinel.notes.size() == 1 &&
                sentinel.notes.front().note == 12, "empty span replaced sentinel");
    ++rejected;
    std::printf("[midi] direct spans: %d valid, %d invalid bounded inputs\n",accepted,rejected);
}

void test_file_reads(const std::filesystem::path& path) {
    using namespace resonance;
    const auto base = make_smf(0,480,{{0,0xb0,1,42,0,0xff,0x2f,0}});
    MidiFile reference, parsed;
    require(load_bytes(path,base,reference),"file read reference");
    parsed = reference;
    auto reject = [&](const std::string& filename) {
        try {
            require(!load_midi_file(filename,parsed),"invalid input path accepted");
        } catch (const std::ios_base::failure&) {
            require(false,"input read error escaped as an exception");
        }
        require(same_metadata(reference,parsed),"read failure changed previous result");
    };
    reject(path.parent_path().string());
    reject(path.string()+std::string("\0ignored",8));
    reject(path.string()+".missing");

    // Complete opaque chunks can cross the read buffer boundary; only
    // clean EOF is accepted, including an exact multiple of the buffer.
    int accepted = 0;
    for (std::size_t size : {16383u,16384u,16385u,32767u,32768u,32769u,131072u}) {
        auto bytes = base;
        bytes.insert(bytes.end(),{'x','t','r','a'});
        put32(bytes,static_cast<std::uint32_t>(size-bytes.size()-4));
        bytes.resize(size,0xff);
        require(load_bytes(path,bytes,parsed),"complete multi-buffer file rejected");
        require(same_metadata(reference,parsed),"multi-buffer read changed metadata");
        ++accepted;
        bytes.pop_back();
        require(!load_bytes(path,bytes,parsed),"truncated multi-buffer file accepted");
        require(same_metadata(reference,parsed),"truncated read changed previous result");
    }
    require(!load_bytes(path,{},parsed),"empty file accepted");
    require(same_metadata(reference,parsed),"empty read changed previous result");
    std::printf("[midi] file reads: %d complete and truncated buffer-boundary pairs\n",accepted);
}

void test_observed_reads() {
    using resonance::detail::read_observed_bytes;
    const std::vector<std::uint8_t> sentinel{0x42, 0x17, 0x9a};
    // Opaque byte buffers only. No generated note sequences or rendering.
    for (std::size_t length : {1u, 16383u, 16384u, 16385u, 32768u, 65537u}) {
        std::vector<std::uint8_t> input(length);
        for (std::size_t i = 0; i < length; ++i) {
            input[i] = static_cast<std::uint8_t>((i * 73u + 19u) & 255u);
        }
        for (std::size_t maximum : {1u, 37u, 16384u}) {
            std::size_t pos = 0;
            int eof_probes = 0;
            auto output = sentinel;
            require(read_observed_bytes(length, [&](std::uint8_t* dst, std::size_t request)
                -> std::ptrdiff_t {
                require(request <= 16384u, "oversized read request");
                if (pos == length) {
                    require(request == 1, "EOF probe not limited to one byte");
                    ++eof_probes;
                    return 0;
                }
                require(request <= length - pos, "read exceeds observed extent");
                const auto count = std::min({maximum, request, length-pos});
                std::copy_n(input.data()+pos,count,dst);
                pos += count;
                return static_cast<std::ptrdiff_t>(count);
            },output), "short positive reads rejected");
            require(output == input && eof_probes == 1, "read data or EOF probe differs");
        }
    }

    // Every failure leaves the previously accepted bytes untouched, even
    // when the original extent was filled before the extra-byte probe.
    for (int mode = 0; mode < 6; ++mode) {
        auto output = sentinel;
        int reads = 0;
        require(!read_observed_bytes(32768, [&](std::uint8_t* dst, std::size_t request)
            -> std::ptrdiff_t {
            ++reads;
            if (mode == 0) return 0;                    // early EOF
            if (mode == 1 && reads == 2) return -1;     // late read error
            if (mode == 2 && reads == 2) return 0;      // truncated observed file
            if (mode == 3 && reads == 3) return 1;      // growth past the initial extent
            if (mode == 4 && reads == 3) return -1;     // failed EOF probe
            if (mode == 5) return static_cast<std::ptrdiff_t>(request) + 1;
            std::fill_n(dst,request,0x55);
            return static_cast<std::ptrdiff_t>(request);
        },output), "incomplete/growing read accepted");
        require(output == sentinel, "failed checked read replaced output");
        require(reads <= 3, "read continued after failure");
    }

    auto output = sentinel;
    int calls = 0;
    const auto never = [&](std::uint8_t*, std::size_t) -> std::ptrdiff_t {
        ++calls;
        return -1;
    };
    require(!read_observed_bytes(0,never,output) &&
            !read_observed_bytes(std::numeric_limits<std::uintmax_t>::max(),never,output),
            "empty/unrepresentable extent accepted");
    require(output == sentinel && calls == 0, "invalid size reached reader");
    std::printf("[midi] observed reads: 18 fragment schedules, 8 rejected size/read states\n");
}

void test_file_inspection(const std::filesystem::path& path) {
    using namespace resonance;
    // Inert, deliberately malformed event payloads are valid framing.
    int accepted = 0, rejected = 0;
    for (const std::uint16_t div : {std::uint16_t{480}, std::uint16_t{0xe364}}) {
        const auto smf = make_smf(1, div, {{0x80}, {0xff, 0x80, 0x80}});
        const auto junk = riff_chunk("JUNK",{0xde,0xad,0xbe});
        for (const auto& bytes : {smf, rmid({junk,riff_chunk("data",smf),junk})}) {
            MidiContainerInfo want, got;
            require(inspect_midi_container(bytes, want), "inert span inventory");
            MidiFile unused;
            require(!load_bytes(path, bytes, unused), "malformed events decoded");
            require(inspect_midi_file(path.string(), got) && got == want,
                    "file framing differs from span");
            ++accepted;
            for (std::size_t n = 0; n < bytes.size(); ++n) {
                {
                    std::ofstream file(path,std::ios::binary | std::ios::trunc);
                    file.write(reinterpret_cast<const char*>(bytes.data()),
                               static_cast<std::streamsize>(n));
                    require(static_cast<bool>(file), "could not write incomplete inventory");
                }
                require(!inspect_midi_file(path.string(), got) && got == want,
                        "incomplete framing accepted or replaced previous inventory");
                ++rejected;
            }
        }
    }
    MidiContainerInfo sentinel;
    sentinel.format = 99;
    auto got = sentinel;
    const auto missing = path.string()+".not-present";
    for (const auto& bad : {missing,path.parent_path().string(),path.string()+std::string("\0x",2)}) {
        require(!inspect_midi_file(bad,got) && got==sentinel,
                "invalid path accepted or inventory modified");
        ++rejected;
    }
#ifndef _WIN32
    const auto fifo = path.string()+".inspect-fifo";
    std::error_code error;
    std::filesystem::remove(fifo,error);
    require(::mkfifo(fifo.c_str(),0600)==0,"could not create inert inspection FIFO");
    require(!inspect_midi_file(fifo,got) && got==sentinel,"inspection FIFO accepted");
    std::filesystem::remove(fifo,error);
    require(!inspect_midi_file("/dev/null",got) && got==sentinel,"inspection device accepted");
    rejected+=2;
#endif
    std::printf("[midi] file inspection: %d accepted, %d rejected inventories/paths\n",
                accepted,rejected);
}

void test_opened_file_types(const std::filesystem::path& path) {
    using namespace resonance;
    const auto base = make_smf(0,480,{{0,0xb0,1,42,0,0xff,0x2f,0}});
    MidiFile reference, parsed;
    require(load_bytes(path,base,reference), "opened file reference");
    parsed = reference;
    const std::filesystem::path link(path.string()+".link");
    std::error_code error;
    std::filesystem::remove(link,error);
    error.clear();
    std::filesystem::create_symlink(path,link,error);
#ifndef _WIN32
    require(!error, "ordinary link fixture could not be made");
#endif
    if (!error) {
        require(load_midi_file(link.string(),parsed) && same_metadata(reference,parsed),
                "link to ordinary file rejected");
        std::filesystem::remove(link,error);
        error.clear();
        std::filesystem::create_symlink(path.string()+".not-present",link,error);
#ifndef _WIN32
        require(!error, "dangling link fixture could not be made");
#endif
        if (!error) {
            require(!load_midi_file(link.string(),parsed), "dangling link accepted");
            require(same_metadata(reference,parsed), "dangling link replaced result");
            std::filesystem::remove(link,error);
        }
    }
#ifndef _WIN32
    const auto fifo = path.string()+".fifo";
    std::filesystem::remove(fifo,error);
    require(::mkfifo(fifo.c_str(),0600) == 0, "failed to create inert FIFO fixture");
    require(!load_midi_file(fifo,parsed), "FIFO accepted");
    require(same_metadata(reference,parsed), "FIFO replaced result");
    std::filesystem::remove(fifo,error);
    require(!load_midi_file("/dev/null",parsed), "character device accepted");
    require(same_metadata(reference,parsed), "device replaced result");
#endif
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
    test_event_framing(path);
    test_tempo_index(path);
    test_chunk_inventory(path);
    test_rmid(path);
    test_file_reads(path);
    test_observed_reads();
    test_opened_file_types(path);
    test_container_inspection();
    test_file_inspection(path);
    test_memory_spans(path);
    std::filesystem::remove(path);
    if (failures == 0) {
        std::printf("[midi] OK - PPQN/SMPTE timing, channel framing, SMF/RMID chunk inventory and track ends verified\n");
    }
    return failures == 0 ? 0 : 1;
}
