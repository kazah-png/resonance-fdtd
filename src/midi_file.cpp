// SPDX-License-Identifier: MIT
#include "io/midi_file.hpp"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <vector>

namespace resonance {
namespace {

struct Tempo {
    std::uint64_t tick = 0;
    std::uint32_t us_per_quarter = 500000;
};

struct RawNote {
    std::uint64_t tick = 0;
    int note = 0;
    int velocity = 0;
    bool on = false;
};

struct RawControl {
    std::uint64_t tick = 0;
    int controller = 0;
    int value = 0;
};

struct RawPitch {
    std::uint64_t tick = 0;
    double semitones = 0.0;
};

bool read_vlq(const std::vector<std::uint8_t>& data, std::size_t& pos,
              std::size_t end, std::uint32_t& value) {
    value = 0;
    int count = 0;
    while (pos < end) {
        const std::uint8_t b = data[pos++];
        value = (value << 7) | (b & 0x7Fu);
        if ((b & 0x80u) == 0) return true;
        if (++count > 3) return false;
    }
    return false;
}

std::uint16_t be16(const std::vector<std::uint8_t>& data, std::size_t pos) {
    return static_cast<std::uint16_t>((data[pos] << 8) | data[pos + 1]);
}

std::uint32_t be32(const std::vector<std::uint8_t>& data, std::size_t pos) {
    return (static_cast<std::uint32_t>(data[pos]) << 24) |
           (static_cast<std::uint32_t>(data[pos + 1]) << 16) |
           (static_cast<std::uint32_t>(data[pos + 2]) << 8) |
           static_cast<std::uint32_t>(data[pos + 3]);
}

bool parse_track(const std::vector<std::uint8_t>& data, std::size_t pos,
                 std::size_t end, std::vector<RawNote>& notes,
                 std::vector<RawControl>& controls, std::vector<RawPitch>& pitches,
                 std::vector<Tempo>& tempos) {
    std::uint64_t tick = 0;
    std::uint8_t running = 0;
    while (pos < end) {
        std::uint32_t delta = 0;
        if (!read_vlq(data, pos, end, delta)) return false;
        tick += delta;
        if (pos >= end) break;

        const std::uint8_t first = data[pos];
        std::uint8_t status = 0;
        if ((first & 0x80u) != 0) {
            status = first;
            ++pos;
            if (status < 0xF0) running = status;
        } else {
            status = running;
            if (status == 0) return false;
        }

        if (status == 0xFF) {
            if (pos >= end) return false;
            const std::uint8_t type = data[pos++];
            std::uint32_t len = 0;
            if (!read_vlq(data, pos, end, len)) return false;
            if (pos + len > end) return false;
            if (type == 0x51 && len == 3) {
                const std::uint32_t us = (static_cast<std::uint32_t>(data[pos]) << 16) |
                                         (static_cast<std::uint32_t>(data[pos + 1]) << 8) |
                                         static_cast<std::uint32_t>(data[pos + 2]);
                if (us > 0) tempos.push_back({tick, us});
            }
            if (type == 0x2F) break;
            pos += len;
        } else if (status == 0xF0 || status == 0xF7) {
            std::uint32_t len = 0;
            if (!read_vlq(data, pos, end, len)) return false;
            if (pos + len > end) return false;
            pos += len;
        } else {
            const std::uint8_t hi = status & 0xF0u;
            if (hi == 0xC0 || hi == 0xD0) {
                if (pos + 1 > end) return false;
                pos += 1;
            } else {
                if (pos + 2 > end) return false;
                const int d1 = data[pos];
                const int d2 = data[pos + 1];
                pos += 2;
                if (hi == 0x90 && d2 > 0) {
                    notes.push_back({tick, d1, d2, true});
                } else if (hi == 0x80 || hi == 0x90) {
                    notes.push_back({tick, d1, d2, false});
                } else if (hi == 0xB0) {
                    controls.push_back({tick, d1, d2});
                } else if (hi == 0xE0) {
                    const int value = (d2 << 7) | d1;
                    pitches.push_back({tick, (value - 8192) / 8192.0 * 2.0});
                }
            }
        }
    }
    return true;
}

double seconds_at(std::uint64_t tick, int tpq, const std::vector<Tempo>& tempos) {
    std::uint64_t last = 0;
    std::uint32_t us = 500000;
    double seconds = 0.0;
    for (const Tempo& t : tempos) {
        if (t.tick > tick) break;
        seconds += static_cast<double>(t.tick - last) * us / 1.0e6 /
                   static_cast<double>(tpq);
        last = t.tick;
        us = t.us_per_quarter;
    }
    seconds += static_cast<double>(tick - last) * us / 1.0e6 / static_cast<double>(tpq);
    return seconds;
}

}  // namespace

bool load_midi_file(const std::string& path, MidiFile& out) {
    std::ifstream file(path, std::ios::binary);
    if (!file) return false;
    const std::vector<std::uint8_t> data((std::istreambuf_iterator<char>(file)),
                                         std::istreambuf_iterator<char>());
    if (data.size() < 14) return false;
    if (data[0] != 'M' || data[1] != 'T' || data[2] != 'h' || data[3] != 'd') {
        return false;
    }
    const std::uint32_t header_len = be32(data, 4);
    if (header_len < 6 || 8 + header_len + 8 > data.size()) return false;
    out.format = be16(data, 8);
    const int tracks = be16(data, 10);
    const int division = be16(data, 12);
    if (division & 0x8000) return false;  // SMPTE division unsupported
    if (division <= 0) return false;
    out.ticks_per_quarter = division;
    out.notes.clear();

    std::size_t pos = 8 + header_len;
    std::vector<RawNote> raw;
    std::vector<RawControl> raw_controls;
    std::vector<RawPitch> raw_pitches;
    std::vector<Tempo> tempos;
    int parsed_tracks = 0;
    while (pos + 8 <= data.size() && parsed_tracks < tracks) {
        const std::uint32_t len = be32(data, pos + 4);
        const std::size_t body = pos + 8;
        if (body + len > data.size()) return false;
        if (data[pos] == 'M' && data[pos + 1] == 'T' && data[pos + 2] == 'r' &&
            data[pos + 3] == 'k') {
            if (!parse_track(data, body, body + len, raw, raw_controls, raw_pitches,
                             tempos)) {
                return false;
            }
            ++parsed_tracks;
        }
        pos = body + len;
    }
    if (parsed_tracks == 0) return false;

    std::sort(tempos.begin(), tempos.end(),
              [](const Tempo& a, const Tempo& b) { return a.tick < b.tick; });

    out.controls.clear();
    out.controls.reserve(raw_controls.size());
    for (const RawControl& c : raw_controls) {
        MidiControlEvent e;
        e.time = seconds_at(c.tick, out.ticks_per_quarter, tempos);
        e.controller = c.controller;
        e.value = c.value;
        out.controls.push_back(e);
    }
    std::sort(out.controls.begin(), out.controls.end(),
              [](const MidiControlEvent& a, const MidiControlEvent& b) {
                  return a.time < b.time;
              });

    out.pitch_bends.clear();
    out.pitch_bends.reserve(raw_pitches.size());
    for (const RawPitch& p : raw_pitches) {
        MidiPitchEvent e;
        e.time = seconds_at(p.tick, out.ticks_per_quarter, tempos);
        e.semitones = p.semitones;
        out.pitch_bends.push_back(e);
    }
    std::sort(out.pitch_bends.begin(), out.pitch_bends.end(),
              [](const MidiPitchEvent& a, const MidiPitchEvent& b) {
                  return a.time < b.time;
              });

    out.notes.reserve(raw.size());
    for (const RawNote& n : raw) {
        MidiNoteEvent e;
        e.time = seconds_at(n.tick, out.ticks_per_quarter, tempos);
        e.note = n.note;
        e.velocity = n.velocity;
        e.on = n.on;
        out.notes.push_back(e);
    }
    // Note-offs before note-ons at the same timestamp (legato retrigger).
    std::sort(out.notes.begin(), out.notes.end(),
              [](const MidiNoteEvent& a, const MidiNoteEvent& b) {
                  if (a.time != b.time) return a.time < b.time;
                  return static_cast<int>(a.on) < static_cast<int>(b.on);
              });
    out.duration = 0.0;
    if (!out.notes.empty()) out.duration = std::max(out.duration, out.notes.back().time);
    if (!out.controls.empty()) {
        out.duration = std::max(out.duration, out.controls.back().time);
    }
    if (!out.pitch_bends.empty()) {
        out.duration = std::max(out.duration, out.pitch_bends.back().time);
    }
    return true;
}

}  // namespace resonance
