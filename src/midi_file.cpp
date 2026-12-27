// SPDX-License-Identifier: MIT
#include "io/midi_file.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <span>
#include <utility>
#include <vector>

namespace resonance {
namespace {

struct Tempo {
    std::uint64_t tick = 0;
    std::uint32_t us_per_quarter = 500000;
    double seconds = 0.0;  // elapsed time at this tempo change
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

bool read_vlq(std::span<const std::uint8_t> data, std::size_t& pos,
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

std::uint16_t be16(std::span<const std::uint8_t> data, std::size_t pos) {
    return static_cast<std::uint16_t>((data[pos] << 8) | data[pos + 1]);
}

std::uint32_t be32(std::span<const std::uint8_t> data, std::size_t pos) {
    return (static_cast<std::uint32_t>(data[pos]) << 24) |
           (static_cast<std::uint32_t>(data[pos + 1]) << 16) |
           (static_cast<std::uint32_t>(data[pos + 2]) << 8) |
           static_cast<std::uint32_t>(data[pos + 3]);
}

std::uint32_t le32(std::span<const std::uint8_t> data, std::size_t pos) {
    return static_cast<std::uint32_t>(data[pos]) |
           (static_cast<std::uint32_t>(data[pos + 1]) << 8) |
           (static_cast<std::uint32_t>(data[pos + 2]) << 16) |
           (static_cast<std::uint32_t>(data[pos + 3]) << 24);
}

bool fourcc(std::span<const std::uint8_t> data, std::size_t pos, const char* type) {
    return pos <= data.size() && data.size() - pos >= 4 &&
           std::equal(type, type + 4, data.begin() + static_cast<std::ptrdiff_t>(pos));
}

std::span<const std::uint8_t> smf_payload(std::span<const std::uint8_t> bytes) {
    if (!fourcc(bytes, 0, "RIFF")) return bytes;
    // RMID is a RIFF form with one top-level data chunk containing the
    // complete SMF. RIFF lengths are little-endian; each odd child
    // payload is followed by a pad byte outside the declared length.
    if (bytes.size() < 12 || !fourcc(bytes, 8, "RMID") ||
        le32(bytes, 4) != bytes.size() - 8) {
        return {};
    }
    std::span<const std::uint8_t> payload;
    bool found = false;
    std::size_t pos = 12;
    while (pos < bytes.size()) {
        if (bytes.size() - pos < 8) return {};
        const std::uint32_t length = le32(bytes, pos + 4);
        const std::size_t body = pos + 8;
        if (length > bytes.size() - body) return {};
        const std::size_t end = body + length;
        if (fourcc(bytes, pos, "data")) {
            if (found) return {};
            found = true;
            payload = bytes.subspan(body, length);
        }
        // Keep unknown chunks opaque (including nested LIST/DLS data);
        // validate their entire extent and padding before parsing the SMF.
        if ((length & 1u) != 0u && end == bytes.size()) return {};
        pos = end + (length & 1u);
    }
    return found ? payload : std::span<const std::uint8_t>{};
}

bool parse_track(std::span<const std::uint8_t> data, std::size_t pos,
                 std::size_t end, std::vector<RawNote>& notes,
                 std::vector<RawControl>& controls, std::vector<RawPitch>& pitches,
                 std::vector<Tempo>& tempos, std::uint64_t& end_tick) {
    std::uint64_t tick = 0;
    std::uint8_t running = 0;
    while (pos < end) {
        std::uint32_t delta = 0;
        if (!read_vlq(data, pos, end, delta)) return false;
        tick += delta;
        if (pos >= end) return false;

        const std::uint8_t first = data[pos];
        std::uint8_t status = 0;
        if ((first & 0x80u) != 0) {
            status = first;
            ++pos;
            // SMF running status belongs only to channel messages.
            // Meta and length-prefixed SysEx/escape events cancel it
            // even when their data is ignored.
            running = status < 0xF0 ? status : 0;
        } else {
            status = running;
            if (status == 0) return false;
        }

        if (status == 0xFF) {
            if (pos >= end) return false;
            const std::uint8_t type = data[pos++];
            if ((type & 0x80u) != 0) return false;
            std::uint32_t len = 0;
            if (!read_vlq(data, pos, end, len)) return false;
            if (len > end - pos) return false;
            if (type == 0x51 && len == 3) {
                const std::uint32_t us = (static_cast<std::uint32_t>(data[pos]) << 16) |
                                         (static_cast<std::uint32_t>(data[pos + 1]) << 8) |
                                         static_cast<std::uint32_t>(data[pos + 2]);
                if (us > 0) tempos.push_back({tick, us});
            }
            if (type == 0x2F) {
                if (len != 0 || pos != end) return false;
                end_tick = std::max(end_tick, tick);
                return true;
            }
            pos += len;
        } else if (status == 0xF0 || status == 0xF7) {
            std::uint32_t len = 0;
            if (!read_vlq(data, pos, end, len)) return false;
            if (len > end - pos) return false;
            pos += len;
        } else {
            // Bare system-common/realtime bytes are not MTrk events.
            // They can be carried as opaque bytes in an F7 escape.
            if (status >= 0xF0) return false;
            const std::uint8_t hi = status & 0xF0u;
            const std::size_t count = (hi == 0xC0 || hi == 0xD0) ? 1 : 2;
            if (count > end - pos) return false;
            for (std::size_t i = 0; i < count; ++i) {
                if ((data[pos + i] & 0x80u) != 0) return false;
            }
            if (count == 1) {
                ++pos;
            } else {
                const int d1 = data[pos];
                const int d2 = data[pos + 1];
                pos += count;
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
    return false;  // A track must terminate with an End of Track event.
}

double segment_seconds(std::uint64_t ticks, std::uint32_t us, int tpq) {
    return static_cast<double>(ticks) * us / 1.0e6 / static_cast<double>(tpq);
}

void index_tempos(std::vector<Tempo>& tempos, int tpq) {
    std::stable_sort(tempos.begin(), tempos.end(),
                     [](const Tempo& a, const Tempo& b) { return a.tick < b.tick; });
    std::uint64_t last = 0;
    std::uint32_t us = 500000;
    double seconds = 0.0;
    for (Tempo& tempo : tempos) {
        seconds += segment_seconds(tempo.tick - last, us, tpq);
        tempo.seconds = seconds;
        last = tempo.tick;
        us = tempo.us_per_quarter;
    }
}

double seconds_at(std::uint64_t tick, const MidiFile& timing,
                  const std::vector<Tempo>& tempos) {
    if (timing.ticks_per_frame != 0) {
        return static_cast<double>(tick) /
               (timing.smpte_frames_per_second * timing.ticks_per_frame);
    }
    const int tpq = timing.ticks_per_quarter;
    const auto next = std::upper_bound(
        tempos.begin(), tempos.end(), tick,
        [](std::uint64_t value, const Tempo& tempo) { return value < tempo.tick; });
    if (next == tempos.begin()) return segment_seconds(tick, 500000, tpq);
    // upper_bound chooses the last tempo at a duplicate tick, just
    // as the original stable linear scan did. Its accumulated elapsed
    // time is shared by notes, controls, bends and the final track end.
    const Tempo& previous = *std::prev(next);
    return previous.seconds + segment_seconds(tick - previous.tick,
                                               previous.us_per_quarter, tpq);
}

}  // namespace

bool load_midi_file(const std::string& path, MidiFile& out) {
    // Reject ambiguous C-string paths and non-regular inputs before opening.
    // The caller must keep the file and path stable during import.
    if (path.find('\0') != std::string::npos) return false;
    std::error_code error;
    if (!std::filesystem::is_regular_file(path, error) || error) return false;
    std::ifstream file(path, std::ios::binary);
    if (!file) return false;
    std::vector<std::uint8_t> bytes;
    std::array<std::uint8_t, 16384> buffer{};
    // Use the stream's checked read path rather than streambuf iterators:
    // a low-level I/O failure is not an ordinary end of file.
    for (;;) {
        file.read(reinterpret_cast<char*>(buffer.data()),
                  static_cast<std::streamsize>(buffer.size()));
        if (file.bad() || (file.fail() && !file.eof())) return false;
        bytes.insert(bytes.end(), buffer.begin(), buffer.begin() + file.gcount());
        if (file.eof()) break;
    }
    return parse_midi_bytes(bytes, out);
}

bool parse_midi_bytes(std::span<const std::uint8_t> bytes, MidiFile& out) {
    const auto data = smf_payload(bytes);
    if (data.size() < 14) return false;
    if (data[0] != 'M' || data[1] != 'T' || data[2] != 'h' || data[3] != 'd') {
        return false;
    }
    const std::uint32_t header_len = be32(data, 4);
    if (header_len < 6 || header_len > data.size() - 8) return false;
    MidiFile parsed;
    parsed.format = be16(data, 8);
    const int tracks = be16(data, 10);
    const int division = be16(data, 12);
    if (tracks == 0 || parsed.format > 1 || (parsed.format == 0 && tracks != 1)) {
        return false;
    }
    if (division & 0x8000) {
        // The high byte is a negative SMPTE frame-rate code.
        const int frame_code = 256 - (division >> 8);
        parsed.ticks_per_frame = division & 0xFF;
        if (parsed.ticks_per_frame == 0) return false;
        switch (frame_code) {
            case 24:
            case 25:
            case 30: parsed.smpte_frames_per_second = frame_code; break;
            case 29: parsed.smpte_frames_per_second = 30000.0 / 1001.0; break;
            default: return false;
        }
        parsed.ticks_per_quarter = 0;
    } else {
        if (division == 0) return false;
        parsed.ticks_per_quarter = division;
    }

    std::size_t pos = 8 + static_cast<std::size_t>(header_len);
    std::vector<RawNote> raw;
    std::vector<RawControl> raw_controls;
    std::vector<RawPitch> raw_pitches;
    std::vector<Tempo> tempos;
    int parsed_tracks = 0;
    std::uint64_t end_tick = 0;
    // The header counts track chunks, not the end of the file. Walk
    // every remaining chunk, including opaque extensions after the last
    // declared track, so truncated or extra chunks cannot go unnoticed.
    while (pos < data.size()) {
        if (data.size() - pos < 8) return false;
        const std::uint32_t len = be32(data, pos + 4);
        const std::size_t body = pos + 8;
        if (len > data.size() - body) return false;
        if (data[pos] == 'M' && data[pos + 1] == 'T' && data[pos + 2] == 'r' &&
            data[pos + 3] == 'k') {
            if (parsed_tracks == tracks) return false;
            if (!parse_track(data, body, body + len, raw, raw_controls, raw_pitches,
                             tempos, end_tick)) {
                return false;
            }
            ++parsed_tracks;
        } else if (data[pos] == 'M' && data[pos + 1] == 'T' && data[pos + 2] == 'h' &&
                   data[pos + 3] == 'd') {
            return false;  // The sole header must be the first chunk.
        }
        pos = body + len;
    }
    if (parsed_tracks != tracks) return false;

    if (parsed.ticks_per_frame == 0) index_tempos(tempos, parsed.ticks_per_quarter);

    parsed.controls.reserve(raw_controls.size());
    for (const RawControl& c : raw_controls) {
        MidiControlEvent e;
        e.time = seconds_at(c.tick, parsed, tempos);
        e.controller = c.controller;
        e.value = c.value;
        parsed.controls.push_back(e);
    }
    std::stable_sort(parsed.controls.begin(), parsed.controls.end(),
                     [](const MidiControlEvent& a, const MidiControlEvent& b) {
                         return a.time < b.time;
                     });

    parsed.pitch_bends.reserve(raw_pitches.size());
    for (const RawPitch& p : raw_pitches) {
        MidiPitchEvent e;
        e.time = seconds_at(p.tick, parsed, tempos);
        e.semitones = p.semitones;
        parsed.pitch_bends.push_back(e);
    }
    std::stable_sort(parsed.pitch_bends.begin(), parsed.pitch_bends.end(),
                     [](const MidiPitchEvent& a, const MidiPitchEvent& b) {
                         return a.time < b.time;
                     });

    parsed.notes.reserve(raw.size());
    for (const RawNote& n : raw) {
        MidiNoteEvent e;
        e.time = seconds_at(n.tick, parsed, tempos);
        e.note = n.note;
        e.velocity = n.velocity;
        e.on = n.on;
        parsed.notes.push_back(e);
    }
    // Note-offs before note-ons at the same timestamp (legato retrigger).
    std::stable_sort(parsed.notes.begin(), parsed.notes.end(),
                     [](const MidiNoteEvent& a, const MidiNoteEvent& b) {
                         if (a.time != b.time) return a.time < b.time;
                         return static_cast<int>(a.on) < static_cast<int>(b.on);
                     });
    parsed.duration = seconds_at(end_tick, parsed, tempos);
    out = std::move(parsed);
    return true;
}

}  // namespace resonance
