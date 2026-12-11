// SPDX-License-Identifier: MIT
#include "io/wav_writer.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace resonance {
namespace {

void put_u16(std::ofstream& f, std::uint16_t v) {
    const char b[2] = {static_cast<char>(v & 0xFF), static_cast<char>((v >> 8) & 0xFF)};
    f.write(b, 2);
}

void put_u32(std::ofstream& f, std::uint32_t v) {
    const char b[4] = {static_cast<char>(v & 0xFF), static_cast<char>((v >> 8) & 0xFF),
                       static_cast<char>((v >> 16) & 0xFF),
                       static_cast<char>((v >> 24) & 0xFF)};
    f.write(b, 4);
}

}  // namespace

bool wav_is_little_endian() noexcept {
    const std::uint16_t probe = 0x0102;
    std::uint8_t bytes[2];
    std::memcpy(bytes, &probe, sizeof(probe));
    return bytes[0] == 0x02;
}

WavWriter::~WavWriter() {
    if (file_.is_open()) close();
}

bool WavWriter::open(const std::string& path, int sample_rate, int channels,
                     Format format) {
    if (channels < 1 || channels > 8 || sample_rate < 1000) return false;
    if (file_.is_open()) close();

    format_ = format;
    bits_ = (format_ == Format::Float32) ? 32 : 24;
    channels_ = channels;
    sample_rate_ = sample_rate;
    frames_written_ = 0;
    data_bytes_ = 0;
    finalized_ = false;

    file_.open(path, std::ios::binary | std::ios::trunc);
    if (!file_.is_open()) return false;

    const std::uint16_t block_align =
        static_cast<std::uint16_t>(channels_ * bits_ / 8);
    const std::uint32_t byte_rate =
        static_cast<std::uint32_t>(sample_rate_ * block_align);

    file_.write("RIFF", 4);
    put_u32(file_, 0);  // patched at close
    file_.write("WAVE", 4);
    file_.write("fmt ", 4);
    put_u32(file_, 16);
    put_u16(file_, (format_ == Format::Float32) ? 3 : 1);
    put_u16(file_, static_cast<std::uint16_t>(channels_));
    put_u32(file_, static_cast<std::uint32_t>(sample_rate_));
    put_u32(file_, byte_rate);
    put_u16(file_, block_align);
    put_u16(file_, static_cast<std::uint16_t>(bits_));

    if (format_ == Format::Float32) {
        file_.write("fact", 4);
        put_u32(file_, 4);
        fact_offset_ = file_.tellp();
        put_u32(file_, 0);  // sample count, patched at close
    }

    file_.write("data", 4);
    data_size_offset_ = file_.tellp();
    put_u32(file_, 0);  // patched at close

    return file_.good();
}

bool WavWriter::write(const float* interleaved, std::size_t frames) {
    if (!file_.is_open() || finalized_ || interleaved == nullptr) return false;
    if (frames == 0) return true;

    const std::size_t samples = frames * static_cast<std::size_t>(channels_);
    const std::uint64_t added = static_cast<std::uint64_t>(samples) * (bits_ / 8);
    if (data_bytes_ + added > 0xFFFFFFFFu) return false;

    if (format_ == Format::Float32) {
        const bool le = wav_is_little_endian();
        for (std::size_t i = 0; i < samples; ++i) {
            std::uint32_t bits = 0;
            const float x = interleaved[i];
            std::memcpy(&bits, &x, sizeof(bits));
            if (!le) bits = (bits >> 24) | ((bits >> 8) & 0xFF00u) |
                            ((bits << 8) & 0xFF0000u) | (bits << 24);
            const char b[4] = {static_cast<char>(bits & 0xFF),
                               static_cast<char>((bits >> 8) & 0xFF),
                               static_cast<char>((bits >> 16) & 0xFF),
                               static_cast<char>((bits >> 24) & 0xFF)};
            file_.write(b, 4);
        }
    } else {
        for (std::size_t i = 0; i < samples; ++i) {
            const float x = std::clamp(interleaved[i], -1.0f, 1.0f);
            const std::int32_t s =
                static_cast<std::int32_t>(std::lrintf(x * 8388607.0f));
            const char b[3] = {static_cast<char>(s & 0xFF),
                               static_cast<char>((s >> 8) & 0xFF),
                               static_cast<char>((s >> 16) & 0xFF)};
            file_.write(b, 3);
        }
    }

    data_bytes_ += added;
    frames_written_ += frames;
    return file_.good();
}

bool WavWriter::close() {
    if (!file_.is_open()) return false;
    if (!finalized_) {
        const std::uint32_t data_size =
            static_cast<std::uint32_t>(std::min<std::uint64_t>(data_bytes_, 0xFFFFFFFFu));
        const std::uint32_t riff_size =
            data_size + ((format_ == Format::Float32) ? 48u : 36u);

        file_.seekp(4);
        put_u32(file_, riff_size);
        file_.seekp(data_size_offset_);
        put_u32(file_, data_size);
        if (format_ == Format::Float32) {
            file_.seekp(fact_offset_);
            put_u32(file_, static_cast<std::uint32_t>(
                               std::min<std::uint64_t>(frames_written_, 0xFFFFFFFFu)));
        }
        file_.seekp(0, std::ios::end);
        finalized_ = true;
    }
    file_.flush();
    file_.close();
    return true;
}

}  // namespace resonance
