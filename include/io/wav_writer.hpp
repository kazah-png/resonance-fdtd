// SPDX-License-Identifier: MIT
// RIFF/WAVE writer supporting IEEE float32 and 24-bit PCM.
#pragma once

#include <cstdint>
#include <fstream>
#include <string>

namespace resonance {

class WavWriter {
public:
    enum class Format { Float32, Pcm24 };

    WavWriter() = default;
    ~WavWriter();
    WavWriter(const WavWriter&) = delete;
    WavWriter& operator=(const WavWriter&) = delete;

    bool open(const std::string& path, int sample_rate, int channels, Format format);
    bool write(const float* interleaved, std::size_t frames);
    bool close();

    bool is_open() const noexcept { return file_.is_open(); }
    std::uint64_t frames_written() const noexcept { return frames_written_; }
    int channels() const noexcept { return channels_; }

private:
    std::ofstream file_{};
    int sample_rate_ = 48000;
    int channels_ = 2;
    int bits_ = 32;
    Format format_ = Format::Float32;
    std::uint64_t frames_written_ = 0;
    std::uint64_t data_bytes_ = 0;
    std::streampos data_size_offset_{};
    std::streampos fact_offset_{};
    bool finalized_ = false;
};

bool wav_is_little_endian() noexcept;

}  // namespace resonance
