// SPDX-License-Identifier: MIT
#include "io/audio_engine.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

#if defined(__x86_64__) || defined(__i386__) || defined(_M_X64) || defined(_M_IX86)
#include <xmmintrin.h>
#endif

namespace resonance {
namespace {

constexpr double kDegToRad = 0.017453292519943295;

inline float soft_clip(float x) noexcept {
    if (x > 3.0f) x = 3.0f;
    if (x < -3.0f) x = -3.0f;
    const float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

}  // namespace

EngineConfig default_engine_config() {
    EngineConfig cfg;
    cfg.sample_rate = 48000.0;

    cfg.gong.sample_rate = cfg.sample_rate;
    cfg.gong.nx = 73;
    cfg.gong.ny = 73;
    cfg.gong.length_x = 0.72;
    cfg.gong.length_y = 0.72;
    cfg.gong.wave_speed = 110.0;
    cfg.gong.stiffness = 1.40;
    cfg.gong.t60 = 9.0;
    cfg.gong.hf_damping = 1.5e-4;
    cfg.gong.boundary = BoundaryCondition::FreeEdge;
    cfg.gong.strike_sigma_cells = 0.6;
    cfg.gong.oversample = 1;

    cfg.board.sample_rate = cfg.sample_rate;
    cfg.board.nx = 57;
    cfg.board.ny = 43;
    cfg.board.length_x = 0.60;
    cfg.board.length_y = 0.45;
    cfg.board.wave_speed = 240.0;
    cfg.board.stiffness = 0.55;
    cfg.board.t60 = 1.7;
    cfg.board.hf_damping = 2.5e-3;
    cfg.board.boundary = BoundaryCondition::Clamped;
    cfg.board.oversample = 1;

    cfg.string.sample_rate = cfg.sample_rate;
    cfg.string.nodes = 129;
    cfg.string.length = 0.65;
    cfg.string.fundamental = 110.0;
    cfg.string.stiffness = 0.35;
    cfg.string.t60 = 2.4;
    cfg.string.nonlinearity = 2500.0;

    cfg.room.sample_rate = cfg.sample_rate;
    cfg.room.nx = 32;
    cfg.room.ny = 24;
    cfg.room.nz = 20;
    cfg.room.cell_size = 0.06;
    cfg.room.wave_speed = 343.0;
    cfg.room.t60 = 2.0;
    cfg.room.wall_reflection = 0.88;
    cfg.room.hf_absorption = 0.28;
    cfg.room.decimation = 2;

    cfg.gain_gong = 75.0;
    cfg.gain_board = 1600.0;
    cfg.gain_string = 110.0;
    cfg.gain_room = 1.2;
    cfg.plate_to_room = 0.045;
    cfg.string_to_board = 700.0;
    cfg.master_gain = 0.8;
    cfg.highpass_hz = 38.0;
    cfg.enable_room = true;
    return cfg;
}

EngineConfig gong_preset_config() {
    EngineConfig cfg = default_engine_config();
    cfg.board.t60 = 0.4;
    cfg.string.t60 = 0.2;
    return cfg;
}

EngineConfig string_preset_config() {
    EngineConfig cfg = default_engine_config();
    cfg.gain_gong = 0.0;
    cfg.gain_room = 0.9;
    return cfg;
}

bool AudioEngine::init(const EngineConfig& cfg) {
    try {
        cfg_ = cfg;
        cfg_.sample_rate = std::max(8000.0, cfg_.sample_rate);
        gong_.configure(cfg_.gong);
        board_.configure(cfg_.board);
        string_.configure(cfg_.string);
        room_.configure(cfg_.room);
        binaural_.configure(cfg_.sample_rate);
        binaural_.set_source(0.0f);
        dc_left_ = DcBlocker{};
        dc_right_ = DcBlocker{};
        dc_left_.set_cutoff(cfg_.sample_rate, cfg_.highpass_hz);
        dc_right_.set_cutoff(cfg_.sample_rate, cfg_.highpass_hz);
        gong_hp_ = Biquad::highpass(cfg_.sample_rate, 65.0, 0.707);
        gong_notch_ = Biquad::peaking(cfg_.sample_rate, 114.0, 2.2, -12.0);
        gong_presence_ = Biquad::peaking(cfg_.sample_rate, 700.0, 0.7, 5.0);
        gong_air_ = Biquad::peaking(cfg_.sample_rate, 3000.0, 0.6, 6.0);
        room_hp_ = Biquad::highpass(cfg_.sample_rate, 170.0, 0.707);
        room_send_hp_ = Biquad::highpass(cfg_.sample_rate, 190.0, 0.707);
        azimuth_deg_ = 0.0;
        initialized_ = true;
        enable_denormal_flush();
        return true;
    } catch (...) {
        initialized_ = false;
        return false;
    }
}

void AudioEngine::handle(const Command& cmd) noexcept {
    switch (cmd.type) {
        case Command::Type::StrikeGong:
            gong_.strike(cmd.a, cmd.b, cmd.c, cmd.d > 0.0f ? cmd.d : 3.0);
            break;
        case Command::Type::StrikeBoard:
            board_.strike(cmd.a, cmd.b, cmd.c, cmd.d > 0.0f ? cmd.d : 2.0);
            break;
        case Command::Type::PluckString:
            string_.pluck(cmd.a, cmd.b);
            break;
        case Command::Type::BowString:
            string_.bow(cmd.a, cmd.b, cmd.c > 0.0f ? cmd.c : 3.0f,
                        cmd.d > 0.0f ? cmd.d : 600.0f);
            break;
        case Command::Type::Retune:
            string_.set_fundamental(cmd.a);
            break;
        case Command::Type::Azimuth:
            azimuth_deg_ = cmd.a;
            binaural_.set_source(static_cast<float>(azimuth_deg_ * kDegToRad));
            break;
        case Command::Type::Reset:
            gong_.reset();
            board_.reset();
            string_.reset();
            room_.reset();
            binaural_.reset();
            binaural_.set_source(static_cast<float>(azimuth_deg_ * kDegToRad));
            dc_left_.reset();
            dc_right_.reset();
            gong_hp_.reset();
            gong_notch_.reset();
            gong_presence_.reset();
            gong_air_.reset();
            room_hp_.reset();
            room_send_hp_.reset();
            break;
        case Command::Type::SetMasterGain:
            cfg_.master_gain = std::clamp(static_cast<double>(cmd.a), 0.0, 2.0);
            break;
    }
}

void AudioEngine::process(float* left, float* right, int frames) noexcept {
    if (!initialized_) {
        for (int i = 0; i < frames; ++i) {
            left[i] = 0.0f;
            right[i] = 0.0f;
        }
        return;
    }
    Command cmd;
    for (int i = 0; i < frames; ++i) {
        while (queue_.pop(cmd)) handle(cmd);

        string_.step();
        const float bridge_v = string_.bridge_velocity();
        board_.add_force(0.78, 0.42, bridge_v * static_cast<float>(cfg_.string_to_board));

        gong_.step();
        board_.step();

        const float gong_raw = gong_.pickup_velocity(0.41, 0.57);
        const float gong_voiced = gong_air_.process(gong_presence_.process(
            gong_notch_.process(gong_hp_.process(gong_raw))));
        const float g = gong_voiced * static_cast<float>(cfg_.gain_gong);
        const float b = board_.pickup(0.72, 0.30) * static_cast<float>(cfg_.gain_board);
        const float s = string_.pickup(0.22) * static_cast<float>(cfg_.gain_string);

        const float rad = room_send_hp_.process(
            0.5f * (gong_.pickup_velocity(0.45, 0.50) +
                    board_.pickup_velocity(0.70, 0.30)));
        room_.add_source(0.5, 0.5, 0.22,
                         rad * static_cast<float>(cfg_.plate_to_room));
        room_.step();
        const float rv = cfg_.enable_room
                             ? room_hp_.process(room_.microphone()) *
                                   static_cast<float>(cfg_.gain_room)
                             : 0.0f;

        float mono = g + b + s + rv;
        float l = 0.0f;
        float r = 0.0f;
        binaural_.process(mono, l, r);
        l = dc_left_.process(l) * static_cast<float>(cfg_.master_gain);
        r = dc_right_.process(r) * static_cast<float>(cfg_.master_gain);

        left[i] = std::isfinite(l) ? soft_clip(l) : 0.0f;
        right[i] = std::isfinite(r) ? soft_clip(r) : 0.0f;
    }
}

bool AudioEngine::render(const std::string& path, double seconds,
                         const std::vector<ScheduledCommand>& schedule) {
    if (!initialized_ || seconds <= 0.0) return false;
    const double sr = cfg_.sample_rate;
    const std::size_t total = static_cast<std::size_t>(seconds * sr);
    if (total == 0) return false;

    std::vector<float> left(total, 0.0f);
    std::vector<float> right(total, 0.0f);

    std::size_t event_index = 0;
    constexpr int kBlock = 64;
    for (std::size_t start = 0; start < total; start += kBlock) {
        const double now = static_cast<double>(start) / sr;
        while (event_index < schedule.size() && schedule[event_index].time <= now) {
            queue(schedule[event_index].command);
            ++event_index;
        }
        const int n = static_cast<int>(std::min<std::size_t>(kBlock, total - start));
        process(left.data() + start, right.data() + start, n);
    }
    // Apply trailing events.
    while (event_index < schedule.size()) {
        queue(schedule[event_index].command);
        ++event_index;
    }

    double peak = 0.0;
    for (std::size_t i = 0; i < total; ++i) {
        if (!std::isfinite(left[i])) left[i] = 0.0f;
        if (!std::isfinite(right[i])) right[i] = 0.0f;
        peak = std::max(peak, std::abs(static_cast<double>(left[i])));
        peak = std::max(peak, std::abs(static_cast<double>(right[i])));
    }
    if (peak < 1.0e-7) return false;
    last_peak_ = peak;

    const double norm = 0.9 / peak;
    const std::size_t fade = std::min<std::size_t>(total / 2, static_cast<std::size_t>(0.02 * sr));
    std::vector<float> interleaved(total * 2, 0.0f);
    for (std::size_t i = 0; i < total; ++i) {
        double fade_gain = 1.0;
        if (i + fade >= total && fade > 0) {
            fade_gain = static_cast<double>(total - 1 - i) / static_cast<double>(fade);
            fade_gain = std::clamp(fade_gain, 0.0, 1.0);
        }
        interleaved[2 * i] =
            static_cast<float>(std::clamp(static_cast<double>(left[i]) * norm * fade_gain,
                                          -1.0, 1.0));
        interleaved[2 * i + 1] =
            static_cast<float>(std::clamp(static_cast<double>(right[i]) * norm * fade_gain,
                                          -1.0, 1.0));
    }

    WavWriter writer;
    if (!writer.open(path, static_cast<int>(sr), 2, WavWriter::Format::Float32)) {
        return false;
    }
    constexpr std::size_t kWriteFrames = 4096;
    for (std::size_t i = 0; i < total; i += kWriteFrames) {
        const std::size_t n = std::min(kWriteFrames, total - i);
        if (!writer.write(interleaved.data() + 2 * i, n)) return false;
    }
    return writer.close();
}

std::vector<ScheduledCommand> demo_schedule() {
    std::vector<ScheduledCommand> schedule;
    auto add = [&schedule](double t, Command::Type type, float a = 0.0f, float b = 0.0f,
                           float c = 0.0f, float d = 0.0f) {
        Command cmd;
        cmd.type = type;
        cmd.a = a;
        cmd.b = b;
        cmd.c = c;
        cmd.d = d;
        schedule.push_back({t, cmd});
    };

    add(0.05, Command::Type::Retune, 110.0f);
    add(0.10, Command::Type::Azimuth, -14.0f);
    add(0.12, Command::Type::PluckString, 0.18f, 0.0032f);
    add(0.70, Command::Type::PluckString, 0.24f, 0.0021f);
    add(1.18, Command::Type::BowString, 0.12f, 0.22f, 3.2f, 850.0f);
    add(2.15, Command::Type::Azimuth, 30.0f);
    add(2.28, Command::Type::StrikeGong, 0.38f, 0.44f, 3200.0f, 1.2f);
    add(3.05, Command::Type::Azimuth, -38.0f);
    add(3.18, Command::Type::StrikeGong, 0.60f, 0.55f, 2600.0f, 1.5f);
    add(4.05, Command::Type::Azimuth, 6.0f);
    add(4.18, Command::Type::Retune, 98.0f);
    add(4.24, Command::Type::PluckString, 0.16f, 0.0028f);
    add(5.15, Command::Type::StrikeGong, 0.45f, 0.35f, 1800.0f, 1.0f);

    std::sort(schedule.begin(), schedule.end(),
              [](const ScheduledCommand& a, const ScheduledCommand& b) {
                  return a.time < b.time;
              });
    return schedule;
}

bool AudioEngine::render_demo(const std::string& path) {
    return render(path, 6.4, demo_schedule());
}

void enable_denormal_flush() noexcept {
#if defined(__x86_64__) || defined(__i386__) || defined(_M_X64) || defined(_M_IX86)
    _mm_setcsr(_mm_getcsr() | 0x8040u);
#endif
}

std::string build_info() {
    std::ostringstream os;
    os << "RESONANCE-FDTD 1.0.0";
    os << " | SIMD: " << simd_backend();
#if defined(__clang__)
    os << " | compiler: clang " << __clang_major__ << "." << __clang_minor__;
#elif defined(__GNUC__)
    os << " | compiler: gcc " << __GNUC__ << "." << __GNUC_MINOR__;
#elif defined(_MSC_VER)
    os << " | compiler: msvc " << _MSC_VER;
#endif
    os << " | " << sizeof(void*) * 8 << "-bit";
    return os.str();
}

}  // namespace resonance
