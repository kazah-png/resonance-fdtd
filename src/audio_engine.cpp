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
    cfg.gong.nx = 49;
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
    cfg.board.nx = 49;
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
    cfg.room.decimation = 3;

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

        // Four octave pools, four voices each: A1 (55 Hz) to A5 (880 Hz).
        // Each pool shares one string gauge and cell size; voices are retuned
        // by changing c0.  All buffers are allocated here, never in the
        // audio callback.
        constexpr double kBaseHz = 55.0;
        constexpr double kStringC0 = 143.0;
        constexpr double kStringH = 0.00508;
        for (int p = 0; p < kPools; ++p) {
            const double top = kBaseHz * std::pow(2.0, p + 1);
            const double length = kStringC0 / (2.0 * top);
            const int nodes =
                std::max(9, static_cast<int>(std::lround(length / kStringH)) + 1);
            StringConfig sc = cfg_.string;
            sc.length = length;
            sc.nodes = nodes;
            sc.fundamental = top;
            for (int v = 0; v < kVoicesPerPool; ++v) {
                Voice& voice = voices_[static_cast<std::size_t>(p * kVoicesPerPool + v)];
                voice.string.configure(sc);
                voice.binaural.configure(cfg_.sample_rate);
                voice.binaural.set_source(0.0f);
                voice.note = -1;
                voice.key = -1;
                voice.pending_release = false;
                voice.age = 0;
                voice.pan = 0.5f;
            }
        }
        voice_counter_ = 0;
        sustain_ = false;
        lead_hz_ = cfg_.string.fundamental;
        bend_semitones_ = 0.0f;
        mod_depth_ = 0.0f;
        mod_phase_ = 0.0;
        mod_divider_ = 0;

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
        room_hp_side_ = Biquad::highpass(cfg_.sample_rate, 170.0, 0.707);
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
            lead_hz_ = cmd.a;
            string_.set_fundamental(lead_hz_ *
                                    std::pow(2.0, bend_semitones_ / 12.0));
            break;
        case Command::Type::Azimuth:
            azimuth_deg_ = cmd.a;
            binaural_.set_source(static_cast<float>(azimuth_deg_ * kDegToRad));
            break;
        case Command::Type::Reset:
            gong_.reset();
            board_.reset();
            string_.reset();
            for (Voice& v : voices_) {
                v.string.reset();
                v.binaural.reset();
                v.note = -1;
                v.key = -1;
                v.pending_release = false;
                v.age = 0;
            }
            sustain_ = false;
            bend_semitones_ = 0.0f;
            mod_depth_ = 0.0f;
            mod_phase_ = 0.0;
            mod_divider_ = 0;
            lead_hz_ = cfg_.string.fundamental;
            string_.set_fundamental(lead_hz_);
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
            room_hp_side_.reset();
            room_send_hp_.reset();
            break;
        case Command::Type::SetMasterGain:
            cfg_.master_gain = std::clamp(static_cast<double>(cmd.a), 0.0, 2.0);
            break;
        case Command::Type::NoteOn:
            note_on(static_cast<int>(std::lround(cmd.a)), cmd.b);
            break;
        case Command::Type::NoteOff:
            note_off(static_cast<int>(std::lround(cmd.a)));
            break;
        case Command::Type::AllNotesOff:
            all_notes_off();
            break;
        case Command::Type::SustainOn:
            sustain_on();
            break;
        case Command::Type::SustainOff:
            sustain_off();
            break;
        case Command::Type::PitchBend:
            set_pitch_bend(cmd.a);
            break;
        case Command::Type::Modulation:
            set_modulation(cmd.a);
            break;
    }
}

int AudioEngine::held_notes() const noexcept {
    int count = 0;
    for (const Voice& v : voices_) {
        if (v.note >= 0 && !v.pending_release) ++count;
    }
    return count;
}

void AudioEngine::note_on(int midi_note, float velocity) noexcept {
    if (velocity <= 0.0f) {
        note_off(midi_note);
        return;
    }
    const int key = std::clamp(midi_note, 0, 127);
    int note = key;
    while (note < 33) note += 12;
    while (note > 81) note -= 12;
    if (note < 33 || note > 81) return;
    const double f = 440.0 * std::pow(2.0, (note - 69) / 12.0);

    // Re-striking a key still held by the pedal reuses its voice.
    Voice* target = nullptr;
    for (Voice& v : voices_) {
        if (v.key == key && v.pending_release) {
            target = &v;
            break;
        }
    }
    if (target == nullptr) {
        const int pool = std::clamp(
            static_cast<int>(std::floor(std::log2(f / 55.0))), 0, kPools - 1);
        const int base = pool * kVoicesPerPool;
        int slot = -1;
        float quietest = 1.0e9f;
        for (int v = 0; v < kVoicesPerPool; ++v) {
            const Voice& voice = voices_[static_cast<std::size_t>(base + v)];
            if (voice.note >= 0) continue;
            const float amp = voice.string.max_amplitude();
            if (amp < quietest) {
                quietest = amp;
                slot = v;
            }
        }
        if (slot < 0) {
            std::uint64_t oldest = std::numeric_limits<std::uint64_t>::max();
            for (int v = 0; v < kVoicesPerPool; ++v) {
                const Voice& voice = voices_[static_cast<std::size_t>(base + v)];
                if (voice.age < oldest) {
                    oldest = voice.age;
                    slot = v;
                }
            }
        }
        target = &voices_[static_cast<std::size_t>(base + slot)];
    }

    Voice& voice = *target;
    voice.pending_release = false;
    voice.key = key;
    voice.string.set_damper(1.0f);
    voice.string.reset();
    voice.base_hz = f;
    voice.string.set_fundamental(f * std::pow(2.0, bend_semitones_ / 12.0));
    const float pos = 0.14f + 0.04f * static_cast<float>(note % 5) / 4.0f;
    const float amp = 0.0008f + 0.0030f * std::clamp(velocity, 0.0f, 1.0f);
    voice.string.pluck(pos, amp);
    voice.note = note;
    voice.age = ++voice_counter_;
    voice.pan = std::clamp(static_cast<float>(note - 33) / 48.0f, 0.0f, 1.0f);
    voice.binaural.set_source((voice.pan - 0.5f) * 2.2f);
}

void AudioEngine::note_off(int midi_note) noexcept {
    for (Voice& v : voices_) {
        if (v.key != midi_note || v.pending_release) continue;
        if (sustain_) {
            v.pending_release = true;
        } else {
            v.string.set_damper(0.9994f);
            v.note = -1;
            v.key = -1;
        }
    }
}

void AudioEngine::all_notes_off() noexcept {
    for (Voice& v : voices_) {
        if (v.note >= 0) {
            v.string.set_damper(0.9994f);
            v.note = -1;
            v.key = -1;
            v.pending_release = false;
        }
    }
    sustain_ = false;
}

void AudioEngine::sustain_on() noexcept { sustain_ = true; }

void AudioEngine::sustain_off() noexcept {
    sustain_ = false;
    for (Voice& v : voices_) {
        if (!v.pending_release) continue;
        v.string.set_damper(0.9994f);
        v.note = -1;
        v.key = -1;
        v.pending_release = false;
    }
}

void AudioEngine::set_pitch_bend(float semitones) noexcept {
    bend_semitones_ = std::clamp(semitones, -2.0f, 2.0f);
    apply_expression();
}

void AudioEngine::set_modulation(float depth) noexcept {
    mod_depth_ = std::clamp(depth, 0.0f, 1.0f);
    if (mod_depth_ == 0.0f) apply_expression();
}

void AudioEngine::apply_expression() noexcept {
    const double lfo = static_cast<double>(mod_depth_) * 0.15 * std::sin(mod_phase_);
    const double ratio = std::pow(2.0, (bend_semitones_ + lfo) / 12.0);
    for (Voice& v : voices_) {
        if (v.note >= 0 && v.base_hz > 0.0) {
            v.string.set_fundamental(v.base_hz * ratio);
        }
    }
    if (lead_hz_ > 0.0) string_.set_fundamental(lead_hz_ * ratio);
}

void AudioEngine::process_voices(float& direct_left, float& direct_right) noexcept {
    direct_left = 0.0f;
    direct_right = 0.0f;
    const float gain = static_cast<float>(cfg_.gain_string) * 0.30f;
    for (Voice& v : voices_) {
        if (v.age == 0 && v.note < 0) continue;
        v.string.step();
        const float bv = v.string.bridge_velocity();
        if (v.note >= 0 || std::abs(bv) > 1.0e-10f) {
            board_.add_force(0.30 + 0.40 * v.pan, 0.42,
                             bv * static_cast<float>(cfg_.string_to_board) * 0.35f);
        }
        const float s = v.string.pickup(0.24) * gain;
        float vl = 0.0f;
        float vr = 0.0f;
        v.binaural.process(s, vl, vr);
        direct_left += vl;
        direct_right += vr;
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
        while (midi_queue_.pop(cmd)) handle(cmd);

        if (mod_depth_ > 0.0f) {
            mod_phase_ += 6.283185307179586 * 5.2 / cfg_.sample_rate;
            if (mod_phase_ > 6.283185307179586) mod_phase_ -= 6.283185307179586;
            if (++mod_divider_ >= 32) {
                mod_divider_ = 0;
                apply_expression();
            }
        }

        string_.step();
        const float bridge_v = string_.bridge_velocity();
        board_.add_force(0.78, 0.42, bridge_v * static_cast<float>(cfg_.string_to_board));

        float voice_left = 0.0f;
        float voice_right = 0.0f;
        process_voices(voice_left, voice_right);

        gong_.step();
        board_.step();

        const float gong_raw = gong_.pickup_velocity(0.41, 0.57);
        const float gong_voiced = gong_air_.process(gong_presence_.process(
            gong_notch_.process(gong_hp_.process(gong_raw))));
        const float g = gong_voiced * static_cast<float>(cfg_.gain_gong);
        const float board_l = board_.pickup(0.34, 0.38);
        const float board_r = board_.pickup(0.69, 0.57);
        const float board_mid = 0.5f * (board_l + board_r);
        const float b = board_mid * static_cast<float>(cfg_.gain_board);
        const float side_l =
            (board_l - board_mid) * static_cast<float>(cfg_.gain_board * cfg_.stereo_width);
        const float side_r =
            (board_r - board_mid) * static_cast<float>(cfg_.gain_board * cfg_.stereo_width);
        const float s = string_.pickup(0.22) * static_cast<float>(cfg_.gain_string);

        const float rad = room_send_hp_.process(
            0.5f * (gong_.pickup_velocity(0.45, 0.50) +
                    board_.pickup_velocity(0.70, 0.30)));
        room_.add_source(0.5, 0.5, 0.22,
                         rad * static_cast<float>(cfg_.plate_to_room));
        room_.step();
        float rv = 0.0f;
        float rside = 0.0f;
        if (cfg_.enable_room) {
            const float room_l = room_.microphone_at(0.36, 0.55, 0.62);
            const float room_r = room_.microphone_at(0.64, 0.55, 0.62);
            const float room_mid = 0.5f * (room_l + room_r);
            const float room_side = 0.5f * (room_l - room_r);
            const float gain_room = static_cast<float>(cfg_.gain_room);
            rv = room_hp_.process(room_mid) * gain_room;
            rside = room_hp_side_.process(room_side) * gain_room * 1.6f;
        }

        float mono = g + b + s + rv;
        float l = 0.0f;
        float r = 0.0f;
        binaural_.process(mono, l, r);
        l = dc_left_.process(l + voice_left + side_l + rside) *
            static_cast<float>(cfg_.master_gain);
        r = dc_right_.process(r + voice_right + side_r - rside) *
            static_cast<float>(cfg_.master_gain);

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
    schedule.reserve(13);  // The fixed demo below contains thirteen commands.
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
    os << "RESONANCE-FDTD 1.4.0";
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
