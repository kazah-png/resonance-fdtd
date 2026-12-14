// SPDX-License-Identifier: MIT
// RESONANCE-FDTD - lock-free real-time engine and offline renderer.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "dsp/biquad.hpp"
#include "dsp/ring_buffer.hpp"
#include "io/wav_writer.hpp"
#include "physics/plate_2d.hpp"
#include "physics/room_3d.hpp"
#include "physics/string_nl.hpp"
#include "spatial/binaural.hpp"

namespace resonance {

struct Command {
    enum class Type : std::uint8_t {
        StrikeGong,
        StrikeBoard,
        PluckString,
        BowString,
        Retune,
        Azimuth,
        Reset,
        SetMasterGain,
        NoteOn,
        NoteOff,
        AllNotesOff,
        SustainOn,
        SustainOff,
        PitchBend,
        Modulation,
    };

    Type type = Type::Reset;
    float a = 0.0f;
    float b = 0.0f;
    float c = 0.0f;
    float d = 0.0f;
};

struct EngineConfig {
    double sample_rate = 48000.0;
    PlateConfig gong{};
    PlateConfig board{};
    StringConfig string{};
    RoomConfig room{};

    double gain_gong = 2400.0;
    double gain_board = 1400.0;
    double gain_string = 110.0;
    double gain_room = 1.2;
    double plate_to_room = 0.05;
    double string_to_board = 700.0;
    double master_gain = 0.8;
    double highpass_hz = 30.0;
    double stereo_width = 1.0;  // soundboard stereo pickup width
    bool enable_room = true;
};

EngineConfig default_engine_config();
EngineConfig gong_preset_config();
EngineConfig string_preset_config();

struct ScheduledCommand {
    double time = 0.0;
    Command command{};
};

// Six-second scripted scene used by the demo WAV and realtime mode.
std::vector<ScheduledCommand> demo_schedule();

class AudioEngine {
public:
    AudioEngine() = default;
    AudioEngine(const AudioEngine&) = delete;
    AudioEngine& operator=(const AudioEngine&) = delete;

    bool init(const EngineConfig& cfg);

    // Producer side (UI / scheduler thread).  Never blocks, never allocates.
    bool queue(const Command& cmd) noexcept { return queue_.push(cmd); }
    // Second single-producer queue for the live MIDI input callback thread.
    bool queue_midi(const Command& cmd) noexcept { return midi_queue_.push(cmd); }

    // Audio callback.  No allocation, no locks, no syscalls.
    void process(float* left, float* right, int frames) noexcept;

    // Offline render.  Applies a sample-accurate event schedule, normalises the
    // final peak to 0.9 and writes a 32-bit float WAV.
    bool render(const std::string& path, double seconds,
                const std::vector<ScheduledCommand>& schedule);

    bool render_demo(const std::string& path);

    const EngineConfig& config() const noexcept { return cfg_; }
    const PlateDiagnostics& gong_diagnostics() const noexcept {
        return gong_.diagnostics();
    }
    const PlateDiagnostics& board_diagnostics() const noexcept {
        return board_.diagnostics();
    }
    const StringDiagnostics& string_diagnostics() const noexcept {
        return string_.diagnostics();
    }
    const RoomDiagnostics& room_diagnostics() const noexcept {
        return room_.diagnostics();
    }
    bool initialized() const noexcept { return initialized_; }
    double last_render_peak() const noexcept { return last_peak_; }
    int held_notes() const noexcept;  // polyphonic voices currently held

private:
    void handle(const Command& cmd) noexcept;
    void process_frame(float& out_left, float& out_right) noexcept;
    void note_on(int midi_note, float velocity) noexcept;
    void note_off(int midi_note) noexcept;
    void all_notes_off() noexcept;
    void sustain_on() noexcept;
    void sustain_off() noexcept;
    void set_pitch_bend(float semitones) noexcept;
    void set_modulation(float depth) noexcept;
    void apply_expression() noexcept;
    void process_voices(float& direct_left, float& direct_right) noexcept;

    struct Voice {
        StringNL string{};
        Binaural binaural{};
        int note = -1;  // transposed note used for pitch/pan
        int key = -1;   // original MIDI key, for note-off matching
        double base_hz = 0.0;
        bool pending_release = false;
        std::uint64_t age = 0;
        float pan = 0.5f;
    };
    static constexpr int kVoicesPerPool = 4;
    static constexpr int kPools = 4;
    static constexpr int kMaxVoices = kPools * kVoicesPerPool;

    EngineConfig cfg_{};
    Plate2D gong_{};
    Plate2D board_{};
    StringNL string_{};
    std::array<Voice, kMaxVoices> voices_{};
    std::uint64_t voice_counter_ = 0;
    Room3D room_{};
    Binaural binaural_{};
    SpscRingBuffer<Command, 256> queue_{};
    SpscRingBuffer<Command, 256> midi_queue_{};
    DcBlocker dc_left_{};
    DcBlocker dc_right_{};
    Biquad gong_hp_{};
    Biquad gong_notch_{};
    Biquad gong_presence_{};
    Biquad gong_air_{};
    Biquad room_hp_{};
    Biquad room_hp_side_{};
    Biquad room_send_hp_{};
    double azimuth_deg_ = 0.0;
    double lead_hz_ = 110.0;
    float bend_semitones_ = 0.0f;
    float mod_depth_ = 0.0f;
    double mod_phase_ = 0.0;
    int mod_divider_ = 0;
    bool sustain_ = false;
    double last_peak_ = 0.0;
    bool initialized_ = false;
};

// Flush denormals to zero on x86 to keep long decays cheap.
void enable_denormal_flush() noexcept;

// Human readable build/feature string.
std::string build_info();

}  // namespace resonance
