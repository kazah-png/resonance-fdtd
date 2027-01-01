// SPDX-License-Identifier: MIT
// RESONANCE-FDTD command line controller.
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "io/audio_engine.hpp"
#include "io/midi_file.hpp"
#include "io/midi_input.hpp"

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#include <conio.h>
#endif

namespace {

using resonance::AudioEngine;
using resonance::Command;
using resonance::EngineConfig;
using resonance::ScheduledCommand;

void print_help() {
    std::cout
        << "RESONANCE-FDTD - real-time FDTD physical modelling synthesizer\n\n"
        << "Usage:\n"
        << "  resonance-fdtd --render-demo <file.wav>      6.4 s stereo demo\n"
        << "  resonance-fdtd --render <preset> <file.wav>  preset: gong|string|bow|demo\n"
        << "  resonance-fdtd --render-midi <in.mid> <out.wav>  polyphonic SMF render\n"
        << "  resonance-fdtd --inspect-midi <in.mid>       framing metadata as JSON; no rendering\n"
        << "  resonance-fdtd --realtime                    live audio + keyboard control\n"
        << "  resonance-fdtd --midi-input                  live MIDI keyboard (Windows)\n"
        << "  resonance-fdtd --info                        build, SIMD and CFL report\n"
        << "  resonance-fdtd --help\n\n"
        << "Realtime keys:  g strike gong   p pluck string   b bow string\n"
        << "                1-8 polyphonic notes (C3..E5)   0 all notes off\n"
        << "                a/d azimuth     r reset          q quit\n";
}

int inspect_midi(const std::string& path) {
    resonance::MidiContainerInfo info;
    if (!resonance::inspect_midi_file(path, info)) {
        std::cerr << "MIDI container inspection failed\n";
        return 2;
    }
    // Only numeric framing metadata and fixed labels: no path,
    // chunk contents, event information or synthesis.
    std::cout << "{\"schema\":1,\"container\":\""
              << (info.rmid ? "RMID" : "SMF") << "\",\"format\":" << info.format
              << ",\"track_count\":" << info.track_count
              << ",\"division\":" << info.division
              << ",\"header_payload_bytes\":" << info.header_payload_bytes
              << ",\"smf_offset\":" << info.smf_offset
              << ",\"smf_bytes\":" << info.smf_bytes
              << ",\"track_payload_bytes\":" << info.track_payload_bytes
              << ",\"opaque_smf_chunks\":" << info.opaque_smf_chunks
              << ",\"opaque_riff_chunks\":" << info.opaque_riff_chunks
              << ",\"ticks_per_quarter\":" << info.ticks_per_quarter
              << ",\"ticks_per_frame\":" << info.ticks_per_frame
              << ",\"smpte_frames_per_second\":"
              << std::setprecision(std::numeric_limits<double>::max_digits10)
              << info.smpte_frames_per_second
              << ",\"events_validated\":false}\n";
    return 0;
}

void add_event(std::vector<ScheduledCommand>& schedule, double t, Command::Type type,
               float a = 0.0f, float b = 0.0f, float c = 0.0f, float d = 0.0f) {
    Command cmd;
    cmd.type = type;
    cmd.a = a;
    cmd.b = b;
    cmd.c = c;
    cmd.d = d;
    schedule.push_back({t, cmd});
}

int render_preset(const std::string& preset, const std::string& path) {
    EngineConfig cfg;
    double seconds = 6.0;
    std::vector<ScheduledCommand> schedule;

    if (preset == "gong") {
        cfg = resonance::gong_preset_config();
        seconds = 7.0;
        add_event(schedule, 0.10, Command::Type::Azimuth, 25.0f);
        add_event(schedule, 0.15, Command::Type::StrikeGong, 0.36f, 0.42f, 3200.0f, 4.0f);
        add_event(schedule, 1.80, Command::Type::StrikeGong, 0.62f, 0.55f, 2200.0f, 4.0f);
        add_event(schedule, 3.60, Command::Type::StrikeGong, 0.45f, 0.32f, 1700.0f, 3.0f);
    } else if (preset == "string") {
        cfg = resonance::string_preset_config();
        seconds = 6.0;
        add_event(schedule, 0.05, Command::Type::Retune, 110.0f);
        add_event(schedule, 0.10, Command::Type::Azimuth, -10.0f);
        add_event(schedule, 0.12, Command::Type::PluckString, 0.18f, 0.0035f);
        add_event(schedule, 1.30, Command::Type::PluckString, 0.26f, 0.0025f);
        add_event(schedule, 2.50, Command::Type::BowString, 0.12f, 0.24f, 3.2f, 1100.0f);
        add_event(schedule, 4.10, Command::Type::Retune, 98.0f);
        add_event(schedule, 4.20, Command::Type::PluckString, 0.16f, 0.0030f);
    } else if (preset == "bow") {
        cfg = resonance::string_preset_config();
        cfg.gain_room = 0.8;
        seconds = 4.5;
        add_event(schedule, 0.10, Command::Type::Retune, 147.0f);
        add_event(schedule, 0.15, Command::Type::BowString, 0.12f, 0.28f, 3.5f, 2200.0f);
        add_event(schedule, 0.85, Command::Type::Azimuth, 30.0f);
    } else if (preset == "demo") {
        cfg = resonance::default_engine_config();
        return [&]() {
            AudioEngine engine;
            if (!engine.init(cfg)) return 2;
            if (!engine.render_demo(path)) return 3;
            std::cout << "Wrote " << path << " (6.4 s, 48 kHz stereo, peak before norm "
                      << engine.last_render_peak() << ")\n";
            return 0;
        }();
    } else {
        std::cerr << "Unknown preset '" << preset << "'\n";
        return 2;
    }

    AudioEngine engine;
    if (!engine.init(cfg)) {
        std::cerr << "Failed to initialise the engine (check CFL parameters)\n";
        return 2;
    }
    if (!engine.render(path, seconds, schedule)) {
        std::cerr << "Render failed\n";
        return 3;
    }
    std::cout << "Wrote " << path << " (" << seconds << " s, 48 kHz stereo, peak before norm "
              << engine.last_render_peak() << ")\n";
    return 0;
}

int render_midi(const std::string& input, const std::string& output) {
    resonance::MidiFile midi;
    if (!resonance::load_midi_file(input, midi) ||
        (midi.notes.empty() && midi.controls.empty())) {
        std::cerr << "Could not read MIDI notes from " << input << "\n";
        return 2;
    }
    AudioEngine engine;
    if (!engine.init(resonance::default_engine_config())) {
        std::cerr << "Engine init failed\n";
        return 2;
    }
    std::vector<ScheduledCommand> schedule;
    schedule.reserve(midi.notes.size() + midi.controls.size() +
                     midi.pitch_bends.size());
    for (const auto& n : midi.notes) {
        Command c;
        c.type = n.on ? Command::Type::NoteOn : Command::Type::NoteOff;
        c.a = static_cast<float>(n.note);
        c.b = static_cast<float>(n.velocity) / 127.0f;
        schedule.push_back({n.time, c});
    }
    for (const auto& cc : midi.controls) {
        Command c;
        if (cc.controller == 64) {
            c.type = cc.value >= 64 ? Command::Type::SustainOn
                                    : Command::Type::SustainOff;
        } else if (cc.controller == 1) {
            c.type = Command::Type::Modulation;
            c.a = static_cast<float>(cc.value) / 127.0f;
        } else if (cc.controller == 120 || cc.controller == 123) {
            c.type = Command::Type::AllNotesOff;
        } else {
            continue;
        }
        schedule.push_back({cc.time, c});
    }
    for (const auto& pb : midi.pitch_bends) {
        Command c;
        c.type = Command::Type::PitchBend;
        c.a = static_cast<float>(pb.semitones);
        schedule.push_back({pb.time, c});
    }
    std::stable_sort(schedule.begin(), schedule.end(),
                     [](const ScheduledCommand& a, const ScheduledCommand& b) {
                         return a.time < b.time;
                     });
    const double seconds = midi.duration + 3.0;
    if (!engine.render(output, seconds, schedule)) {
        std::cerr << "Render failed\n";
        return 3;
    }
    std::cout << "Wrote " << output << " (" << seconds << " s, " << midi.notes.size()
              << " note events + " << midi.controls.size() << " CC + "
              << midi.pitch_bends.size() << " bend, peak before norm "
              << engine.last_render_peak() << ")\n";
    return 0;
}

int print_info() {
    AudioEngine engine;
    if (!engine.init(resonance::default_engine_config())) {
        std::cerr << "Engine init failed\n";
        return 2;
    }
    const auto& g = engine.gong_diagnostics();
    const auto& b = engine.board_diagnostics();
    const auto& s = engine.string_diagnostics();
    const auto& r = engine.room_diagnostics();

    std::cout << resonance::build_info() << "\n\n";
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Gong plate   : " << g.nx << "x" << g.ny << " nodes, h=" << g.h
              << " m, dt=" << g.dt * 1e6 << " us\n";
    std::cout << "               h_min=" << g.h_min << " m, CFL=" << g.courant
              << ", stable=" << (g.stable ? "yes" : "no");
    if (g.coarsened) std::cout << " (grid auto-coarsened)";
    std::cout << "\n";
    std::cout << "Soundboard   : " << b.nx << "x" << b.ny << " nodes, h=" << b.h
              << " m, h_min=" << b.h_min << ", CFL=" << b.courant << "\n";
    std::cout << "String       : " << s.nodes << " nodes, c0=" << s.c0
              << " m/s, h=" << s.h << " m, CFL=" << s.courant << "\n";
    std::cout << "Room         : " << r.nx << "x" << r.ny << "x" << r.nz << " nodes, h="
              << r.h << " m, decimation=" << r.decimation
              << ", CFL=" << r.courant << "\n";
    std::cout << "Polyphony    : 16 string voices (4 pools x 4), MIDI A1-A5\n";
    std::cout << "Sample rate  : 48000 Hz, stereo, lock-free SPSC command queue\n";
    return 0;
}

#if defined(_WIN32)
int run_realtime(AudioEngine& engine, int sample_rate, bool play_demo = true) {
    constexpr int kFrames = 512;
    constexpr int kBuffers = 4;

    WAVEFORMATEX wfx{};
    wfx.wFormatTag = WAVE_FORMAT_PCM;
    wfx.nChannels = 2;
    wfx.nSamplesPerSec = static_cast<DWORD>(sample_rate);
    wfx.wBitsPerSample = 16;
    wfx.nBlockAlign = 4;
    wfx.nAvgBytesPerSec = static_cast<DWORD>(sample_rate * 4);

    HWAVEOUT out = nullptr;
    if (waveOutOpen(&out, WAVE_MAPPER, &wfx, 0, 0, CALLBACK_NULL) != MMSYSERR_NOERROR) {
        std::cerr << "waveOutOpen failed (no default output device)\n";
        return 4;
    }

    std::array<std::vector<std::int16_t>, kBuffers> pcm;
    std::array<WAVEHDR, kBuffers> headers{};
    for (int i = 0; i < kBuffers; ++i) {
        pcm[i].assign(kFrames * 2, 0);
        headers[i].lpData = reinterpret_cast<LPSTR>(pcm[i].data());
        headers[i].dwBufferLength = static_cast<DWORD>(kFrames * 2 * sizeof(std::int16_t));
        headers[i].dwLoops = 0;
        waveOutPrepareHeader(out, &headers[i], sizeof(WAVEHDR));
        waveOutWrite(out, &headers[i], sizeof(WAVEHDR));
    }

    std::vector<float> left(kFrames, 0.0f);
    std::vector<float> right(kFrames, 0.0f);
    std::vector<ScheduledCommand> schedule;
    if (play_demo) schedule = resonance::demo_schedule();
    std::size_t event_index = 0;
    std::uint64_t played = 0;
    float azimuth = -14.0f;
    int gong_count = 0;
    bool quit = false;

    std::cout << "Realtime running.  g=gong  p=pluck  b=bow  a/d=azimuth  r=reset  q=quit\n";

    while (!quit) {
        if (_kbhit()) {
            const int key = _getch();
            switch (key) {
                case 'g':
                case 'G': {
                    const float x = 0.34f + 0.035f * static_cast<float>(gong_count % 5);
                    const float y = 0.44f + 0.02f * static_cast<float>(gong_count % 3);
                    ++gong_count;
                    Command c;
                    c.type = Command::Type::StrikeGong;
                    c.a = x;
                    c.b = y;
                    c.c = 2800.0f;
                    c.d = 3.0f;
                    engine.queue(c);
                    break;
                }
                case 'p':
                case 'P': {
                    Command r;
                    r.type = Command::Type::Retune;
                    r.a = 110.0f;
                    engine.queue(r);
                    Command c;
                    c.type = Command::Type::PluckString;
                    c.a = 0.2f;
                    c.b = 0.0032f;
                    engine.queue(c);
                    break;
                }
                case 'b':
                case 'B': {
                    Command c;
                    c.type = Command::Type::BowString;
                    c.a = 0.12f;
                    c.b = 0.24f;
                    c.c = 3.2f;
                    c.d = 900.0f;
                    engine.queue(c);
                    break;
                }
                case 'a':
                case 'A':
                    azimuth = std::max(-80.0f, azimuth - 12.0f);
                    {
                        Command c;
                        c.type = Command::Type::Azimuth;
                        c.a = azimuth;
                        engine.queue(c);
                    }
                    break;
                case 'd':
                case 'D':
                    azimuth = std::min(80.0f, azimuth + 12.0f);
                    {
                        Command c;
                        c.type = Command::Type::Azimuth;
                        c.a = azimuth;
                        engine.queue(c);
                    }
                    break;
                case 'r':
                case 'R': {
                    Command c;
                    c.type = Command::Type::Reset;
                    engine.queue(c);
                    break;
                }
                case '0': {
                    Command c;
                    c.type = Command::Type::AllNotesOff;
                    engine.queue(c);
                    break;
                }
                case '1':
                case '2':
                case '3':
                case '4':
                case '5':
                case '6':
                case '7':
                case '8': {
                    static const int notes[8] = {48, 52, 55, 60, 64, 67, 72, 76};
                    Command c;
                    c.type = Command::Type::NoteOn;
                    c.a = static_cast<float>(notes[key - '1']);
                    c.b = 0.9f;
                    engine.queue(c);
                    break;
                }
                case 'q':
                case 'Q':
                    quit = true;
                    break;
                default:
                    break;
            }
        }

        bool wrote = false;
        for (int i = 0; i < kBuffers; ++i) {
            if ((headers[i].dwFlags & WHDR_DONE) == 0) continue;
            waveOutUnprepareHeader(out, &headers[i], sizeof(WAVEHDR));

            const double now = static_cast<double>(played) / static_cast<double>(sample_rate);
            while (event_index < schedule.size() && schedule[event_index].time <= now) {
                engine.queue(schedule[event_index].command);
                ++event_index;
            }
            engine.process(left.data(), right.data(), kFrames);
            for (int j = 0; j < kFrames; ++j) {
                const float a = std::clamp(left[static_cast<std::size_t>(j)], -1.0f, 1.0f);
                const float b = std::clamp(right[static_cast<std::size_t>(j)], -1.0f, 1.0f);
                pcm[i][static_cast<std::size_t>(2 * j)] =
                    static_cast<std::int16_t>(std::lrintf(a * 32767.0f));
                pcm[i][static_cast<std::size_t>(2 * j + 1)] =
                    static_cast<std::int16_t>(std::lrintf(b * 32767.0f));
            }
            headers[i].dwFlags = 0;
            headers[i].dwLoops = 0;
            waveOutPrepareHeader(out, &headers[i], sizeof(WAVEHDR));
            waveOutWrite(out, &headers[i], sizeof(WAVEHDR));
            played += kFrames;
            wrote = true;
            break;
        }
        if (!wrote) Sleep(2);
    }

    waveOutReset(out);
    for (int i = 0; i < kBuffers; ++i) {
        waveOutUnprepareHeader(out, &headers[i], sizeof(WAVEHDR));
    }
    waveOutClose(out);
    return 0;
}
#endif

}  // namespace

int main(int argc, char** argv) {
    std::ios::sync_with_stdio(false);
    resonance::enable_denormal_flush();

    if (argc < 2) {
        print_help();
        return 0;
    }

    const std::string mode = argv[1];
    if (mode == "--help" || mode == "-h") {
        print_help();
        return 0;
    }
    if (mode == "--inspect-midi") {
        if (argc != 3) {
            std::cerr << "Usage: --inspect-midi <in.mid>\n";
            return 2;
        }
        return inspect_midi(argv[2]);
    }
    if (mode == "--info") {
        return print_info();
    }
    if (mode == "--render-demo") {
        if (argc < 3) {
            std::cerr << "Missing output path\n";
            return 2;
        }
        AudioEngine engine;
        if (!engine.init(resonance::default_engine_config())) {
            std::cerr << "Engine init failed\n";
            return 2;
        }
        if (!engine.render_demo(argv[2])) {
            std::cerr << "Render failed\n";
            return 3;
        }
        std::cout << "Wrote " << argv[2] << " (6.4 s, 48 kHz stereo, peak "
                  << engine.last_render_peak() << ")\n";
        return 0;
    }
    if (mode == "--render-midi") {
        if (argc < 4) {
            std::cerr << "Usage: --render-midi <in.mid> <out.wav>\n";
            return 2;
        }
        return render_midi(argv[2], argv[3]);
    }
    if (mode == "--render") {
        if (argc < 4) {
            std::cerr << "Usage: --render <preset> <file.wav>\n";
            return 2;
        }
        return render_preset(argv[2], argv[3]);
    }
    if (mode == "--realtime") {
        AudioEngine engine;
        if (!engine.init(resonance::default_engine_config())) {
            std::cerr << "Engine init failed\n";
            return 2;
        }
#if defined(_WIN32)
        return run_realtime(engine, 48000);
#else
        std::cout << "Real-time output is only wired to WASAPI/waveOut on Windows in "
                     "this build.\nUse --render-demo demo.wav for headless output.\n";
        return 0;
#endif
    }
    if (mode == "--midi-input") {
        AudioEngine engine;
        if (!engine.init(resonance::default_engine_config())) {
            std::cerr << "Engine init failed\n";
            return 2;
        }
#if defined(_WIN32)
        resonance::MidiInput input;
        if (!input.open(engine)) {
            std::cerr << "No MIDI input device available\n";
            return 4;
        }
        std::cout << "MIDI input: " << input.device_name() << "\n";
        const int result = run_realtime(engine, 48000, false);
        input.close();
        return result;
#else
        std::cout << "Live MIDI input is only available on Windows.\n";
        return 0;
#endif
    }

    std::cerr << "Unknown option: " << mode << "\n";
    print_help();
    return 2;
}
