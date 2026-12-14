// SPDX-License-Identifier: MIT
// Live MIDI input (WinMM midiIn) -> lock-free command queue.
#pragma once

namespace resonance {

class AudioEngine;

class MidiInput {
public:
    MidiInput();
    ~MidiInput();
    MidiInput(const MidiInput&) = delete;
    MidiInput& operator=(const MidiInput&) = delete;

    // Opens a MIDI input device (-1 = system mapper).  The callback thread
    // pushes NoteOn/NoteOff/Sustain commands through AudioEngine::queue_midi.
    bool open(AudioEngine& engine, int device = -1);
    void close();
    bool is_open() const noexcept { return impl_ != nullptr; }
    const char* device_name() const noexcept;

private:
    struct Impl;
    Impl* impl_ = nullptr;
};

}  // namespace resonance
