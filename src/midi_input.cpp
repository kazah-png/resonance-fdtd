// SPDX-License-Identifier: MIT
#include "io/midi_input.hpp"

#include <cstdio>
#include <new>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>

#include "io/audio_engine.hpp"
#endif

namespace resonance {

#if defined(_WIN32)

struct MidiInput::Impl {
    HMIDIIN handle = nullptr;
    AudioEngine* engine = nullptr;
    char name[160] = "MIDI input";

    static void CALLBACK callback(HMIDIIN, UINT message, DWORD_PTR user,
                                  DWORD_PTR param1, DWORD_PTR) {
        if (message != MIM_DATA || user == 0) return;
        auto* self = reinterpret_cast<Impl*>(user);
        if (self->engine == nullptr) return;

        const auto status = static_cast<unsigned>(param1 & 0xFFu);
        const int data1 = static_cast<int>((param1 >> 8) & 0x7Fu);
        const int data2 = static_cast<int>((param1 >> 16) & 0x7Fu);
        const unsigned type = status & 0xF0u;

        if (type == 0x90 && data2 > 0) {
            Command cmd;
            cmd.type = Command::Type::NoteOn;
            cmd.a = static_cast<float>(data1);
            cmd.b = static_cast<float>(data2) / 127.0f;
            self->engine->queue_midi(cmd);
        } else if (type == 0x80 || type == 0x90) {
            Command cmd;
            cmd.type = Command::Type::NoteOff;
            cmd.a = static_cast<float>(data1);
            self->engine->queue_midi(cmd);
        } else if (type == 0xB0) {
            if (data1 == 64) {
                Command cmd;
                cmd.type = data2 >= 64 ? Command::Type::SustainOn
                                       : Command::Type::SustainOff;
                self->engine->queue_midi(cmd);
            } else if (data1 == 1) {
                Command cmd;
                cmd.type = Command::Type::Modulation;
                cmd.a = static_cast<float>(data2) / 127.0f;
                self->engine->queue_midi(cmd);
            } else if (data1 == 120 || data1 == 123) {
                Command cmd;
                cmd.type = Command::Type::AllNotesOff;
                self->engine->queue_midi(cmd);
            }
        } else if (type == 0xE0) {
            const int value = (data2 << 7) | data1;
            Command cmd;
            cmd.type = Command::Type::PitchBend;
            cmd.a = static_cast<float>((value - 8192) / 8192.0 * 2.0);
            self->engine->queue_midi(cmd);
        }
    }
};

MidiInput::MidiInput() = default;

MidiInput::~MidiInput() { close(); }

bool MidiInput::open(AudioEngine& engine, int device) {
    if (impl_ != nullptr) close();
    const UINT devices = midiInGetNumDevs();
    if (devices == 0) return false;
    const UINT index = device < 0 ? 0u : static_cast<UINT>(device);
    if (index >= devices) return false;

    auto* impl = new (std::nothrow) Impl();
    if (impl == nullptr) return false;
    impl->engine = &engine;

    MIDIINCAPSA caps{};
    if (midiInGetDevCapsA(index, &caps, sizeof(caps)) == MMSYSERR_NOERROR) {
        std::snprintf(impl->name, sizeof(impl->name), "%s", caps.szPname);
    }

    const MMRESULT result = midiInOpen(
        &impl->handle, index, reinterpret_cast<DWORD_PTR>(&Impl::callback),
        reinterpret_cast<DWORD_PTR>(impl), CALLBACK_FUNCTION);
    if (result != MMSYSERR_NOERROR || impl->handle == nullptr) {
        delete impl;
        return false;
    }
    if (midiInStart(impl->handle) != MMSYSERR_NOERROR) {
        midiInClose(impl->handle);
        delete impl;
        return false;
    }
    impl_ = impl;
    return true;
}

void MidiInput::close() {
    if (impl_ == nullptr) return;
    if (impl_->handle != nullptr) {
        midiInStop(impl_->handle);
        midiInReset(impl_->handle);
        midiInClose(impl_->handle);
    }
    delete impl_;
    impl_ = nullptr;
}

const char* MidiInput::device_name() const noexcept {
    return impl_ != nullptr ? impl_->name : "unavailable";
}

#else

struct MidiInput::Impl {};

MidiInput::MidiInput() = default;
MidiInput::~MidiInput() = default;

bool MidiInput::open(AudioEngine&, int) { return false; }
void MidiInput::close() {}
const char* MidiInput::device_name() const noexcept { return "unsupported"; }

#endif

}  // namespace resonance
