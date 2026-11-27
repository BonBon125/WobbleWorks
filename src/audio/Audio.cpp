#include "audio/Audio.hpp"
#include "core/Math.hpp"
#include <cmath>

namespace sb {
namespace {

    struct SfxDef {
        float f0, f1, dur, decay, noise;
        int wave;
        float vol;
    };

    SfxDef defFor(Sfx s)
    {
        switch (s) {
        case Sfx::Thud:
            return { 170.f, 110.f, 0.16f, 16.f, 0.25f, 1, 0.8f };
        case Sfx::Boing:
            return { 380.f, 140.f, 0.35f, 7.f, 0.0f, 0, 0.6f };
        case Sfx::Clink:
            return { 1900.f, 1500.f, 0.14f, 22.f, 0.3f, 0, 0.5f };
        case Sfx::Clank:
            return { 120.f, 85.f, 0.32f, 9.f, 0.35f, 2, 0.8f };
        case Sfx::Pop:
            return { 320.f, 900.f, 0.09f, 8.f, 0.05f, 0, 0.5f };
        case Sfx::Snap:
            return { 2500.f, 200.f, 0.22f, 12.f, 0.9f, 0, 0.8f };
        case Sfx::Grab:
            return { 450.f, 950.f, 0.08f, 6.f, 0.f, 0, 0.35f };
        case Sfx::Release:
            return { 950.f, 400.f, 0.08f, 6.f, 0.f, 0, 0.35f };
        case Sfx::Click:
            return { 1200.f, 1000.f, 0.035f, 10.f, 0.5f, 0, 0.4f };
        }
        return { 440.f, 440.f, 0.1f, 10.f, 0.f, 0, 0.5f };
    }

} // namespace

bool Audio::init()
{
    SDL_AudioSpec want { };
    want.freq = 44100;
    want.format = AUDIO_F32SYS;
    want.channels = 1;
    want.samples = 512;
    want.callback = &Audio::callback;
    want.userdata = this;
    SDL_AudioSpec have { };
    device = SDL_OpenAudioDevice(nullptr, 0, &want, &have, 0);
    if (device == 0) {
        SDL_Log("Audio unavailable: %s (continuing without sound)", SDL_GetError());
        return false;
    }
    sampleRate = have.freq;
    SDL_PauseAudioDevice(device, 0);
    return true;
}

void Audio::shutdown()
{
    if (device)
        SDL_CloseAudioDevice(device);
    device = 0;
}

void Audio::play(Sfx s, float pitch, float volume)
{
    if (!device)
        return;
    SfxDef d = defFor(s);
    SDL_LockAudioDevice(device);
    Voice* slot = nullptr;
    float oldest = -1.f;
    for (Voice& v : voices) {
        if (!v.active) {
            slot = &v;
            break;
        }
        if (v.t > oldest) {
            oldest = v.t;
            slot = &v;
        }
    }
    *slot = Voice { };
    slot->active = true;
    slot->f0 = d.f0 * pitch;
    slot->f1 = d.f1 * pitch;
    slot->dur = d.dur;
    slot->decay = d.decay;
    slot->noise = d.noise;
    slot->wave = d.wave;
    slot->vol = d.vol * clampf(volume, 0.f, 1.f);
    SDL_UnlockAudioDevice(device);
}

void Audio::callback(void* userdata, Uint8* stream, int len)
{
    static_cast<Audio*>(userdata)->mix(reinterpret_cast<float*>(stream), len / static_cast<int>(sizeof(float)));
}

void Audio::mix(float* out, int frames)
{
    for (int i = 0; i < frames; ++i)
        out[i] = 0.f;
    const float sr = static_cast<float>(sampleRate);
    for (Voice& v : voices) {
        if (!v.active)
            continue;
        for (int i = 0; i < frames; ++i) {
            if (v.t >= v.dur) {
                v.active = false;
                break;
            }
            float k = v.t / v.dur;
            float freq = v.f0 * std::pow(v.f1 / v.f0, k);
            v.phase += 2.f * PI * freq / sr;
            if (v.phase > 2.f * PI)
                v.phase -= 2.f * PI;
            float env = std::exp(-v.decay * v.t) * (1.f - k);
            float w;
            if (v.wave == 0)
                w = std::sin(v.phase);
            else if (v.wave == 1) {
                float p = v.phase / (2.f * PI);
                w = 4.f * std::fabs(p - 0.5f) - 1.f;
            } else
                w = std::sin(v.phase) > 0.f ? 0.6f : -0.6f;
            rng = rng * 1664525u + 1013904223u;
            float noise = (static_cast<float>(rng >> 8) / 16777216.f) * 2.f - 1.f;
            out[i] += env * v.vol * ((1.f - v.noise) * w + v.noise * noise);
            v.t += 1.f / sr;
        }
    }
    for (int i = 0; i < frames; ++i)
        out[i] = std::tanh(out[i]);
}

} // namespace sb
