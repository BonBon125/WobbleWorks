#pragma once
#include <SDL.h>
#include <array>

namespace sb {

enum class Sfx { Thud,
    Boing,
    Clink,
    Clank,
    Pop,
    Snap,
    Grab,
    Release,
    Click };

// Tiny procedural synthesizer: every effect is generated on the fly (no audio files).
class Audio {
public:
    bool init();
    void shutdown();
    void play(Sfx s, float pitch = 1.f, float volume = 1.f);

private:
    struct Voice {
        bool active = false;
        float t = 0.f, dur = 0.1f, f0 = 440.f, f1 = 440.f, vol = 1.f, decay = 10.f, noise = 0.f, phase = 0.f;
        int wave = 0; // 0 sine, 1 triangle, 2 square
    };
    static void callback(void* userdata, Uint8* stream, int len);
    void mix(float* out, int frames);

    SDL_AudioDeviceID device = 0;
    int sampleRate = 44100;
    uint32_t rng = 12345u;
    std::array<Voice, 24> voices;
};

} // namespace sb
