#include "game/Audio.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace {

constexpr int kRate = 44100;
constexpr float kTwoPi = 6.28318530718f;
constexpr int kPolyphony = 6;
using Buffer = std::vector<float>;

struct Noise {
    std::uint32_t state = 0x9E3779B9u;
    float next()
    {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return static_cast<float>(state) / 4294967295.0f * 2.0f - 1.0f;
    }
};

Buffer makeBuffer(float seconds) { return Buffer(static_cast<std::size_t>(seconds * kRate), 0.0f); }
float timeAt(std::size_t i) { return static_cast<float>(i) / static_cast<float>(kRate); }

void finish(Buffer& b, float peak = 0.9f)
{
    float m = 0.0f;
    for (float v : b)
        m = std::max(m, std::abs(v));
    if (m > 1e-6f) {
        for (float& v : b)
            v *= peak / m;
    }
    const std::size_t fadeLen = std::min<std::size_t>(256, b.size());
    for (std::size_t i = 0; i < fadeLen; ++i)
        b[b.size() - 1 - i] *= static_cast<float>(i) / static_cast<float>(fadeLen);
}

Buffer knock()
{ // wood
    Buffer b = makeBuffer(0.22f);
    Noise n;
    float p1 = 0, p2 = 0, lp = 0;
    for (std::size_t i = 0; i < b.size(); ++i) {
        const float t = timeAt(i);
        p1 += kTwoPi * 190.0f / kRate;
        p2 += kTwoPi * 470.0f / kRate;
        lp += 0.3f * (n.next() - lp);
        b[i] = std::exp(-t * 30.0f) * (0.7f * std::sin(p1) + 0.35f * std::sin(p2)) + lp * std::exp(-t * 90.0f) * 0.8f;
    }
    finish(b);
    return b;
}

Buffer boing()
{ // rubber
    Buffer b = makeBuffer(0.6f);
    float ph = 0;
    for (std::size_t i = 0; i < b.size(); ++i) {
        const float t = timeAt(i);
        const float f = 150.0f + 230.0f * (1.0f - std::exp(-t * 9.0f)) + 40.0f * std::sin(kTwoPi * 11.0f * t) * std::exp(-t * 2.5f);
        ph += kTwoPi * f / kRate;
        const float env = std::min(1.0f, t * 300.0f) * std::exp(-t * 4.5f);
        b[i] = env * (std::sin(ph) + 0.3f * std::sin(2.0f * ph) + 0.1f * std::sin(3.0f * ph));
    }
    finish(b);
    return b;
}

Buffer clink()
{ // ice
    Buffer b = makeBuffer(0.45f);
    constexpr float partials[4][3] = { { 1850.0f, 1.0f, 9.0f }, { 2960.0f, 0.6f, 13.0f }, { 4410.0f, 0.4f, 18.0f }, { 6200.0f, 0.2f, 25.0f } };
    for (std::size_t i = 0; i < b.size(); ++i) {
        const float t = timeAt(i);
        float v = 0.0f;
        for (const auto& p : partials)
            v += p[1] * std::sin(kTwoPi * p[0] * t) * std::exp(-t * p[2]);
        b[i] = v * std::min(1.0f, t * 600.0f);
    }
    finish(b);
    return b;
}

Buffer thud()
{ // lead
    Buffer b = makeBuffer(0.4f);
    Noise n;
    float ph = 0, lp = 0;
    for (std::size_t i = 0; i < b.size(); ++i) {
        const float t = timeAt(i);
        const float f = 50.0f + 70.0f * std::exp(-t * 22.0f);
        ph += kTwoPi * f / kRate;
        lp += 0.04f * (n.next() - lp);
        b[i] = std::exp(-t * 9.0f) * std::sin(ph) + lp * std::exp(-t * 25.0f) * 3.0f;
    }
    finish(b);
    return b;
}

Buffer pop()
{
    constexpr float dur = 0.1f;
    Buffer b = makeBuffer(dur);
    float ph = 0;
    for (std::size_t i = 0; i < b.size(); ++i) {
        const float t = timeAt(i);
        ph += kTwoPi * (380.0f + 1100.0f * t / dur) / kRate;
        b[i] = std::sin(3.14159f * t / dur) * std::sin(ph);
    }
    finish(b, 0.7f);
    return b;
}

Buffer snapSound()
{
    Buffer b = makeBuffer(0.4f);
    Noise n;
    float lp = 0, ph = 0;
    for (std::size_t i = 0; i < b.size(); ++i) {
        const float t = timeAt(i);
        const float x = n.next();
        lp += 0.2f * (x - lp);
        const float burst = (x - lp) * std::exp(-t * 50.0f);
        ph += kTwoPi * (120.0f + 800.0f * std::exp(-t * 9.0f)) / kRate;
        const float twang = std::tanh(4.0f * std::sin(ph)) * std::exp(-t * 7.0f) * 0.5f;
        b[i] = burst + twang;
    }
    finish(b);
    return b;
}

Buffer click()
{
    Buffer b = makeBuffer(0.04f);
    for (std::size_t i = 0; i < b.size(); ++i) {
        const float t = timeAt(i);
        b[i] = std::sin(kTwoPi * 2000.0f * t) * std::exp(-t * 150.0f);
    }
    finish(b, 0.5f);
    return b;
}

Buffer whoosh()
{
    constexpr float dur = 0.45f;
    Buffer b = makeBuffer(dur);
    Noise n;
    float lp1 = 0, lp2 = 0;
    for (std::size_t i = 0; i < b.size(); ++i) {
        const float t = timeAt(i);
        const float s = std::sin(3.14159f * t / dur);
        const float c = 0.02f + 0.25f * s;
        lp1 += c * (n.next() - lp1);
        lp2 += c * 0.3f * (lp1 - lp2);
        b[i] = (lp1 - lp2) * s * s;
    }
    finish(b, 0.8f);
    return b;
}

Buffer bonk()
{
    Buffer b = makeBuffer(0.2f);
    float ph = 0;
    for (std::size_t i = 0; i < b.size(); ++i) {
        const float t = timeAt(i);
        ph += kTwoPi * (200.0f - 400.0f * t) / kRate;
        b[i] = std::tanh(2.5f * std::sin(ph)) * std::exp(-t * 14.0f);
    }
    finish(b, 0.6f);
    return b;
}

Buffer poof()
{
    Buffer b = makeBuffer(0.35f);
    Noise n;
    float lp = 0;
    for (std::size_t i = 0; i < b.size(); ++i) {
        const float t = timeAt(i);
        lp += (0.25f * std::exp(-t * 6.0f) + 0.01f) * (n.next() - lp);
        b[i] = lp * std::min(1.0f, t * 200.0f) * std::exp(-t * 8.0f);
    }
    finish(b, 0.8f);
    return b;
}

Buffer zap()
{
    constexpr float dur = 0.22f;
    Buffer b = makeBuffer(dur);
    float frac = 0, lp = 0;
    for (std::size_t i = 0; i < b.size(); ++i) {
        const float t = timeAt(i);
        frac += (250.0f + 1300.0f * std::pow(t / dur, 0.7f)) / kRate;
        if (frac >= 1.0f)
            frac -= 1.0f;
        lp += 0.3f * ((2.0f * frac - 1.0f) - lp);
        b[i] = lp * std::min(1.0f, t * 200.0f) * std::exp(-t * 10.0f);
    }
    finish(b, 0.5f);
    return b;
}

Sound toSound(const Buffer& samples)
{
    std::vector<short> pcm(samples.size());
    for (std::size_t i = 0; i < samples.size(); ++i) {
        pcm[i] = static_cast<short>(std::clamp(samples[i], -1.0f, 1.0f) * 32000.0f);
    }
    Wave w { };
    w.frameCount = static_cast<unsigned int>(pcm.size());
    w.sampleRate = kRate;
    w.sampleSize = 16;
    w.channels = 1;
    w.data = pcm.data();
    return LoadSoundFromWave(w); // copies the data
}

} // namespace

Audio::Audio()
{
    ready_ = IsAudioDeviceReady();
    if (!ready_)
        return; // e.g. no sound card: the game still runs silently
    const std::array<Buffer, static_cast<std::size_t>(Sfx::Count)> buffers = {
        knock(), boing(), clink(), thud(), pop(), snapSound(), click(), whoosh(), bonk(), poof(), zap()
    };
    for (std::size_t i = 0; i < buffers.size(); ++i) {
        Voice& v = voices_[i];
        v.base = toSound(buffers[i]);
        for (int k = 0; k < kPolyphony; ++k)
            v.aliases.push_back(LoadSoundAlias(v.base));
    }
}

Audio::~Audio()
{
    if (!ready_)
        return;
    for (Voice& v : voices_) {
        for (Sound& s : v.aliases)
            UnloadSoundAlias(s);
        UnloadSound(v.base);
    }
}

void Audio::play(Sfx sfx, float pitch, float volume)
{
    if (!ready_)
        return;
    Voice& v = voices_[static_cast<std::size_t>(sfx)];
    if (v.aliases.empty())
        return;
    Sound& s = v.aliases[v.next];
    v.next = (v.next + 1) % v.aliases.size();
    SetSoundPitch(s, std::clamp(pitch, 0.3f, 3.0f));
    SetSoundVolume(s, std::clamp(volume, 0.0f, 1.0f));
    PlaySound(s);
}
