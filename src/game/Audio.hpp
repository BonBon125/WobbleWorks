#pragma once

#include "raylib.h"

#include <array>
#include <cstddef>
#include <vector>

enum class Sfx : std::size_t { Knock,
    Boing,
    Clink,
    Thud,
    Pop,
    Snap,
    Click,
    Whoosh,
    Bonk,
    Poof,
    Zap,
    Count };

// All sounds are synthesized at startup - no asset files needed.
class Audio {
public:
    Audio();
    ~Audio();
    Audio(const Audio&) = delete;
    Audio& operator=(const Audio&) = delete;

    void play(Sfx sfx, float pitch = 1.0f, float volume = 1.0f);
    [[nodiscard]] bool ready() const { return ready_; }

private:
    struct Voice {
        Sound base { };
        std::vector<Sound> aliases; // round-robin for overlapping playback
        std::size_t next = 0;
    };
    std::array<Voice, static_cast<std::size_t>(Sfx::Count)> voices_ { };
    bool ready_ = false;
};
