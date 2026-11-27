#include "app/Sandbox.hpp"
#include "audio/Audio.hpp"
#include "render/Renderer.hpp"
#include <SDL.h>
#include <algorithm>
#include <cstdio>

int main(int argc, char* argv[])
{
    (void)argc;
    (void)argv;
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_EVENTS) != 0) {
        std::fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
        return 1;
    }

    const int W = 1280, H = 800;
    SDL_Window* window = SDL_CreateWindow("Physics Sandbox", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, W, H,
        SDL_WINDOW_SHOWN | SDL_WINDOW_RESIZABLE);
    if (!window) {
        std::fprintf(stderr, "SDL_CreateWindow failed: %s\n", SDL_GetError());
        return 1;
    }
    SDL_Renderer* sdlRenderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    if (!sdlRenderer)
        sdlRenderer = SDL_CreateRenderer(window, -1, 0);
    if (!sdlRenderer) {
        std::fprintf(stderr, "SDL_CreateRenderer failed: %s\n", SDL_GetError());
        return 1;
    }

    sb::Renderer renderer(sdlRenderer, W, H);
    sb::Audio audio;
    audio.init(); // runs silently if no audio device
    sb::Sandbox sandbox(renderer, audio);

    const float fixedDt = 1.f / 120.f;
    float accumulator = 0.f;
    Uint64 last = SDL_GetPerformanceCounter();
    const double freq = static_cast<double>(SDL_GetPerformanceFrequency());

    while (!sandbox.quitRequested()) {
        SDL_Event e;
        while (SDL_PollEvent(&e))
            sandbox.handleEvent(e);

        Uint64 now = SDL_GetPerformanceCounter();
        float frame = std::min(0.1f, static_cast<float>((now - last) / freq));
        last = now;

        accumulator += frame;
        int steps = 0;
        while (accumulator >= fixedDt && steps < 8) {
            sandbox.fixedUpdate(fixedDt);
            accumulator -= fixedDt;
            ++steps;
        }
        if (steps == 8)
            accumulator = 0.f;

        sandbox.update(frame);
        sandbox.render();
    }

    audio.shutdown();
    SDL_DestroyRenderer(sdlRenderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
