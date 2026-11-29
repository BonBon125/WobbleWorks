#include "game/Sandbox.hpp"
#include "raylib.h"
#include "rlgl.h"

int main()
{
    constexpr int kWidth = 1280;
    constexpr int kHeight = 800;

    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_VSYNC_HINT);
    InitWindow(kWidth, kHeight, "WobbleWorks - Physics Sandbox");
    SetExitKey(KEY_NULL); // kids mash ESC; don't quit on it
    SetTargetFPS(60);
    rlDisableBackfaceCulling(); // we draw lots of procedural triangles; winding never matters
    InitAudioDevice();

    {
        Sandbox sandbox(kWidth, kHeight); // must die before CloseAudioDevice()
        while (!WindowShouldClose()) {
            sandbox.update(GetFrameTime());
            BeginDrawing();
            ClearBackground(BLACK);
            sandbox.draw();
            EndDrawing();
        }
    }

    CloseAudioDevice();
    CloseWindow();
    return 0;
}
