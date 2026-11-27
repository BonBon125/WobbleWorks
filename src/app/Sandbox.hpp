#pragma once
#include "app/Toolbar.hpp"
#include "audio/Audio.hpp"
#include "physics/World.hpp"
#include "render/Particles.hpp"
#include "render/Renderer.hpp"
#include <SDL.h>
#include <string>
#include <vector>

namespace sb {

class Sandbox {
public:
    Sandbox(Renderer& renderer, Audio& audio);

    void handleEvent(const SDL_Event& e);
    void fixedUpdate(float dt); // physics (Play mode only)
    void update(float dt); // visuals / timers
    void render();
    bool quitRequested() const { return quit; }

private:
    Renderer& renderer;
    Audio& audio;

    World world;
    World buildSnapshot; // layout to restore when leaving Play mode
    std::vector<World> undoStack, redoStack;

    Toolbar toolbar;
    Particles particles;

    Mode mode = Mode::Build;
    Tool tool = Tool::Box;
    MaterialType material = MaterialType::Wood;
    bool placeFixed = false;
    float placeSize = 1.f;
    float placeAngle = 0.f;
    bool showFaces = true;

    Vec2 mousePx, mouseWorld;
    bool overToolbar = false;

    bool dragging = false;
    int dragBodyId = -1;
    Vec2 dragOffset;

    int mouseJointId = -1;

    int pendingBodyId = -1; // first click of spring / pulley
    Vec2 pendingLocal;
    bool pendingUndoPushed = false;

    int lastResizeBodyId = -1;
    float lastResizeTime = -10.f;

    float time = 0.f;
    std::string message;
    float messageTimer = 0.f;
    bool quit = false;

    // input
    void applyCamera();
    void onLeftDown();
    void onLeftUp();
    void onRightDown();
    void onMouseMove();
    void onWheel(int dir);
    void onKey(const SDL_KeyboardEvent& k);
    void doAction(Action a);

    // modes / history
    void setMode(Mode m);
    void restartPlay();
    void setTool(Tool t);
    void pushUndo();
    void undo();
    void redo();

    // scene editing
    void resetScene();
    void loadStarterScene();
    void loadPreset(int n);
    int spawn(ShapeKind k, MaterialType m, bool fixed, float size, Vec2 pos, float angle = 0.f);
    int createNail(Vec2 p);
    Body* pickBody(Vec2 p, bool includeStatic, bool includeBoundary);
    Body* hoveredEditableBody();
    int jointAt(Vec2 p) const;
    Vec2 snapGrid(Vec2 p) const;
    void resolveOverlap(Body& b, int ignoreId) const;
    void placeBody();
    void linkClick();
    void cancelPending();
    void createPinAt(Vec2 p);
    void deleteAt(Vec2 p);
    void rotateHovered(float delta);
    void grabAt(Vec2 p);
    void releaseGrab();
    void processImpacts();
    void showMessage(const std::string& text, float seconds = 2.f);

    // drawing
    void drawBackground();
    void drawBody(const Body& b);
    void drawSpring(const Joint& j);
    void drawPulley(const Joint& j);
    void drawPin(const Joint& j);
    void drawBeam(const Joint& j);
    void drawGhost();
    void drawPending();
    void drawHud();
};

} // namespace sb
