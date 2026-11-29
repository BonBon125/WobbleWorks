#pragma once

#include "game/Audio.hpp"
#include "game/Blueprint.hpp"
#include "game/Effects.hpp"
#include "game/View.hpp"
#include "physics/World.hpp"
#include "raylib.h"

#include <cstdint>
#include <unordered_map>
#include <vector>

class Sandbox {
public:
    Sandbox(int screenWidth, int screenHeight);
    void update(float dt);
    void draw();

private:
    enum class Mode { Build,
        Play };
    enum class Tool : int { Hand = 0,
        Box,
        Ball,
        Triangle,
        Hexagon,
        Plank,
        Spring,
        Pulley,
        Nail,
        Eraser,
        Count };
    enum class Action { TogglePlay,
        PickTool,
        PickMaterial,
        Undo,
        Redo,
        Grid,
        Clear,
        SlowMo,
        Bigger,
        Smaller,
        Rotate,
        ToggleNail,
        Delete };

    struct Button {
        Rectangle rect;
        Action action;
        int param;
        const char* label;
        bool active;
    };
    struct Slider {
        Rectangle rect;
        const char* format;
        float lo;
        float hi;
        float* value;
    };

    // scene
    void buildEnvironment();
    void buildDemoScene();
    // modes & history
    void enterPlay();
    void enterBuild();
    void pushUndo(Blueprint before);
    void checkpoint();
    void undo();
    void redo();
    void restoreScene(const Blueprint& bp);
    // input
    void handleKeyboard();
    bool handleUi(Vector2 mouse);
    void perform(Action action, int param);
    void updateBuild(phys::Vec2 mouseWorld, bool overUi);
    void updatePlay(float dt, phys::Vec2 mouseWorld, bool overUi);
    void buildPress(phys::Vec2 mouseWorld);
    void placeShape(phys::Vec2 mouseWorld);
    void connectSpring(phys::Vec2 mouseWorld);
    void connectPulley(phys::Vec2 mouseWorld);
    void resizeSelected(float factor);
    void rotateSelected(float radians);
    void toggleNail(phys::Body* body);
    void eraseBody(phys::Body* body);
    void deleteSelection();
    void releaseGrab();
    void processPhysicsEvents();
    // queries
    bool isShapeTool(Tool t) const;
    phys::Shape shapeForTool(Tool t) const;
    phys::Vec2 snap(phys::Vec2 p) const;
    phys::Vec2 anchorFor(const phys::Body* body, phys::Vec2 p) const;
    phys::Body* pickBody(phys::Vec2 p, bool allowPermanent) const;
    phys::Joint* jointAt(phys::Vec2 p) const;
    phys::Body* selectedBody() const;
    phys::Joint* selectedJoint() const;
    void clearSelection();
    // ui
    Rectangle panelRect() const;
    bool panelVisible() const;
    std::vector<Button> layoutButtons() const;
    std::vector<Slider> layoutSliders();
    void drawUi();
    void drawButton(const Button& b, Vector2 mouse) const;
    void drawIcon(const Button& b, Rectangle area) const;
    void drawPanel();
    void drawHints() const;
    void drawPreviews(const View& v, phys::Vec2 mouseWorld);

    int width_;
    int height_;
    float worldWidth_ = 0.0f;
    float floorTop_ = 0.0f;
    View view_;
    phys::World world_;
    Audio audio_;
    Effects effects_;

    Mode mode_ = Mode::Build;
    Tool tool_ = Tool::Hand;
    phys::MaterialType material_ = phys::MaterialType::Wood;
    bool gridSnap_ = true;
    bool slowMo_ = false;
    float placeAngle_ = 0.0f;
    float time_ = 0.0f;
    float accumulator_ = 0.0f;
    int cursor_ = -1;

    std::vector<Blueprint> undoStack_;
    std::vector<Blueprint> redoStack_;
    Blueprint beforePlay_;

    std::uint32_t selectedBodyId_ = 0;
    std::uint32_t selectedJointId_ = 0;

    struct BodyDrag {
        bool active = false;
        bool moved = false;
        std::uint32_t bodyId = 0;
        phys::Vec2 grabOffset;
        phys::Vec2 startPos;
        float startAngle = 0.0f;
        Blueprint before;
    } drag_;
    struct WheelDrag {
        bool active = false;
        bool moved = false;
        std::uint32_t jointId = 0;
        bool sideA = true;
        Blueprint before;
    } wheelDrag_;
    struct PendingLink {
        bool active = false;
        std::uint32_t bodyId = 0; // 0 == fixed world point
        phys::Vec2 local;
    } pending_;
    int activeSlider_ = -1;

    phys::MouseJoint* mouseJoint_ = nullptr;
    std::uint32_t grabbedId_ = 0;
    std::unordered_map<std::uint32_t, float> soundCooldown_;
};
