#pragma once
#include "physics/Material.hpp"
#include "render/Renderer.hpp"
#include <string>
#include <vector>

namespace sb {

enum class Mode { Build,
    Play };
enum class Tool { Box,
    Plank,
    Ball,
    Triangle,
    Hexagon,
    Move,
    Spring,
    Pulley,
    Pin,
    Delete };

enum class Action {
    None,
    ToggleMode,
    ToolBox,
    ToolPlank,
    ToolBall,
    ToolTriangle,
    ToolHexagon,
    MatWood,
    MatRubber,
    MatIce,
    MatLead,
    ToggleFixed,
    ToolMove,
    ToolSpring,
    ToolPulley,
    ToolPin,
    ToolDelete,
    Undo,
    Redo,
    Clear
};

struct ToolbarState {
    Mode mode;
    Tool tool;
    MaterialType material;
    bool fixed;
    bool canUndo, canRedo;
};

class Toolbar {
public:
    static constexpr float Height = 92.f;

    Toolbar();
    void layout(float screenWidth);
    bool contains(float x, float y) const { return y < Height; }
    Action click(float x, float y) const;
    void draw(Renderer& r, const ToolbarState& s) const;

private:
    struct Button {
        Action action;
        std::string label;
        Color color;
        int row;
        float x = 0.f, w = 0.f;
    };
    std::vector<Button> buttons;
    float width = 1280.f;
};

} // namespace sb
