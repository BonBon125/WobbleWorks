#include "app/Toolbar.hpp"

namespace sb {
namespace {
    constexpr float kRowY[2] = { 8.f, 50.f };
    constexpr float kButtonH = 36.f;

    bool isSelected(Action a, const ToolbarState& s)
    {
        switch (a) {
        case Action::ToolBox:
            return s.tool == Tool::Box;
        case Action::ToolPlank:
            return s.tool == Tool::Plank;
        case Action::ToolBall:
            return s.tool == Tool::Ball;
        case Action::ToolTriangle:
            return s.tool == Tool::Triangle;
        case Action::ToolHexagon:
            return s.tool == Tool::Hexagon;
        case Action::ToolMove:
            return s.tool == Tool::Move;
        case Action::ToolSpring:
            return s.tool == Tool::Spring;
        case Action::ToolPulley:
            return s.tool == Tool::Pulley;
        case Action::ToolPin:
            return s.tool == Tool::Pin;
        case Action::ToolDelete:
            return s.tool == Tool::Delete;
        case Action::MatWood:
            return s.material == MaterialType::Wood;
        case Action::MatRubber:
            return s.material == MaterialType::Rubber;
        case Action::MatIce:
            return s.material == MaterialType::Ice;
        case Action::MatLead:
            return s.material == MaterialType::Lead;
        case Action::ToggleFixed:
            return s.fixed;
        default:
            return false;
        }
    }

    bool isEnabled(Action a, const ToolbarState& s)
    {
        if (a == Action::ToggleMode)
            return true;
        if (s.mode == Mode::Play)
            return false;
        if (a == Action::Undo)
            return s.canUndo;
        if (a == Action::Redo)
            return s.canRedo;
        return true;
    }
} // namespace

Toolbar::Toolbar()
{
    const Color shape(90, 115, 160), tool(95, 120, 140);
    buttons = {
        { Action::ToggleMode, "PLAY", Color(60, 190, 90), 0 },
        { Action::ToolBox, "BOX", shape, 0 },
        { Action::ToolPlank, "PLANK", shape, 0 },
        { Action::ToolBall, "BALL", shape, 0 },
        { Action::ToolTriangle, "TRI", shape, 0 },
        { Action::ToolHexagon, "HEX", shape, 0 },
        { Action::MatWood, "WOOD", getMaterial(MaterialType::Wood).color, 0 },
        { Action::MatRubber, "RUBBER", getMaterial(MaterialType::Rubber).color, 0 },
        { Action::MatIce, "ICE", getMaterial(MaterialType::Ice).color.darker(0.8f), 0 },
        { Action::MatLead, "LEAD", getMaterial(MaterialType::Lead).color, 0 },
        { Action::ToggleFixed, "FIXED", Color(120, 120, 135), 0 },
        { Action::ToolMove, "MOVE", tool, 1 },
        { Action::ToolSpring, "SPRING", Color(70, 165, 95), 1 },
        { Action::ToolPulley, "PULLEY", Color(185, 140, 60), 1 },
        { Action::ToolPin, "PIN", Color(135, 110, 175), 1 },
        { Action::ToolDelete, "DELETE", Color(195, 80, 80), 1 },
        { Action::Undo, "UNDO", Color(100, 100, 125), 1 },
        { Action::Redo, "REDO", Color(100, 100, 125), 1 },
        { Action::Clear, "CLEAR", Color(150, 85, 85), 1 },
    };
    layout(1280.f);
}

void Toolbar::layout(float screenWidth)
{
    width = screenWidth;
    float x[2] = { 8.f, 8.f };
    for (Button& b : buttons) {
        b.w = std::max(56.f, b.label.size() * 12.f + 20.f);
        b.x = x[b.row];
        x[b.row] += b.w + 6.f;
    }
}

Action Toolbar::click(float px, float py) const
{
    for (const Button& b : buttons) {
        float y = kRowY[b.row];
        if (px >= b.x && px <= b.x + b.w && py >= y && py <= y + kButtonH)
            return b.action;
    }
    return Action::None;
}

void Toolbar::draw(Renderer& r, const ToolbarState& s) const
{
    r.fillRectPx(0.f, 0.f, width, Height, Color(35, 40, 55, 235));
    r.fillRectPx(0.f, Height - 2.f, width, 2.f, Color(255, 255, 255, 60));
    for (const Button& b : buttons) {
        float y = kRowY[b.row];
        bool selected = isSelected(b.action, s);
        bool enabled = isEnabled(b.action, s);
        Color fill = b.color;
        std::string label = b.label;
        if (b.action == Action::ToggleMode) {
            label = s.mode == Mode::Build ? "PLAY" : "BUILD";
            fill = s.mode == Mode::Build ? Color(60, 190, 90) : Color(240, 150, 50);
        }
        if (!enabled)
            fill = fill.withAlpha(70);
        r.fillRectPx(b.x, y, b.w, kButtonH, fill);
        if (selected && enabled)
            r.strokeRectPx(b.x, y, b.w, kButtonH, Color(255, 240, 80), 3.f);
        else
            r.strokeRectPx(b.x, y, b.w, kButtonH, Color(0, 0, 0, 120), 1.f);
        r.textCentered(label, b.x + b.w * 0.5f, y + kButtonH * 0.5f, 2,
            enabled ? Color(255, 255, 255) : Color(255, 255, 255, 110));
    }
}

} // namespace sb
