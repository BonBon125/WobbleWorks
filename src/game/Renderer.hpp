#pragma once

#include "game/Effects.hpp"
#include "game/View.hpp"
#include "physics/Body.hpp"
#include "physics/Joints.hpp"
#include "raylib.h"

#include <vector>

namespace render {

struct Palette {
    Color fill;
    Color outline;
    Color accent;
};

Palette palette(phys::MaterialType m);
const char* shapeName(const phys::Shape& s);

void polyline(const std::vector<Vector2>& pts, float thick, Color color, bool closed, bool roundJoins);
void dashedLine(Vector2 a, Vector2 b, float thick, float dash, Color color, float phase);
void drawStar(Vector2 c, float r, float angle, Color color);

void background(const View& v, bool buildMode, float time, int width, int height);
void body(const View& v, const phys::Body& b, const Squash* squash, bool selected, bool hovered, Color hoverColor, float time);
void bodyOutline(const View& v, const phys::Body& b, const Squash* squash, Color color, float thick);
void ghost(const View& v, const phys::Body& probe, bool valid, float time);

void springCoil(const View& v, phys::Vec2 a, phys::Vec2 b, float strain, float restLength, bool selected, float time);
void spring(const View& v, const phys::SpringJoint& s, bool selected, float time);
void pulley(const View& v, const phys::PulleyJoint& p, bool selected);
void tractorBeam(const View& v, phys::Vec2 hand, phys::Vec2 grab, float time);

} // namespace render
