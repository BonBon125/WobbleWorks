#pragma once

#include "physics/Math.hpp"
#include "raylib.h"

#include <algorithm>
#include <cmath>

// Small helpers for raylib's C types (kept in a namespace to avoid clashes).
namespace gfx {

inline Vector2 operator+(Vector2 a, Vector2 b) { return { a.x + b.x, a.y + b.y }; }
inline Vector2 operator-(Vector2 a, Vector2 b) { return { a.x - b.x, a.y - b.y }; }
inline Vector2 operator*(Vector2 a, float s) { return { a.x * s, a.y * s }; }
inline float length(Vector2 v) { return std::sqrt(v.x * v.x + v.y * v.y); }

inline Color rgba(int r, int g, int b, int a = 255)
{
    auto c = [](int v) { return static_cast<unsigned char>(std::clamp(v, 0, 255)); };
    return Color { c(r), c(g), c(b), c(a) };
}
inline Color fade(Color c, float alpha)
{
    c.a = static_cast<unsigned char>(std::clamp(alpha, 0.0f, 1.0f) * static_cast<float>(c.a));
    return c;
}
inline Color mix(Color a, Color b, float t)
{
    t = std::clamp(t, 0.0f, 1.0f);
    auto l = [t](unsigned char x, unsigned char y) { return static_cast<int>(x + (static_cast<int>(y) - x) * t); };
    return rgba(l(a.r, b.r), l(a.g, b.g), l(a.b, b.b), l(a.a, b.a));
}
inline Color shade(Color c, float f)
{
    return rgba(static_cast<int>(c.r * f), static_cast<int>(c.g * f), static_cast<int>(c.b * f), c.a);
}

} // namespace gfx

// Maps physics meters <-> screen pixels.
struct View {
    float ppm = 50.0f; // pixels per meter
    Vector2 offset { 0.0f, 0.0f };

    [[nodiscard]] Vector2 toScreen(phys::Vec2 p) const { return { p.x * ppm + offset.x, p.y * ppm + offset.y }; }
    [[nodiscard]] phys::Vec2 toWorld(Vector2 s) const { return { (s.x - offset.x) / ppm, (s.y - offset.y) / ppm }; }
    [[nodiscard]] float px(float meters) const { return meters * ppm; }
};
