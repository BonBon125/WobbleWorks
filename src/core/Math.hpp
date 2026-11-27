#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>

namespace sb {

constexpr float PI = 3.14159265358979f;

struct Vec2 {
    float x = 0.0f;
    float y = 0.0f;

    constexpr Vec2() = default;
    constexpr Vec2(float x_, float y_)
        : x(x_)
        , y(y_)
    {
    }

    constexpr Vec2 operator+(Vec2 o) const { return { x + o.x, y + o.y }; }
    constexpr Vec2 operator-(Vec2 o) const { return { x - o.x, y - o.y }; }
    constexpr Vec2 operator*(float s) const { return { x * s, y * s }; }
    constexpr Vec2 operator/(float s) const { return { x / s, y / s }; }
    constexpr Vec2 operator-() const { return { -x, -y }; }
    Vec2& operator+=(Vec2 o)
    {
        x += o.x;
        y += o.y;
        return *this;
    }
    Vec2& operator-=(Vec2 o)
    {
        x -= o.x;
        y -= o.y;
        return *this;
    }
    Vec2& operator*=(float s)
    {
        x *= s;
        y *= s;
        return *this;
    }

    float length() const { return std::sqrt(x * x + y * y); }
    constexpr float lengthSq() const { return x * x + y * y; }
    Vec2 normalized() const
    {
        float l = length();
        return l > 1e-8f ? Vec2 { x / l, y / l } : Vec2 { 0.f, 0.f };
    }
    constexpr Vec2 perp() const { return { -y, x }; } // counter-clockwise perpendicular
};

inline constexpr Vec2 operator*(float s, Vec2 v) { return { v.x * s, v.y * s }; }
inline constexpr float dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
inline constexpr float cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
inline constexpr Vec2 cross(Vec2 v, float s) { return { s * v.y, -s * v.x }; }
inline constexpr Vec2 cross(float s, Vec2 v) { return { -s * v.y, s * v.x }; }
inline float distance(Vec2 a, Vec2 b) { return (a - b).length(); }
inline constexpr float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline constexpr float lerpf(float a, float b, float t) { return a + (b - a) * t; }
inline Vec2 clampLength(Vec2 v, float maxLen)
{
    float l = v.length();
    return (l > maxLen && l > 0.f) ? v * (maxLen / l) : v;
}
inline float distanceToSegment(Vec2 p, Vec2 a, Vec2 b)
{
    Vec2 ab = b - a;
    float t = ab.lengthSq() > 1e-8f ? clampf(dot(p - a, ab) / ab.lengthSq(), 0.f, 1.f) : 0.f;
    return distance(p, a + ab * t);
}

struct Rot {
    float c = 1.f, s = 0.f;
    Rot() = default;
    explicit Rot(float angle)
        : c(std::cos(angle))
        , s(std::sin(angle))
    {
    }
    Vec2 rotate(Vec2 v) const { return { c * v.x - s * v.y, s * v.x + c * v.y }; }
    Vec2 inverseRotate(Vec2 v) const { return { c * v.x + s * v.y, -s * v.x + c * v.y }; }
};

struct AABB {
    Vec2 min, max;
    bool overlaps(const AABB& o) const
    {
        return !(o.min.x > max.x || o.max.x < min.x || o.min.y > max.y || o.max.y < min.y);
    }
};

struct Color {
    uint8_t r = 255, g = 255, b = 255, a = 255;
    Color() = default;
    Color(int r_, int g_, int b_, int a_ = 255)
        : r(static_cast<uint8_t>(r_))
        , g(static_cast<uint8_t>(g_))
        , b(static_cast<uint8_t>(b_))
        , a(static_cast<uint8_t>(a_))
    {
    }
    Color withAlpha(int a_) const { return Color(r, g, b, a_); }
    Color darker(float f) const { return Color(int(r * f), int(g * f), int(b * f), a); }
    Color lighter(float f) const
    {
        return Color(int(std::min(255.f, r + (255 - r) * f)), int(std::min(255.f, g + (255 - g) * f)),
            int(std::min(255.f, b + (255 - b) * f)), a);
    }
    static Color lerp(Color x, Color y, float t)
    {
        t = clampf(t, 0.f, 1.f);
        return Color(int(lerpf(x.r, y.r, t)), int(lerpf(x.g, y.g, t)), int(lerpf(x.b, y.b, t)),
            int(lerpf(x.a, y.a, t)));
    }
};

inline float randRange(float lo, float hi)
{
    static thread_local std::mt19937 rng { std::random_device { }() };
    std::uniform_real_distribution<float> d(lo, hi);
    return d(rng);
}

} // namespace sb
