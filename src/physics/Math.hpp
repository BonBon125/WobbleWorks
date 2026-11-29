#pragma once

#include <algorithm>
#include <cmath>

namespace phys {

inline constexpr float kPi = 3.14159265358979323846f;

// World units are meters; +y points DOWN (same as the screen) so rendering is trivial.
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
    constexpr Vec2 operator-() const { return { -x, -y }; }
    constexpr Vec2 operator*(float s) const { return { x * s, y * s }; }
    constexpr Vec2 operator/(float s) const { return { x / s, y / s }; }
    constexpr Vec2& operator+=(Vec2 o)
    {
        x += o.x;
        y += o.y;
        return *this;
    }
    constexpr Vec2& operator-=(Vec2 o)
    {
        x -= o.x;
        y -= o.y;
        return *this;
    }
    constexpr Vec2& operator*=(float s)
    {
        x *= s;
        y *= s;
        return *this;
    }

    [[nodiscard]] constexpr float lengthSq() const { return x * x + y * y; }
    [[nodiscard]] float length() const { return std::sqrt(lengthSq()); }
    [[nodiscard]] Vec2 normalized() const
    {
        const float l = length();
        return l > 1e-9f ? Vec2 { x / l, y / l } : Vec2 { };
    }
};

constexpr Vec2 operator*(float s, Vec2 v) { return { s * v.x, s * v.y }; }
constexpr float dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
constexpr float cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
constexpr Vec2 cross(Vec2 a, float s) { return { s * a.y, -s * a.x }; }
constexpr Vec2 cross(float s, Vec2 a) { return { -s * a.y, s * a.x }; }
inline float distance(Vec2 a, Vec2 b) { return (a - b).length(); }

struct Rot {
    float c = 1.0f;
    float s = 0.0f;
    Rot() = default;
    explicit Rot(float angle)
        : c(std::cos(angle))
        , s(std::sin(angle))
    {
    }
};

inline Vec2 rotate(Rot q, Vec2 v) { return { q.c * v.x - q.s * v.y, q.s * v.x + q.c * v.y }; }
inline Vec2 invRotate(Rot q, Vec2 v) { return { q.c * v.x + q.s * v.y, -q.s * v.x + q.c * v.y }; }

struct Transform {
    Vec2 p;
    Rot q;
};

inline Vec2 mul(const Transform& t, Vec2 v) { return rotate(t.q, v) + t.p; }
inline Vec2 invMul(const Transform& t, Vec2 v) { return invRotate(t.q, v - t.p); }

// 2x2 matrix stored as columns.
struct Mat22 {
    Vec2 ex { 1.0f, 0.0f };
    Vec2 ey { 0.0f, 1.0f };

    [[nodiscard]] Mat22 inverse() const
    {
        const float a = ex.x, b = ey.x, c = ex.y, d = ey.y;
        float det = a * d - b * c;
        if (det != 0.0f)
            det = 1.0f / det;
        Mat22 m;
        m.ex = { det * d, -det * c };
        m.ey = { -det * b, det * a };
        return m;
    }
};

inline Vec2 mul(const Mat22& m, Vec2 v)
{
    return { m.ex.x * v.x + m.ey.x * v.y, m.ex.y * v.x + m.ey.y * v.y };
}

struct AABB {
    Vec2 lower;
    Vec2 upper;
    [[nodiscard]] bool overlaps(const AABB& o, float margin = 0.0f) const
    {
        return !(o.lower.x > upper.x + margin || o.upper.x < lower.x - margin || o.lower.y > upper.y + margin || o.upper.y < lower.y - margin);
    }
};

} // namespace phys
