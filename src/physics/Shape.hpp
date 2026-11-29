#pragma once

#include "physics/Math.hpp"

#include <array>
#include <cstdint>
#include <span>

namespace phys {

enum class ShapeType : std::uint8_t { Circle,
    Polygon };
inline constexpr int kMaxPolygonVertices = 8;

struct MassData {
    float mass = 0.0f;
    float inertia = 0.0f; // about the centroid
};

// Convex shape in body-local coordinates, centered on its centroid.
struct Shape {
    ShapeType type = ShapeType::Circle;
    float radius = 0.5f; // circles only
    int count = 0; // polygons only
    std::array<Vec2, kMaxPolygonVertices> vertices { };
    std::array<Vec2, kMaxPolygonVertices> normals { };

    static Shape circle(float radius);
    static Shape box(float halfWidth, float halfHeight);
    static Shape regularPolygon(int sides, float radius);
    static Shape polygon(std::span<const Vec2> points); // convex, any winding

    [[nodiscard]] MassData computeMass(float density) const;
    [[nodiscard]] float boundingRadius() const;
    [[nodiscard]] Shape scaled(float factor) const;
    [[nodiscard]] bool containsLocal(Vec2 p) const;
};

} // namespace phys
