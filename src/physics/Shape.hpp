#pragma once
#include "core/Math.hpp"
#include <vector>

namespace sb {

enum class ShapeType { Circle,
    Polygon };
enum class ShapeKind { Box,
    Plank,
    Ball,
    Triangle,
    Hexagon,
    Nail };

struct Shape {
    ShapeType type = ShapeType::Circle;
    float radius = 0.5f; // circles
    std::vector<Vec2> vertices; // polygons: CCW, centred on the centroid
    std::vector<Vec2> normals; // outward edge normals

    static Shape circle(float r);
    static Shape box(float halfW, float halfH);
    static Shape regular(int sides, float r, float startAngle);
    static Shape fromKind(ShapeKind kind, float size);

    float area() const;
    float inertia(float density) const; // about the centroid
    float boundingRadius() const;
    AABB computeAABB(Vec2 pos, const Rot& rot) const;

private:
    void computeNormals();
};

} // namespace sb
