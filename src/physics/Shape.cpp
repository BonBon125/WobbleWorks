#include "physics/Shape.hpp"
#include <cmath>

namespace sb {

Shape Shape::circle(float r)
{
    Shape s;
    s.type = ShapeType::Circle;
    s.radius = r;
    return s;
}

Shape Shape::box(float hw, float hh)
{
    Shape s;
    s.type = ShapeType::Polygon;
    s.vertices = { { -hw, -hh }, { hw, -hh }, { hw, hh }, { -hw, hh } };
    s.computeNormals();
    return s;
}

Shape Shape::regular(int sides, float r, float startAngle)
{
    Shape s;
    s.type = ShapeType::Polygon;
    for (int i = 0; i < sides; ++i) {
        float a = startAngle + 2.f * PI * i / sides;
        s.vertices.push_back({ r * std::cos(a), r * std::sin(a) });
    }
    s.computeNormals();
    return s;
}

Shape Shape::fromKind(ShapeKind kind, float size)
{
    switch (kind) {
    case ShapeKind::Box:
        return box(size * 0.5f, size * 0.5f);
    case ShapeKind::Plank:
        return box(size * 1.5f, size * 0.25f);
    case ShapeKind::Ball:
        return circle(size * 0.5f);
    case ShapeKind::Triangle:
        return regular(3, size * 0.62f, PI * 0.5f);
    case ShapeKind::Hexagon:
        return regular(6, size * 0.55f, 0.f);
    case ShapeKind::Nail:
        return circle(0.1f);
    }
    return circle(size * 0.5f);
}

void Shape::computeNormals()
{
    normals.clear();
    const size_t n = vertices.size();
    for (size_t i = 0; i < n; ++i) {
        Vec2 e = vertices[(i + 1) % n] - vertices[i];
        normals.push_back(Vec2(e.y, -e.x).normalized());
    }
}

float Shape::area() const
{
    if (type == ShapeType::Circle)
        return PI * radius * radius;
    float a = 0.f;
    const size_t n = vertices.size();
    for (size_t i = 0; i < n; ++i)
        a += cross(vertices[i], vertices[(i + 1) % n]);
    return 0.5f * std::fabs(a);
}

float Shape::inertia(float density) const
{
    if (type == ShapeType::Circle)
        return 0.5f * density * area() * radius * radius;
    float I = 0.f;
    const size_t n = vertices.size();
    for (size_t i = 0; i < n; ++i) {
        Vec2 p = vertices[i], q = vertices[(i + 1) % n];
        float c = cross(p, q);
        I += c * (dot(p, p) + dot(p, q) + dot(q, q));
    }
    return std::fabs(I) * density / 12.f;
}

float Shape::boundingRadius() const
{
    if (type == ShapeType::Circle)
        return radius;
    float r2 = 0.f;
    for (const Vec2& v : vertices)
        r2 = std::max(r2, v.lengthSq());
    return std::sqrt(r2);
}

AABB Shape::computeAABB(Vec2 pos, const Rot& rot) const
{
    if (type == ShapeType::Circle)
        return { { pos.x - radius, pos.y - radius }, { pos.x + radius, pos.y + radius } };
    AABB box { { 1e30f, 1e30f }, { -1e30f, -1e30f } };
    for (const Vec2& v : vertices) {
        Vec2 w = pos + rot.rotate(v);
        box.min.x = std::min(box.min.x, w.x);
        box.min.y = std::min(box.min.y, w.y);
        box.max.x = std::max(box.max.x, w.x);
        box.max.y = std::max(box.max.y, w.y);
    }
    return box;
}

} // namespace sb
