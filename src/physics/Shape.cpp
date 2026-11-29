#include "physics/Shape.hpp"

#include <algorithm>

namespace phys {

Shape Shape::circle(float r)
{
    Shape s;
    s.type = ShapeType::Circle;
    s.radius = std::max(r, 0.05f);
    s.count = 0;
    return s;
}

Shape Shape::box(float hw, float hh)
{
    const Vec2 pts[4] = { { -hw, -hh }, { hw, -hh }, { hw, hh }, { -hw, hh } };
    return polygon(pts);
}

Shape Shape::regularPolygon(int sides, float r)
{
    sides = std::clamp(sides, 3, kMaxPolygonVertices);
    std::array<Vec2, kMaxPolygonVertices> pts { };
    for (int i = 0; i < sides; ++i) {
        const float a = -kPi * 0.5f + 2.0f * kPi * static_cast<float>(i) / static_cast<float>(sides);
        pts[i] = { r * std::cos(a), r * std::sin(a) };
    }
    return polygon(std::span<const Vec2>(pts.data(), static_cast<std::size_t>(sides)));
}

Shape Shape::polygon(std::span<const Vec2> points)
{
    if (points.size() < 3)
        return circle(0.5f);
    Shape s;
    s.type = ShapeType::Polygon;
    s.radius = 0.0f;
    s.count = static_cast<int>(std::min<std::size_t>(points.size(), kMaxPolygonVertices));
    for (int i = 0; i < s.count; ++i)
        s.vertices[i] = points[i];

    // Enforce positive winding so outward normals are (e.y, -e.x).
    float area2 = 0.0f;
    for (int i = 0; i < s.count; ++i)
        area2 += cross(s.vertices[i], s.vertices[(i + 1) % s.count]);
    if (area2 < 0.0f)
        std::reverse(s.vertices.begin(), s.vertices.begin() + s.count);

    // Recenter on the centroid so body position == center of mass.
    Vec2 centroid;
    float area = 0.0f;
    const Vec2 ref = s.vertices[0];
    for (int i = 0; i < s.count; ++i) {
        const Vec2 e1 = s.vertices[i] - ref;
        const Vec2 e2 = s.vertices[(i + 1) % s.count] - ref;
        const float a = 0.5f * cross(e1, e2);
        area += a;
        centroid += (e1 + e2) * (a / 3.0f);
    }
    centroid = area > 1e-9f ? ref + centroid * (1.0f / area) : ref;
    for (int i = 0; i < s.count; ++i)
        s.vertices[i] -= centroid;

    for (int i = 0; i < s.count; ++i) {
        const Vec2 e = s.vertices[(i + 1) % s.count] - s.vertices[i];
        s.normals[i] = Vec2 { e.y, -e.x }.normalized();
    }
    return s;
}

MassData Shape::computeMass(float density) const
{
    MassData md;
    if (type == ShapeType::Circle) {
        md.mass = density * kPi * radius * radius;
        md.inertia = 0.5f * md.mass * radius * radius;
        return md;
    }
    float area = 0.0f;
    float inertia = 0.0f;
    for (int i = 0; i < count; ++i) {
        const Vec2 e1 = vertices[i];
        const Vec2 e2 = vertices[(i + 1) % count];
        const float d = cross(e1, e2);
        area += 0.5f * d;
        const float intx2 = e1.x * e1.x + e2.x * e1.x + e2.x * e2.x;
        const float inty2 = e1.y * e1.y + e2.y * e1.y + e2.y * e2.y;
        inertia += (0.25f / 3.0f) * d * (intx2 + inty2);
    }
    md.mass = density * area;
    md.inertia = density * inertia;
    return md;
}

float Shape::boundingRadius() const
{
    if (type == ShapeType::Circle)
        return radius;
    float r = 0.0f;
    for (int i = 0; i < count; ++i)
        r = std::max(r, vertices[i].length());
    return r;
}

Shape Shape::scaled(float factor) const
{
    Shape s = *this;
    if (type == ShapeType::Circle) {
        s.radius = radius * factor;
    } else {
        for (int i = 0; i < count; ++i)
            s.vertices[i] = vertices[i] * factor;
    }
    return s;
}

bool Shape::containsLocal(Vec2 p) const
{
    if (type == ShapeType::Circle)
        return p.lengthSq() <= radius * radius;
    for (int i = 0; i < count; ++i) {
        if (dot(normals[i], p - vertices[i]) > 0.0f)
            return false;
    }
    return true;
}

} // namespace phys
