#include "physics/Body.hpp"
#include <cfloat>

namespace sb {

void Body::setShape(ShapeKind k, float s)
{
    kind = k;
    size = s;
    shape = Shape::fromKind(k, s);
}

void Body::computeMass()
{
    const Material& m = getMaterial(material);
    mass = shape.area() * m.density;
    inertia = shape.inertia(m.density);
    if (type == BodyType::Static || mass <= 0.f) {
        invMass = 0.f;
        invInertia = 0.f;
    } else {
        invMass = 1.f / mass;
        invInertia = inertia > 0.f ? 1.f / inertia : 0.f;
    }
}

Vec2 Body::support(Vec2 dirWorld) const
{
    if (shape.type == ShapeType::Circle)
        return position + dirWorld.normalized() * shape.radius;
    Vec2 dl = rot.inverseRotate(dirWorld);
    float best = -FLT_MAX;
    Vec2 bestV;
    for (const Vec2& v : shape.vertices) {
        float d = dot(v, dl);
        if (d > best) {
            best = d;
            bestV = v;
        }
    }
    return localToWorld(bestV);
}

bool Body::containsPoint(Vec2 p) const
{
    if (shape.type == ShapeType::Circle)
        return (p - position).lengthSq() <= shape.radius * shape.radius;
    Vec2 l = worldToLocal(p);
    for (size_t i = 0; i < shape.vertices.size(); ++i)
        if (dot(shape.normals[i], l - shape.vertices[i]) > 0.f)
            return false;
    return true;
}

} // namespace sb
