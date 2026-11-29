#include "physics/Body.hpp"

#include <algorithm>
#include <cfloat>

namespace phys {

Body::Body(std::uint32_t bodyId, const Shape& s, MaterialType m, Vec2 p, float a, bool st)
    : id(bodyId)
    , shape(s)
    , material(m)
    , isStatic(st)
    , position(p)
    , angle(a)
{
    updateMass();
    synchronize();
}

void Body::setMaterial(MaterialType m)
{
    material = m;
    updateMass();
}
void Body::setStatic(bool s)
{
    isStatic = s;
    updateMass();
}
void Body::setShape(const Shape& s)
{
    shape = s;
    updateMass();
    synchronize();
}
void Body::setTransform(Vec2 p, float a)
{
    position = p;
    angle = a;
    synchronize();
}

void Body::updateMass()
{
    const MaterialInfo& info = materialInfo(material);
    friction = info.friction;
    restitution = info.restitution;
    // a little "rolling resistance" so balls eventually stop
    angularDamping = shape.type == ShapeType::Circle ? 0.25f : 0.05f;

    if (isStatic) {
        mass = invMass = inertia = invInertia = 0.0f;
        velocity = { };
        angularVelocity = 0.0f;
        return;
    }
    const MassData md = shape.computeMass(info.density);
    mass = md.mass;
    invMass = mass > 0.0f ? 1.0f / mass : 0.0f;
    inertia = md.inertia;
    invInertia = inertia > 0.0f ? 1.0f / inertia : 0.0f;
}

void Body::synchronize()
{
    xf.p = position;
    xf.q = Rot(angle);
    if (shape.type == ShapeType::Circle) {
        const Vec2 r { shape.radius, shape.radius };
        aabb = { position - r, position + r };
        return;
    }
    Vec2 lo { FLT_MAX, FLT_MAX };
    Vec2 hi { -FLT_MAX, -FLT_MAX };
    for (int i = 0; i < shape.count; ++i) {
        const Vec2 w = mul(xf, shape.vertices[i]);
        lo = { std::min(lo.x, w.x), std::min(lo.y, w.y) };
        hi = { std::max(hi.x, w.x), std::max(hi.y, w.y) };
    }
    aabb = { lo, hi };
}

} // namespace phys
