#pragma once
#include "core/Math.hpp"
#include "physics/Material.hpp"
#include "physics/Shape.hpp"

namespace sb {

enum class BodyType { Static,
    Dynamic };
enum class BodyStyle { Normal,
    Floor,
    Wall,
    Nail };

struct Body {
    int id = -1;
    BodyType type = BodyType::Dynamic;
    BodyStyle style = BodyStyle::Normal;
    ShapeKind kind = ShapeKind::Box;
    float size = 1.f;
    Shape shape = Shape::circle(0.5f);
    MaterialType material = MaterialType::Wood;

    Vec2 position;
    float angle = 0.f;
    Rot rot;
    Vec2 velocity;
    float angularVelocity = 0.f;
    Vec2 force;
    float torque = 0.f;

    float mass = 0.f, invMass = 0.f, inertia = 0.f, invInertia = 0.f;
    bool collidable = true;

    // purely visual: squash-and-stretch after an impact
    Vec2 squashAxis { 0.f, 1.f };
    float squash = 0.f;

    AABB aabb;

    void setShape(ShapeKind k, float s);
    void computeMass();
    void updateRot() { rot = Rot(angle); }
    void updateAABB() { aabb = shape.computeAABB(position, rot); }
    bool isStatic() const { return type == BodyType::Static; }
    bool isBoundary() const { return style == BodyStyle::Floor || style == BodyStyle::Wall; }

    Vec2 localToWorld(Vec2 p) const { return position + rot.rotate(p); }
    Vec2 worldToLocal(Vec2 p) const { return rot.inverseRotate(p - position); }
    Vec2 velocityAt(Vec2 worldPoint) const { return velocity + cross(angularVelocity, worldPoint - position); }
    void applyImpulse(Vec2 impulse, Vec2 r)
    {
        velocity += impulse * invMass;
        angularVelocity += invInertia * cross(r, impulse);
    }
    Vec2 support(Vec2 dirWorld) const;
    bool containsPoint(Vec2 worldPoint) const;
};

} // namespace sb
