#pragma once

#include "physics/Material.hpp"
#include "physics/Math.hpp"
#include "physics/Shape.hpp"

#include <cstdint>

namespace phys {

// Rigid body. Public data on purpose: the game needs to inspect/edit everything.
struct Body {
    Body(std::uint32_t bodyId, const Shape& s, MaterialType m, Vec2 p, float a, bool st);

    std::uint32_t id = 0;
    Shape shape;
    MaterialType material = MaterialType::Wood;
    bool isStatic = false;
    bool permanent = false; // floor / walls: can't be moved or erased
    bool collides = true; // false only for the hidden world "ground" anchor

    Vec2 position;
    float angle = 0.0f;
    Vec2 velocity;
    float angularVelocity = 0.0f;
    Vec2 force;
    float torque = 0.0f;
    float linearDamping = 0.02f;
    float angularDamping = 0.05f;

    float mass = 0.0f;
    float invMass = 0.0f;
    float inertia = 0.0f;
    float invInertia = 0.0f;
    float friction = 0.5f;
    float restitution = 0.1f;

    Transform xf;
    AABB aabb;

    void setMaterial(MaterialType m);
    void setStatic(bool s);
    void setShape(const Shape& s);
    void setTransform(Vec2 p, float a);
    void updateMass();
    void synchronize();

    [[nodiscard]] Vec2 worldPoint(Vec2 local) const { return mul(xf, local); }
    [[nodiscard]] Vec2 localPoint(Vec2 world) const { return invMul(xf, world); }
    [[nodiscard]] Vec2 velocityAt(Vec2 world) const { return velocity + cross(angularVelocity, world - position); }
    [[nodiscard]] bool containsPoint(Vec2 world) const { return shape.containsLocal(localPoint(world)); }
};

} // namespace phys
