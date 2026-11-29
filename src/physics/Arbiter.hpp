#pragma once

#include "physics/Body.hpp"
#include "physics/Collision.hpp"

#include <array>
#include <cstdint>
#include <vector>

namespace phys {

// Reported once when a NEW contact slams together fast enough. The game turns
// these into sounds, particles and squash-and-stretch.
struct ImpactEvent {
    Vec2 point;
    Vec2 normal;
    float speed = 0.0f;
    std::uint32_t bodyA = 0;
    std::uint32_t bodyB = 0;
    MaterialType materialA { };
    MaterialType materialB { };
    float massA = 0.0f; // 0 == static
    float massB = 0.0f;
};

struct ContactConstraint {
    Vec2 point;
    float separation = 0.0f;
    std::uint32_t feature = 0;
    Vec2 rA;
    Vec2 rB;
    float normalImpulse = 0.0f;
    float tangentImpulse = 0.0f;
    float normalMass = 0.0f;
    float tangentMass = 0.0f;
    float bias = 0.0f;
    bool fresh = true;
};

// Persistent contact between two bodies (enables warm starting => stable stacks).
class Arbiter {
public:
    Arbiter(Body* bodyA, Body* bodyB);

    void update(const Manifold& m);
    void preStep(float invDt, std::vector<ImpactEvent>& impacts);
    void solve();

    Body* a;
    Body* b;
    Vec2 normal;
    std::array<ContactConstraint, 2> contacts { };
    int count = 0;
    float friction = 0.0f;
    float restitution = 0.0f;
};

} // namespace phys
