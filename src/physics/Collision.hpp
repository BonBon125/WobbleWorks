#pragma once
#include "physics/Body.hpp"

namespace sb {

struct ContactPoint {
    Vec2 point;
    float penetration = 0.f;
    // solver cache
    Vec2 rA, rB;
    float normalMass = 0.f, tangentMass = 0.f, bias = 0.f, velocityBias = 0.f;
    float Pn = 0.f, Pt = 0.f; // accumulated impulses (also used for warm starting)
};

struct Manifold {
    int idA = -1, idB = -1; // body ids
    int ia = -1, ib = -1; // body indices for the current step
    Vec2 normal; // from A to B
    ContactPoint pts[2];
    int count = 0;
    float friction = 0.f, restitution = 0.f;
};

// Narrow phase. Fills normal / points / penetrations. Returns true on overlap.
bool collide(const Body& a, const Body& b, Manifold& m);

} // namespace sb
