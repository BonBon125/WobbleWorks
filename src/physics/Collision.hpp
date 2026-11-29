#pragma once

#include "physics/Body.hpp"

#include <array>
#include <cstdint>

namespace phys {

inline constexpr float kSpeculativeDistance = 0.02f;

struct ManifoldPoint {
    Vec2 point; // world space, midway between the surfaces
    float separation = 0.0f; // negative = penetrating
    std::uint32_t feature = 0; // stable id for warm starting
};

struct Manifold {
    Vec2 normal; // world space, points from A to B
    std::array<ManifoldPoint, 2> points { };
    int count = 0;
};

// Returns true if the shapes touch (or are within `margin`).
bool collide(const Body& a, const Body& b, Manifold& out, float margin = kSpeculativeDistance);

} // namespace phys
