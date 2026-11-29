#pragma once

#include "physics/World.hpp"

#include <vector>

// A plain-data copy of a scene. Used for undo/redo and "Stop resets the scene".
struct BodyRecord {
    phys::Shape shape;
    phys::MaterialType material { };
    bool isStatic = false;
    bool permanent = false;
    phys::Vec2 position;
    float angle = 0.0f;
};

struct SpringRecord {
    int a = -1; // index into bodies, -1 == fixed world
    int b = -1;
    phys::Vec2 localA;
    phys::Vec2 localB;
    float restLength = 1.0f;
    float frequency = 1.5f;
    float damping = 0.2f;
};

struct PulleyRecord {
    int a = -1;
    int b = -1;
    phys::Vec2 localA;
    phys::Vec2 localB;
    phys::Vec2 groundA;
    phys::Vec2 groundB;
    float ratio = 1.0f;
    float constant = 0.0f;
};

struct Blueprint {
    std::vector<BodyRecord> bodies;
    std::vector<SpringRecord> springs;
    std::vector<PulleyRecord> pulleys;
};

Blueprint capture(const phys::World& world);
void restore(phys::World& world, const Blueprint& bp);
