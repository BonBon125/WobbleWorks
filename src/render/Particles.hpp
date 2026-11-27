#pragma once
#include "core/Math.hpp"
#include "render/Renderer.hpp"
#include <vector>

namespace sb {

struct Particle {
    Vec2 pos, vel;
    float life = 0.f, maxLife = 1.f, size = 0.1f, angle = 0.f, spin = 0.f;
    Color color;
    bool star = false;
};

class Particles {
public:
    void burst(Vec2 pos, Vec2 normal, float strength, Color accent);
    void puff(Vec2 pos, Color c);
    void update(float dt);
    void draw(Renderer& r) const;
    void clear() { items.clear(); }

private:
    std::vector<Particle> items;
};

} // namespace sb
