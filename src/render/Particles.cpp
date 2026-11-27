#include "render/Particles.hpp"
#include <cmath>

namespace sb {

void Particles::burst(Vec2 pos, Vec2 normal, float strength, Color accent)
{
    int count = std::clamp(static_cast<int>(3.f + strength * 1.2f), 4, 28);
    float base = std::atan2(normal.y, normal.x);
    for (int i = 0; i < count; ++i) {
        Particle p;
        p.star = (i % 2 == 0);
        float a = base + randRange(-1.3f, 1.3f);
        float spd = randRange(1.5f, 3.f + strength * 0.5f);
        p.pos = pos + normal * 0.05f;
        p.vel = Vec2(std::cos(a), std::sin(a)) * spd;
        p.life = p.maxLife = randRange(0.35f, 0.8f);
        p.size = p.star ? randRange(0.12f, 0.28f) : randRange(0.05f, 0.1f);
        p.angle = randRange(0.f, PI);
        p.spin = randRange(-8.f, 8.f);
        p.color = p.star ? (i % 4 == 0 ? Color(255, 255, 255) : Color(255, 230, 80)) : accent;
        items.push_back(p);
    }
}

void Particles::puff(Vec2 pos, Color c)
{
    for (int i = 0; i < 8; ++i) {
        Particle p;
        float a = 2.f * PI * i / 8.f;
        p.pos = pos;
        p.vel = Vec2(std::cos(a), std::sin(a)) * randRange(1.f, 2.f);
        p.life = p.maxLife = 0.35f;
        p.size = 0.07f;
        p.color = c;
        items.push_back(p);
    }
}

void Particles::update(float dt)
{
    for (Particle& p : items) {
        p.life -= dt;
        p.vel.y -= 6.f * dt;
        p.vel *= std::max(0.f, 1.f - 1.5f * dt);
        p.pos += p.vel * dt;
        p.angle += p.spin * dt;
    }
    std::erase_if(items, [](const Particle& p) { return p.life <= 0.f; });
}

void Particles::draw(Renderer& r) const
{
    for (const Particle& p : items) {
        float t = clampf(p.life / p.maxLife, 0.f, 1.f);
        Color c = p.color.withAlpha(int(255 * t));
        if (p.star) {
            std::vector<Vec2> pts;
            for (int k = 0; k < 8; ++k) {
                float rad = (k % 2 == 0) ? p.size : p.size * 0.4f;
                float a = p.angle + k * PI / 4.f;
                pts.push_back(p.pos + Vec2(std::cos(a), std::sin(a)) * rad);
            }
            r.fillPolygon(pts, c);
        } else {
            r.line(p.pos, p.pos - p.vel * 0.04f, c, 3.f);
        }
    }
}

} // namespace sb
