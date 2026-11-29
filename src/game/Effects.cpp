#include "game/Effects.hpp"

#include "game/Renderer.hpp"

#include <algorithm>
#include <cmath>

using namespace gfx;
using phys::Vec2;

float squishiness(phys::MaterialType m)
{
    switch (m) {
    case phys::MaterialType::Wood:
        return 0.8f;
    case phys::MaterialType::Rubber:
        return 1.5f;
    case phys::MaterialType::Ice:
        return 0.6f;
    case phys::MaterialType::Lead:
        return 0.35f;
    }
    return 1.0f;
}

namespace {
Color sparkColor(phys::MaterialType m)
{
    switch (m) {
    case phys::MaterialType::Wood:
        return rgba(255, 200, 90);
    case phys::MaterialType::Rubber:
        return rgba(255, 120, 170);
    case phys::MaterialType::Ice:
        return rgba(200, 240, 255);
    case phys::MaterialType::Lead:
        return rgba(255, 170, 60);
    }
    return rgba(255, 255, 255);
}
} // namespace

float Effects::rnd(float lo, float hi)
{
    std::uniform_real_distribution<float> d(lo, hi);
    return d(rng_);
}

void Effects::add(const Particle& p)
{
    if (particles_.size() < kMaxParticles)
        particles_.push_back(p);
}

void Effects::update(float dt)
{
    for (Particle& p : particles_) {
        p.life -= dt;
        p.vel.y += p.gravity * dt;
        p.vel *= std::max(0.0f, 1.0f - p.drag * dt);
        p.pos += p.vel * dt;
        p.angle += p.spin * dt;
    }
    std::erase_if(particles_, [](const Particle& p) { return p.life <= 0.0f; });

    // Squash & stretch = a damped spring that wobbles back to 0 (jelly feel).
    for (auto it = squash_.begin(); it != squash_.end();) {
        Squash& s = it->second;
        const float acc = -420.0f * s.amount - 14.0f * s.velocity;
        s.velocity += acc * dt;
        s.amount = std::clamp(s.amount + s.velocity * dt, -0.45f, 0.45f);
        if (std::abs(s.amount) < 0.002f && std::abs(s.velocity) < 0.02f) {
            it = squash_.erase(it);
        } else {
            ++it;
        }
    }

    shake_ *= std::exp(-10.0f * dt);
    if (shake_ < 0.05f)
        shake_ = 0.0f;
    shakeOffset_ = shake_ > 0.0f ? Vector2 { rnd(-shake_, shake_), rnd(-shake_, shake_) } : Vector2 { 0.0f, 0.0f };
}

void Effects::clear()
{
    particles_.clear();
    squash_.clear();
    shake_ = 0.0f;
    shakeOffset_ = { 0.0f, 0.0f };
}

void Effects::impact(Vec2 point, Vec2 normal, float speed, phys::MaterialType mat)
{
    const float strength = std::clamp((speed - 3.0f) / 12.0f, 0.0f, 1.0f);
    const Vec2 tangent { -normal.y, normal.x };
    const Color sc = sparkColor(mat);

    const int sparks = 5 + static_cast<int>(strength * 14.0f);
    for (int i = 0; i < sparks; ++i) {
        const Vec2 dir = (tangent * rnd(-1.0f, 1.0f) + normal * rnd(-0.5f, 0.5f) + Vec2 { 0.0f, -rnd(0.2f, 1.0f) }).normalized();
        Particle p;
        p.kind = ParticleKind::Spark;
        p.pos = point;
        p.vel = dir * (2.0f + speed * rnd(0.25f, 0.6f));
        p.life = p.maxLife = rnd(0.25f, 0.55f);
        p.size = 0.06f;
        p.gravity = 14.0f;
        p.drag = 1.5f;
        p.color = sc;
        add(p);
    }

    if (speed > 6.0f) { // big hit: cartoon stars!
        const Color starColors[4] = { rgba(255, 230, 80), rgba(255, 255, 255), rgba(255, 150, 200), rgba(130, 220, 255) };
        const int stars = 2 + static_cast<int>(strength * 5.0f);
        for (int i = 0; i < stars; ++i) {
            const Vec2 dir = (tangent * rnd(-1.0f, 1.0f) + Vec2 { 0.0f, -rnd(0.4f, 1.0f) }).normalized();
            Particle p;
            p.kind = ParticleKind::Star;
            p.pos = point;
            p.vel = dir * (1.5f + speed * 0.2f * rnd(0.7f, 1.2f));
            p.life = p.maxLife = rnd(0.6f, 1.0f);
            p.size = rnd(0.14f, 0.24f);
            p.gravity = 5.0f;
            p.drag = 1.0f;
            p.spin = rnd(-6.0f, 6.0f);
            p.color = starColors[i % 4];
            add(p);
        }
    }

    if (mat == phys::MaterialType::Wood || mat == phys::MaterialType::Ice) {
        for (int i = 0; i < 4 + static_cast<int>(strength * 4.0f); ++i) {
            Particle p;
            p.kind = ParticleKind::Chip;
            p.pos = point;
            p.vel = Vec2 { rnd(-3.0f, 3.0f), -rnd(1.0f, 4.0f) };
            p.life = p.maxLife = rnd(0.5f, 0.9f);
            p.size = rnd(0.06f, 0.12f);
            p.gravity = 16.0f;
            p.spin = rnd(-12.0f, 12.0f);
            p.color = mat == phys::MaterialType::Wood ? rgba(170, 115, 60) : rgba(215, 245, 255, 220);
            add(p);
        }
    } else if (mat == phys::MaterialType::Lead) {
        for (int i = 0; i < 4; ++i) {
            Particle p;
            p.kind = ParticleKind::Puff;
            p.pos = point + Vec2 { rnd(-0.3f, 0.3f), 0.0f };
            p.vel = Vec2 { rnd(-1.5f, 1.5f), -rnd(0.3f, 1.2f) };
            p.life = p.maxLife = rnd(0.5f, 0.8f);
            p.size = rnd(0.15f, 0.25f);
            p.gravity = -0.5f;
            p.drag = 2.0f;
            p.color = rgba(180, 170, 160);
            add(p);
        }
    }
}

void Effects::poof(Vec2 center, float radius, Color color)
{
    for (int i = 0; i < 14; ++i) {
        const float a = rnd(0.0f, 6.283f);
        const Vec2 dir { std::cos(a), std::sin(a) };
        Particle p;
        p.kind = ParticleKind::Puff;
        p.pos = center + dir * (radius * rnd(0.0f, 0.6f));
        p.vel = dir * rnd(1.0f, 3.0f);
        p.life = p.maxLife = rnd(0.4f, 0.7f);
        p.size = radius * rnd(0.35f, 0.55f);
        p.gravity = -1.0f;
        p.drag = 3.0f;
        p.color = mix(color, rgba(255, 255, 255), 0.4f);
        add(p);
    }
    for (int i = 0; i < 5; ++i) {
        const float a = rnd(0.0f, 6.283f);
        Particle p;
        p.kind = ParticleKind::Star;
        p.pos = center;
        p.vel = Vec2 { std::cos(a), std::sin(a) } * rnd(2.0f, 4.0f);
        p.life = p.maxLife = rnd(0.4f, 0.7f);
        p.size = rnd(0.08f, 0.14f);
        p.gravity = 0.0f;
        p.drag = 2.5f;
        p.spin = rnd(-5.0f, 5.0f);
        p.color = rgba(255, 255, 255);
        add(p);
    }
}

void Effects::snap(Vec2 a, Vec2 b)
{
    for (int i = 0; i < 16; ++i) {
        Particle p;
        p.kind = ParticleKind::Spark;
        p.pos = a + (b - a) * rnd(0.0f, 1.0f);
        p.vel = Vec2 { rnd(-6.0f, 6.0f), rnd(-7.0f, 2.0f) };
        p.life = p.maxLife = rnd(0.3f, 0.6f);
        p.size = 0.06f;
        p.gravity = 14.0f;
        p.drag = 1.0f;
        p.color = rgba(255, static_cast<int>(rnd(120.0f, 220.0f)), 60);
        add(p);
    }
    const Vec2 mid = (a + b) * 0.5f;
    for (int i = 0; i < 6; ++i) {
        const float ang = rnd(0.0f, 6.283f);
        Particle p;
        p.kind = ParticleKind::Star;
        p.pos = mid;
        p.vel = Vec2 { std::cos(ang), std::sin(ang) } * rnd(2.0f, 5.0f);
        p.life = p.maxLife = rnd(0.7f, 1.1f);
        p.size = rnd(0.18f, 0.26f);
        p.gravity = 4.0f;
        p.drag = 1.0f;
        p.spin = rnd(-6.0f, 6.0f);
        p.color = i % 2 ? rgba(255, 80, 60) : rgba(255, 220, 70);
        add(p);
    }
    addShake(5.0f);
}

void Effects::sparkle(Vec2 at, Color color)
{
    for (int i = 0; i < 8; ++i) {
        const float ang = static_cast<float>(i) / 8.0f * 6.283f + rnd(-0.2f, 0.2f);
        Particle p;
        p.kind = ParticleKind::Star;
        p.pos = at;
        p.vel = Vec2 { std::cos(ang), std::sin(ang) } * rnd(2.0f, 3.5f);
        p.life = p.maxLife = rnd(0.4f, 0.6f);
        p.size = rnd(0.09f, 0.14f);
        p.gravity = 0.0f;
        p.drag = 2.0f;
        p.spin = rnd(-5.0f, 5.0f);
        p.color = i % 2 ? color : rgba(255, 255, 255);
        add(p);
    }
}

void Effects::addSquash(std::uint32_t bodyId, Vec2 dir, float amount)
{
    if (amount < 0.02f)
        return;
    Squash& s = squash_[bodyId];
    if (std::abs(s.amount) < amount) {
        s.amount = amount;
        s.velocity = 0.0f;
        s.dir = dir.normalized();
    }
}

const Squash* Effects::squash(std::uint32_t bodyId) const
{
    const auto it = squash_.find(bodyId);
    return it == squash_.end() ? nullptr : &it->second;
}

void Effects::draw(const View& v) const
{
    for (const Particle& p : particles_) {
        const float t = std::clamp(p.life / p.maxLife, 0.0f, 1.0f);
        const float alpha = std::min(1.0f, t * 2.0f);
        const Vector2 s = v.toScreen(p.pos);
        switch (p.kind) {
        case ParticleKind::Spark: {
            const Vector2 tail = v.toScreen(p.pos - p.vel * 0.035f);
            DrawLineEx(tail, s, 2.5f, fade(p.color, alpha));
            DrawCircleV(s, 1.8f, fade(rgba(255, 255, 255), alpha));
            break;
        }
        case ParticleKind::Star: {
            const float r = v.px(p.size) * (0.6f + 0.4f * t);
            render::drawStar(s, r, p.angle, fade(p.color, alpha));
            render::drawStar(s, r * 0.45f, p.angle, fade(rgba(255, 255, 255), alpha));
            break;
        }
        case ParticleKind::Puff:
            DrawCircleV(s, v.px(p.size) * (1.0f + (1.0f - t) * 1.5f), fade(p.color, alpha * 0.45f));
            break;
        case ParticleKind::Chip: {
            const float w = v.px(p.size);
            DrawRectanglePro({ s.x, s.y, w, w * 0.6f }, { w * 0.5f, w * 0.3f }, p.angle * 57.2958f, fade(p.color, alpha));
            break;
        }
        }
    }
}
