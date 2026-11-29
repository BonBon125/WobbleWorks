#pragma once

#include "game/View.hpp"
#include "physics/Material.hpp"
#include "physics/Math.hpp"
#include "raylib.h"

#include <cstdint>
#include <random>
#include <unordered_map>
#include <vector>

struct Squash {
    float amount = 0.0f; // >0 squashed along dir, <0 stretched (wobbles back)
    float velocity = 0.0f;
    phys::Vec2 dir { 0.0f, 1.0f };
};

// Volume-ish-preserving squash: shrink along dir, bulge sideways.
inline phys::Vec2 deform(const Squash& s, phys::Vec2 rel)
{
    const float along = phys::dot(rel, s.dir);
    const phys::Vec2 side = rel - s.dir * along;
    return s.dir * (along * (1.0f - s.amount)) + side * (1.0f + 0.5f * s.amount);
}

float squishiness(phys::MaterialType m);

enum class ParticleKind : std::uint8_t { Spark,
    Star,
    Puff,
    Chip };

struct Particle {
    phys::Vec2 pos;
    phys::Vec2 vel;
    float life = 1.0f;
    float maxLife = 1.0f;
    float size = 0.1f; // meters
    float angle = 0.0f;
    float spin = 0.0f;
    float gravity = 9.8f;
    float drag = 0.0f;
    Color color { 255, 255, 255, 255 };
    ParticleKind kind = ParticleKind::Spark;
};

class Effects {
public:
    void update(float dt);
    void draw(const View& v) const;
    void clear();

    void impact(phys::Vec2 point, phys::Vec2 normal, float speed, phys::MaterialType mat);
    void poof(phys::Vec2 center, float radius, Color color);
    void snap(phys::Vec2 a, phys::Vec2 b);
    void sparkle(phys::Vec2 p, Color color);

    void addSquash(std::uint32_t bodyId, phys::Vec2 dir, float amount);
    [[nodiscard]] const Squash* squash(std::uint32_t bodyId) const;

    void addShake(float pixels) { shake_ = std::max(shake_, pixels); }
    [[nodiscard]] Vector2 shakeOffset() const { return shakeOffset_; }

private:
    static constexpr std::size_t kMaxParticles = 900;
    float rnd(float lo, float hi);
    void add(const Particle& p);

    std::vector<Particle> particles_;
    std::unordered_map<std::uint32_t, Squash> squash_;
    std::mt19937 rng_ { 12345u };
    float shake_ = 0.0f;
    Vector2 shakeOffset_ { 0.0f, 0.0f };
};
