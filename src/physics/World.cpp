#include "physics/World.hpp"

#include <algorithm>
#include <utility>

namespace phys {
namespace {

    constexpr float kMaxLinearSpeed = 50.0f;
    constexpr float kMaxAngularSpeed = 60.0f;

    std::uint64_t pairKey(std::uint32_t a, std::uint32_t b)
    {
        if (a > b)
            std::swap(a, b);
        return (static_cast<std::uint64_t>(a) << 32) | b;
    }

} // namespace

World::World()
    : ground_(std::make_unique<Body>(0u, Shape::circle(0.1f), MaterialType::Wood, Vec2 { }, 0.0f, true))
{
    ground_->collides = false;
}

Body* World::createBody(const Shape& shape, MaterialType material, Vec2 position, float angle, bool isStatic)
{
    auto body = std::make_unique<Body>(nextBodyId_++, shape, material, position, angle, isStatic);
    Body* raw = body.get();
    bodies_.push_back(std::move(body));
    return raw;
}

void World::destroyBody(Body* body)
{
    if (!body)
        return;
    std::erase_if(joints_, [body](const std::unique_ptr<Joint>& j) { return j->a == body || j->b == body; });
    std::erase_if(arbiters_, [body](const auto& kv) { return kv.second.a == body || kv.second.b == body; });
    std::erase_if(bodies_, [body](const std::unique_ptr<Body>& b) { return b.get() == body; });
}

SpringJoint* World::createSpring(Body* a, Vec2 localA, Body* b, Vec2 localB, float restLength, float frequencyHz, float dampingRatio)
{
    if (!a)
        a = ground_.get();
    if (!b)
        b = ground_.get();
    auto j = std::make_unique<SpringJoint>(a, localA, b, localB, restLength, frequencyHz, dampingRatio);
    j->id = nextJointId_++;
    SpringJoint* raw = j.get();
    joints_.push_back(std::move(j));
    return raw;
}

PulleyJoint* World::createPulley(Body* a, Vec2 localA, Body* b, Vec2 localB, Vec2 wheelA, Vec2 wheelB, float ratio)
{
    if (!a)
        a = ground_.get();
    if (!b)
        b = ground_.get();
    auto j = std::make_unique<PulleyJoint>(a, localA, b, localB, wheelA, wheelB, ratio);
    j->id = nextJointId_++;
    PulleyJoint* raw = j.get();
    joints_.push_back(std::move(j));
    return raw;
}

MouseJoint* World::createMouseJoint(Body* body, Vec2 target, float maxForce)
{
    auto j = std::make_unique<MouseJoint>(ground_.get(), body, target, maxForce);
    j->id = nextJointId_++;
    MouseJoint* raw = j.get();
    joints_.push_back(std::move(j));
    return raw;
}

void World::destroyJoint(Joint* joint)
{
    std::erase_if(joints_, [joint](const std::unique_ptr<Joint>& j) { return j.get() == joint; });
}

void World::clear()
{
    joints_.clear();
    arbiters_.clear();
    bodies_.clear();
    impacts.clear();
    snaps.clear();
}

Body* World::findBody(std::uint32_t id) const
{
    for (const auto& b : bodies_) {
        if (b->id == id)
            return b.get();
    }
    return nullptr;
}

Joint* World::findJoint(std::uint32_t id) const
{
    for (const auto& j : joints_) {
        if (j->id == id)
            return j.get();
    }
    return nullptr;
}

Body* World::bodyAt(Vec2 p) const
{
    for (auto it = bodies_.rbegin(); it != bodies_.rend(); ++it) {
        if ((*it)->collides && (*it)->containsPoint(p))
            return it->get();
    }
    return nullptr;
}

bool World::overlaps(const Body& probe, std::uint32_t ignoreId, float tolerance) const
{
    for (const auto& bp : bodies_) {
        const Body& other = *bp;
        if (other.id == ignoreId || !other.collides)
            continue;
        if (!probe.aabb.overlaps(other.aabb))
            continue;
        Manifold m;
        if (!collide(probe, other, m, 0.0f))
            continue;
        for (int i = 0; i < m.count; ++i) {
            if (m.points[i].separation < -tolerance)
                return true;
        }
    }
    return false;
}

void World::step(float dt)
{
    if (dt <= 0.0f)
        return;
    const float invDt = 1.0f / dt;

    // 1) Collision detection: O(n^2) AABB broad phase (plenty for kid-sized scenes)
    const std::size_t n = bodies_.size();
    for (std::size_t i = 0; i < n; ++i) {
        Body* A = bodies_[i].get();
        if (!A->collides)
            continue;
        for (std::size_t j = i + 1; j < n; ++j) {
            Body* B = bodies_[j].get();
            if (!B->collides || (A->invMass == 0.0f && B->invMass == 0.0f))
                continue;
            const std::uint64_t key = pairKey(A->id, B->id);
            Manifold m;
            if (A->aabb.overlaps(B->aabb, kSpeculativeDistance) && collide(*A, *B, m)) {
                auto it = arbiters_.find(key);
                if (it == arbiters_.end())
                    it = arbiters_.emplace(key, Arbiter(A, B)).first;
                it->second.update(m);
            } else {
                arbiters_.erase(key);
            }
        }
    }

    // 2) Integrate forces -> velocities
    for (auto& bp : bodies_) {
        Body& b = *bp;
        if (b.invMass == 0.0f)
            continue;
        b.velocity += (gravity + b.force * b.invMass) * dt;
        b.angularVelocity += b.torque * b.invInertia * dt;
        b.velocity *= 1.0f / (1.0f + dt * b.linearDamping);
        b.angularVelocity *= 1.0f / (1.0f + dt * b.angularDamping);
    }

    // 3) Prepare constraints (+ warm start)
    for (auto& kv : arbiters_)
        kv.second.preStep(invDt, impacts);
    for (auto& j : joints_)
        j->preStep(dt);

    // 4) Sequential impulses
    for (int it = 0; it < velocityIterations; ++it) {
        for (auto& kv : arbiters_)
            kv.second.solve();
        for (auto& j : joints_)
            j->solve();
    }

    // 5) Integrate velocities -> positions
    for (auto& bp : bodies_) {
        Body& b = *bp;
        if (b.invMass == 0.0f)
            continue;
        const float speedSq = b.velocity.lengthSq();
        if (speedSq > kMaxLinearSpeed * kMaxLinearSpeed)
            b.velocity *= kMaxLinearSpeed / std::sqrt(speedSq);
        b.angularVelocity = std::clamp(b.angularVelocity, -kMaxAngularSpeed, kMaxAngularSpeed);
        b.position += b.velocity * dt;
        b.angle += b.angularVelocity * dt;
        b.force = { };
        b.torque = 0.0f;
        b.synchronize();
    }

    // 6) Remove snapped springs
    for (auto it = joints_.begin(); it != joints_.end();) {
        if ((*it)->broken) {
            if ((*it)->type == JointType::Spring) {
                const auto* s = static_cast<const SpringJoint*>(it->get());
                snaps.push_back({ s->anchorA(), s->anchorB() });
            }
            it = joints_.erase(it);
        } else {
            ++it;
        }
    }
}

} // namespace phys
