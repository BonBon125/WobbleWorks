#pragma once

#include "physics/Arbiter.hpp"
#include "physics/Body.hpp"
#include "physics/Joints.hpp"

#include <cstdint>
#include <map>
#include <memory>
#include <vector>

namespace phys {

struct SnapEvent {
    Vec2 a;
    Vec2 b;
};

class World {
public:
    World();

    Body* createBody(const Shape& shape, MaterialType material, Vec2 position, float angle = 0.0f, bool isStatic = false);
    void destroyBody(Body* body);

    // nullptr body == attach that end to the fixed world.
    SpringJoint* createSpring(Body* a, Vec2 localA, Body* b, Vec2 localB, float restLength, float frequencyHz, float dampingRatio);
    PulleyJoint* createPulley(Body* a, Vec2 localA, Body* b, Vec2 localB, Vec2 wheelA, Vec2 wheelB, float ratio = 1.0f);
    MouseJoint* createMouseJoint(Body* body, Vec2 target, float maxForce);
    void destroyJoint(Joint* joint);

    void clear();
    void clearContacts() { arbiters_.clear(); }
    void step(float dt);

    [[nodiscard]] Body* findBody(std::uint32_t id) const;
    [[nodiscard]] Joint* findJoint(std::uint32_t id) const;
    [[nodiscard]] Body* bodyAt(Vec2 p) const;
    [[nodiscard]] bool overlaps(const Body& probe, std::uint32_t ignoreId, float tolerance) const;

    [[nodiscard]] Body* ground() const { return ground_.get(); }
    [[nodiscard]] const std::vector<std::unique_ptr<Body>>& bodies() const { return bodies_; }
    [[nodiscard]] const std::vector<std::unique_ptr<Joint>>& joints() const { return joints_; }

    Vec2 gravity { 0.0f, 9.81f };
    int velocityIterations = 10;
    std::vector<ImpactEvent> impacts; // consumed by the game each frame
    std::vector<SnapEvent> snaps;

private:
    std::unique_ptr<Body> ground_;
    std::vector<std::unique_ptr<Body>> bodies_;
    std::vector<std::unique_ptr<Joint>> joints_;
    std::map<std::uint64_t, Arbiter> arbiters_;
    std::uint32_t nextBodyId_ = 1;
    std::uint32_t nextJointId_ = 1;
};

} // namespace phys
