#pragma once

#include "physics/Body.hpp"

#include <algorithm>
#include <cstdint>

namespace phys {

enum class JointType : std::uint8_t { Spring,
    Pulley,
    Mouse };

class Joint {
public:
    Joint(JointType jointType, Body* bodyA, Body* bodyB)
        : type(jointType)
        , a(bodyA)
        , b(bodyB)
    {
    }
    virtual ~Joint() = default;
    Joint(const Joint&) = delete;
    Joint& operator=(const Joint&) = delete;

    virtual void preStep(float dt) = 0;
    virtual void solve() = 0;

    JointType type;
    Body* a;
    Body* b;
    std::uint32_t id = 0;
    bool broken = false;
};

// Soft spring. Stiffness is given as a *frequency* measured against a 1 kg
// reference block, so heavier things genuinely stretch it further (lead sags
// ~11x more than wood - a great thing for kids to notice).
class SpringJoint final : public Joint {
public:
    static constexpr float kReferenceMass = 1.0f;

    SpringJoint(Body* bodyA, Vec2 la, Body* bodyB, Vec2 lb, float rest, float frequencyHz, float damping);

    void preStep(float dt) override;
    void solve() override;

    [[nodiscard]] Vec2 anchorA() const { return a->worldPoint(localA); }
    [[nodiscard]] Vec2 anchorB() const { return b->worldPoint(localB); }
    [[nodiscard]] float length() const { return distance(anchorA(), anchorB()); }
    [[nodiscard]] float maxStretch() const { return std::max(3.0f, 2.0f * restLength); }
    // 0 = relaxed (green) ... 1 = about to snap (red)
    [[nodiscard]] float strain() const;

    Vec2 localA;
    Vec2 localB;
    float restLength;
    float frequency;
    float dampingRatio;
    bool breakable = true;

private:
    Vec2 u_, rA_, rB_;
    float mass_ = 0.0f, gamma_ = 0.0f, bias_ = 0.0f, impulse_ = 0.0f;
    float overload_ = 0.0f;
};

// Ideal rope over two fixed wheels: lengthA + ratio*lengthB <= constant.
// The rope can only pull (never push), and each side has a "knot stop" so
// bodies can't get sucked into the wheel.
class PulleyJoint final : public Joint {
public:
    static constexpr float kWheelRadius = 0.35f;
    static constexpr float kMinLength = 0.6f;

    PulleyJoint(Body* bodyA, Vec2 la, Body* bodyB, Vec2 lb, Vec2 wheelA, Vec2 wheelB, float r);

    void preStep(float dt) override;
    void solve() override;

    [[nodiscard]] Vec2 anchorA() const { return a->worldPoint(localA); }
    [[nodiscard]] Vec2 anchorB() const { return b->worldPoint(localB); }
    [[nodiscard]] float lengthA() const { return distance(anchorA(), groundA); }
    [[nodiscard]] float lengthB() const { return distance(anchorB(), groundB); }
    [[nodiscard]] float slack() const { return constant - (lengthA() + ratio * lengthB()); }
    [[nodiscard]] float ropeTravel() const { return lengthA() - lengthA0_; }
    void fitRope() { constant = lengthA() + ratio * lengthB(); }
    void resetTravel() { lengthA0_ = lengthA(); }

    Vec2 groundA;
    Vec2 groundB;
    Vec2 localA;
    Vec2 localB;
    float ratio;
    float constant = 0.0f;

private:
    void applyA(Vec2 p);
    void applyB(Vec2 p);

    Vec2 uA_, uB_, rA_, rB_;
    float mass_ = 0.0f, massA_ = 0.0f, massB_ = 0.0f;
    float bias_ = 0.0f, biasA_ = 0.0f, biasB_ = 0.0f;
    float impulse_ = 0.0f, stopA_ = 0.0f, stopB_ = 0.0f;
    bool stopActiveA_ = false, stopActiveB_ = false;
    float lengthA0_ = 0.0f;
};

// Soft "tractor beam" pulling a body point toward the cursor.
class MouseJoint final : public Joint {
public:
    MouseJoint(Body* ground, Body* body, Vec2 t, float force);

    void preStep(float dt) override;
    void solve() override;

    [[nodiscard]] Vec2 anchor() const { return b->worldPoint(localAnchor); }

    Vec2 target;
    Vec2 localAnchor;
    float maxForce;
    float frequency = 4.0f;
    float dampingRatio = 0.7f;

private:
    Vec2 rB_, C_, impulse_;
    Mat22 mass_;
    float gamma_ = 0.0f;
    float maxImpulse_ = 0.0f;
};

} // namespace phys
