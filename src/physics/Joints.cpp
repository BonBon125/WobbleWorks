#include "physics/Joints.hpp"

#include <algorithm>

namespace phys {
namespace {

    void applyPair(Body* a, Body* b, Vec2 p, Vec2 rA, Vec2 rB)
    {
        a->velocity -= p * a->invMass;
        a->angularVelocity -= a->invInertia * cross(rA, p);
        b->velocity += p * b->invMass;
        b->angularVelocity += b->invInertia * cross(rB, p);
    }

} // namespace

// ---------------------------------------------------------------- Spring
SpringJoint::SpringJoint(Body* bodyA, Vec2 la, Body* bodyB, Vec2 lb, float rest, float frequencyHz, float damping)
    : Joint(JointType::Spring, bodyA, bodyB)
    , localA(la)
    , localB(lb)
    , restLength(std::max(rest, 0.1f))
    , frequency(frequencyHz)
    , dampingRatio(damping)
{
}

float SpringJoint::strain() const
{
    const float d = length() - restLength;
    if (d >= 0.0f)
        return std::min(1.0f, d / maxStretch());
    return std::min(0.6f, -d / std::max(restLength, 0.1f)); // squished -> yellow/orange
}

void SpringJoint::preStep(float dt)
{
    rA_ = rotate(a->xf.q, localA);
    rB_ = rotate(b->xf.q, localB);
    const Vec2 d = (b->position + rB_) - (a->position + rA_);
    const float len = d.length();
    u_ = len > 1e-4f ? d * (1.0f / len) : Vec2 { 0.0f, 1.0f };

    const float crA = cross(rA_, u_);
    const float crB = cross(rB_, u_);
    float invMass = a->invMass + a->invInertia * crA * crA + b->invMass + b->invInertia * crB * crB;

    // Implicit (unconditionally stable) spring: k and c from frequency/damping.
    const float omega = 2.0f * kPi * frequency;
    const float k = kReferenceMass * omega * omega;
    const float c = 2.0f * kReferenceMass * dampingRatio * omega;
    const float C = len - restLength;
    gamma_ = dt * (c + dt * k);
    gamma_ = gamma_ > 0.0f ? 1.0f / gamma_ : 0.0f;
    bias_ = C * dt * k * gamma_;
    invMass += gamma_;
    mass_ = invMass > 0.0f ? 1.0f / invMass : 0.0f;

    applyPair(a, b, u_ * impulse_, rA_, rB_); // warm start

    // Snap if over-stretched for a moment (gives one red "danger" flash first).
    if (breakable && C > maxStretch()) {
        overload_ += dt;
        if (overload_ > 0.06f)
            broken = true;
    } else {
        overload_ = 0.0f;
    }
}

void SpringJoint::solve()
{
    const Vec2 vpA = a->velocity + cross(a->angularVelocity, rA_);
    const Vec2 vpB = b->velocity + cross(b->angularVelocity, rB_);
    const float cdot = dot(u_, vpB - vpA);
    const float imp = -mass_ * (cdot + bias_ + gamma_ * impulse_);
    impulse_ += imp;
    applyPair(a, b, u_ * imp, rA_, rB_);
}

// ---------------------------------------------------------------- Pulley
PulleyJoint::PulleyJoint(Body* bodyA, Vec2 la, Body* bodyB, Vec2 lb, Vec2 wheelA, Vec2 wheelB, float r)
    : Joint(JointType::Pulley, bodyA, bodyB)
    , groundA(wheelA)
    , groundB(wheelB)
    , localA(la)
    , localB(lb)
    , ratio(r)
{
    fitRope();
    resetTravel();
}

void PulleyJoint::applyA(Vec2 p)
{
    a->velocity += p * a->invMass;
    a->angularVelocity += a->invInertia * cross(rA_, p);
}

void PulleyJoint::applyB(Vec2 p)
{
    b->velocity += p * b->invMass;
    b->angularVelocity += b->invInertia * cross(rB_, p);
}

void PulleyJoint::preStep(float dt)
{
    rA_ = rotate(a->xf.q, localA);
    rB_ = rotate(b->xf.q, localB);
    const Vec2 dA = (a->position + rA_) - groundA;
    const Vec2 dB = (b->position + rB_) - groundB;
    const float lA = dA.length();
    const float lB = dB.length();
    uA_ = lA > 1e-3f ? dA * (1.0f / lA) : Vec2 { };
    uB_ = lB > 1e-3f ? dB * (1.0f / lB) : Vec2 { };

    const float ruA = cross(rA_, uA_);
    const float ruB = cross(rB_, uB_);
    const float mA = a->invMass + a->invInertia * ruA * ruA;
    const float mB = b->invMass + b->invInertia * ruB * ruB;
    const float m = mA + ratio * ratio * mB;
    mass_ = m > 0.0f ? 1.0f / m : 0.0f;
    massA_ = mA > 0.0f ? 1.0f / mA : 0.0f;
    massB_ = mB > 0.0f ? 1.0f / mB : 0.0f;

    const float invDt = 1.0f / dt;
    constexpr float kBeta = 0.2f;
    const float C = constant - lA - ratio * lB; // >= 0 means slack
    bias_ = C > 0.0f ? C * invDt : kBeta * C * invDt;

    const float cA = lA - kMinLength;
    stopActiveA_ = cA < 0.2f;
    biasA_ = cA > 0.0f ? cA * invDt : kBeta * cA * invDt;
    if (!stopActiveA_)
        stopA_ = 0.0f;

    const float cB = lB - kMinLength;
    stopActiveB_ = cB < 0.2f;
    biasB_ = cB > 0.0f ? cB * invDt : kBeta * cB * invDt;
    if (!stopActiveB_)
        stopB_ = 0.0f;

    applyA(uA_ * (stopA_ - impulse_));
    applyB(uB_ * (stopB_ - ratio * impulse_));
}

void PulleyJoint::solve()
{
    { // the rope (pull-only)
        const Vec2 vpA = a->velocity + cross(a->angularVelocity, rA_);
        const Vec2 vpB = b->velocity + cross(b->angularVelocity, rB_);
        const float cdot = -dot(uA_, vpA) - ratio * dot(uB_, vpB);
        float imp = -mass_ * (cdot + bias_);
        const float old = impulse_;
        impulse_ = std::max(0.0f, old + imp);
        imp = impulse_ - old;
        applyA(uA_ * -imp);
        applyB(uB_ * (-ratio * imp));
    }
    if (stopActiveA_) {
        const Vec2 vpA = a->velocity + cross(a->angularVelocity, rA_);
        float imp = -massA_ * (dot(uA_, vpA) + biasA_);
        const float old = stopA_;
        stopA_ = std::max(0.0f, old + imp);
        imp = stopA_ - old;
        applyA(uA_ * imp);
    }
    if (stopActiveB_) {
        const Vec2 vpB = b->velocity + cross(b->angularVelocity, rB_);
        float imp = -massB_ * (dot(uB_, vpB) + biasB_);
        const float old = stopB_;
        stopB_ = std::max(0.0f, old + imp);
        imp = stopB_ - old;
        applyB(uB_ * imp);
    }
}

// ---------------------------------------------------------------- Mouse
MouseJoint::MouseJoint(Body* ground, Body* body, Vec2 t, float force)
    : Joint(JointType::Mouse, ground, body)
    , target(t)
    , localAnchor(body->localPoint(t))
    , maxForce(force)
{
}

void MouseJoint::preStep(float dt)
{
    rB_ = rotate(b->xf.q, localAnchor);
    const float mass = b->mass;
    const float omega = 2.0f * kPi * frequency;
    const float d = 2.0f * mass * dampingRatio * omega;
    const float k = mass * omega * omega;
    gamma_ = dt * (d + dt * k);
    gamma_ = gamma_ > 0.0f ? 1.0f / gamma_ : 0.0f;
    const float beta = dt * k * gamma_;

    Mat22 K;
    K.ex.x = b->invMass + b->invInertia * rB_.y * rB_.y + gamma_;
    K.ex.y = -b->invInertia * rB_.x * rB_.y;
    K.ey.x = K.ex.y;
    K.ey.y = b->invMass + b->invInertia * rB_.x * rB_.x + gamma_;
    mass_ = K.inverse();

    C_ = (b->position + rB_ - target) * beta;
    b->angularVelocity *= 0.98f; // keep dangling things from spinning forever
    maxImpulse_ = maxForce * dt;

    b->velocity += impulse_ * b->invMass;
    b->angularVelocity += b->invInertia * cross(rB_, impulse_);
}

void MouseJoint::solve()
{
    const Vec2 cdot = b->velocity + cross(b->angularVelocity, rB_);
    Vec2 imp = mul(mass_, -(cdot + C_ + impulse_ * gamma_));
    const Vec2 old = impulse_;
    impulse_ += imp;
    if (impulse_.lengthSq() > maxImpulse_ * maxImpulse_)
        impulse_ *= maxImpulse_ / impulse_.length();
    imp = impulse_ - old;
    b->velocity += imp * b->invMass;
    b->angularVelocity += b->invInertia * cross(rB_, imp);
}

} // namespace phys
