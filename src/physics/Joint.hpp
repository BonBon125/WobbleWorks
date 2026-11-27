#pragma once
#include "core/Math.hpp"

namespace sb {

enum class JointType { Spring,
    Pulley,
    Pin,
    Mouse };

// One plain struct for all joint kinds keeps the World trivially copyable (for undo snapshots).
struct Joint {
    int id = -1;
    JointType type = JointType::Spring;
    int bodyA = -1, bodyB = -1;
    Vec2 localAnchorA, localAnchorB;

    // Spring (soft distance constraint)
    float restLength = 1.f;
    float frequency = 2.5f; // Hz  (tunable)
    float dampingRatio = 0.3f; // 0 = bouncy, 1 = critically damped (tunable)
    float maxStretch = 2.2f; // snaps when length > rest * maxStretch

    // Pulley
    Vec2 groundA, groundB; // wheel positions
    float ratio = 1.f;
    float constant = 0.f; // lengthA + ratio * lengthB
    float wheelRadius = 0.35f;
    float wheelAngle = 0.f; // visual spin, shared by both wheels
    float lengthA = 0.f, lengthB = 0.f;

    // Mouse joint
    Vec2 target;
    float maxForce = 0.f;

    bool broken = false;
    Vec2 breakPoint;

    // ---- solver scratch ----
    bool active = false;
    Vec2 rA, rB, u, uA, uB, C;
    float mass = 0.f, gamma = 0.f, bias = 0.f, impulse = 0.f, currentLength = 0.f, maxImpulse = 0.f;
    float k11 = 0.f, k12 = 0.f, k22 = 0.f; // inverted 2x2 effective mass
    Vec2 impulse2;
};

} // namespace sb
