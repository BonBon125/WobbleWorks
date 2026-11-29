#include "physics/Arbiter.hpp"

#include <algorithm>

namespace phys {
namespace {

    constexpr float kBaumgarte = 0.2f;
    constexpr float kLinearSlop = 0.01f;
    constexpr float kRestitutionThreshold = 1.0f;
    constexpr float kImpactReportSpeed = 1.5f;

    void applyPair(Body* a, Body* b, Vec2 p, Vec2 rA, Vec2 rB)
    {
        a->velocity -= p * a->invMass;
        a->angularVelocity -= a->invInertia * cross(rA, p);
        b->velocity += p * b->invMass;
        b->angularVelocity += b->invInertia * cross(rB, p);
    }

} // namespace

Arbiter::Arbiter(Body* bodyA, Body* bodyB)
    : a(bodyA)
    , b(bodyB)
{
}

void Arbiter::update(const Manifold& m)
{
    friction = mixFriction(a->friction, b->friction);
    restitution = mixRestitution(a->restitution, b->restitution);

    std::array<ContactConstraint, 2> merged { };
    for (int i = 0; i < m.count; ++i) {
        ContactConstraint c;
        c.point = m.points[i].point;
        c.separation = m.points[i].separation;
        c.feature = m.points[i].feature;
        c.fresh = true;
        for (int k = 0; k < count; ++k) {
            if (contacts[k].feature == c.feature) {
                c.normalImpulse = contacts[k].normalImpulse;
                c.tangentImpulse = contacts[k].tangentImpulse;
                c.fresh = false;
                break;
            }
        }
        merged[i] = c;
    }
    contacts = merged;
    count = m.count;
    normal = m.normal;
}

void Arbiter::preStep(float invDt, std::vector<ImpactEvent>& impacts)
{
    const Vec2 t = cross(normal, 1.0f);
    float strongest = 0.0f;
    Vec2 strongestPoint;

    for (int i = 0; i < count; ++i) {
        ContactConstraint& c = contacts[i];
        c.rA = c.point - a->position;
        c.rB = c.point - b->position;

        const float rnA = cross(c.rA, normal);
        const float rnB = cross(c.rB, normal);
        const float kNormal = a->invMass + b->invMass + a->invInertia * rnA * rnA + b->invInertia * rnB * rnB;
        c.normalMass = kNormal > 0.0f ? 1.0f / kNormal : 0.0f;

        const float rtA = cross(c.rA, t);
        const float rtB = cross(c.rB, t);
        const float kTangent = a->invMass + b->invMass + a->invInertia * rtA * rtA + b->invInertia * rtB * rtB;
        c.tangentMass = kTangent > 0.0f ? 1.0f / kTangent : 0.0f;

        const Vec2 dv = b->velocityAt(c.point) - a->velocityAt(c.point);
        const float vn = dot(dv, normal);

        // speculative contact: allow closing the gap; penetration: Baumgarte push-out
        if (c.separation > 0.0f) {
            c.bias = -c.separation * invDt;
        } else {
            c.bias = -kBaumgarte * invDt * std::min(0.0f, c.separation + kLinearSlop);
        }
        if (vn < -kRestitutionThreshold)
            c.bias = std::max(c.bias, -restitution * vn);

        if (c.fresh && -vn > strongest) {
            strongest = -vn;
            strongestPoint = c.point;
        }
        c.fresh = false;

        // warm start
        const Vec2 p = normal * c.normalImpulse + t * c.tangentImpulse;
        applyPair(a, b, p, c.rA, c.rB);
    }

    if (strongest > kImpactReportSpeed) {
        ImpactEvent e;
        e.point = strongestPoint;
        e.normal = normal;
        e.speed = strongest;
        e.bodyA = a->id;
        e.bodyB = b->id;
        e.materialA = a->material;
        e.materialB = b->material;
        e.massA = a->mass;
        e.massB = b->mass;
        impacts.push_back(e);
    }
}

void Arbiter::solve()
{
    const Vec2 t = cross(normal, 1.0f);
    for (int i = 0; i < count; ++i) {
        ContactConstraint& c = contacts[i];

        // normal impulse (non-penetration)
        Vec2 dv = b->velocity + cross(b->angularVelocity, c.rB) - a->velocity - cross(a->angularVelocity, c.rA);
        const float vn = dot(dv, normal);
        float dPn = c.normalMass * (-vn + c.bias);
        const float pn0 = c.normalImpulse;
        c.normalImpulse = std::max(pn0 + dPn, 0.0f);
        dPn = c.normalImpulse - pn0;
        applyPair(a, b, normal * dPn, c.rA, c.rB);

        // friction impulse (Coulomb cone)
        dv = b->velocity + cross(b->angularVelocity, c.rB) - a->velocity - cross(a->angularVelocity, c.rA);
        const float vt = dot(dv, t);
        float dPt = c.tangentMass * (-vt);
        const float maxPt = friction * c.normalImpulse;
        const float pt0 = c.tangentImpulse;
        c.tangentImpulse = std::clamp(pt0 + dPt, -maxPt, maxPt);
        dPt = c.tangentImpulse - pt0;
        applyPair(a, b, t * dPt, c.rA, c.rB);
    }
}

} // namespace phys
