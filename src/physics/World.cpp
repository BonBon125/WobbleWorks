#include "physics/World.hpp"
#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace sb {
namespace {

    constexpr float kBaumgarte = 0.2f;
    constexpr float kSlop = 0.01f;
    constexpr float kMaxBiasVelocity = 4.f;
    constexpr float kRestitutionThreshold = 1.0f;
    constexpr float kImpactThreshold = 1.5f;
    constexpr float kMaxSpeed = 45.f;

    inline long long pairKey(int a, int b)
    {
        return (static_cast<long long>(a) << 32) | static_cast<unsigned int>(b);
    }

    // Inverts the symmetric 2x2 matrix [[a, b], [b, d]] into j.k11/k12/k22.
    inline void invert2x2(float a, float b, float d, Joint& j)
    {
        float det = a * d - b * b;
        if (std::fabs(det) < 1e-12f) {
            j.k11 = j.k12 = j.k22 = 0.f;
            return;
        }
        det = 1.f / det;
        j.k11 = d * det;
        j.k12 = -b * det;
        j.k22 = a * det;
    }
    inline Vec2 mulK(const Joint& j, Vec2 v) { return { j.k11 * v.x + j.k12 * v.y, j.k12 * v.x + j.k22 * v.y }; }

} // namespace

// ------------------------------------------------------------ bodies / joints

int World::addBody(Body b)
{
    b.id = nextBodyId++;
    b.computeMass();
    b.updateRot();
    b.updateAABB();
    bodies.push_back(std::move(b));
    return bodies.back().id;
}

Body* World::getBody(int id)
{
    for (Body& b : bodies)
        if (b.id == id)
            return &b;
    return nullptr;
}
const Body* World::getBody(int id) const
{
    for (const Body& b : bodies)
        if (b.id == id)
            return &b;
    return nullptr;
}

void World::removeBody(int id)
{
    std::erase_if(joints, [id](const Joint& j) { return j.bodyA == id || j.bodyB == id; });
    std::erase_if(bodies, [id](const Body& b) { return b.id == id; });
    std::erase_if(manifolds, [id](const Manifold& m) { return m.idA == id || m.idB == id; });
}

int World::addJoint(Joint j)
{
    j.id = nextJointId++;
    joints.push_back(j);
    return j.id;
}
Joint* World::getJoint(int id)
{
    for (Joint& j : joints)
        if (j.id == id)
            return &j;
    return nullptr;
}
const Joint* World::getJoint(int id) const
{
    for (const Joint& j : joints)
        if (j.id == id)
            return &j;
    return nullptr;
}
void World::removeJoint(int id)
{
    std::erase_if(joints, [id](const Joint& j) { return j.id == id; });
}

bool World::connectedByPin(int a, int b) const
{
    for (const Joint& j : joints)
        if (j.type == JointType::Pin && ((j.bodyA == a && j.bodyB == b) || (j.bodyA == b && j.bodyB == a)))
            return true;
    return false;
}

// ------------------------------------------------------------ step

void World::step(float dt)
{
    impacts.clear();
    breakEvents.clear();

    for (Body& b : bodies) {
        b.updateRot();
        b.updateAABB();
    }

    collide();
    integrateForces(dt);
    prepareContacts(dt);
    for (Joint& j : joints)
        prepareJoint(j, dt);

    for (int i = 0; i < velocityIterations; ++i) {
        for (Joint& j : joints)
            solveJointVelocity(j);
        solveContacts();
    }

    integratePositions(dt);
    for (int i = 0; i < positionIterations; ++i)
        for (Joint& j : joints)
            solveJointPosition(j);

    for (Body& b : bodies) {
        b.force = { 0.f, 0.f };
        b.torque = 0.f;
        b.squash *= std::exp(-9.f * dt);
        b.updateRot();
        b.updateAABB();
    }
    for (const Joint& j : joints)
        if (j.broken)
            breakEvents.push_back(j.breakPoint);
    std::erase_if(joints, [](const Joint& j) { return j.broken; });
}

void World::collide()
{
    std::unordered_map<long long, int> old;
    old.reserve(manifolds.size() * 2 + 1);
    for (size_t i = 0; i < manifolds.size(); ++i)
        old[pairKey(manifolds[i].idA, manifolds[i].idB)] = static_cast<int>(i);

    std::vector<Manifold> next;
    next.reserve(manifolds.size() + 8);

    const int n = static_cast<int>(bodies.size());
    for (int i = 0; i < n; ++i) {
        Body& A = bodies[i];
        if (!A.collidable)
            continue;
        for (int j = i + 1; j < n; ++j) {
            Body& B = bodies[j];
            if (!B.collidable)
                continue;
            if (A.isStatic() && B.isStatic())
                continue;
            if (!A.aabb.overlaps(B.aabb))
                continue;
            if (connectedByPin(A.id, B.id))
                continue;

            Manifold m;
            if (!sb::collide(A, B, m))
                continue;
            m.idA = A.id;
            m.idB = B.id;
            m.ia = i;
            m.ib = j;
            const Material& ma = getMaterial(A.material);
            const Material& mb = getMaterial(B.material);
            m.friction = std::sqrt(ma.friction * mb.friction);
            m.restitution = std::max(ma.restitution, mb.restitution);

            auto it = old.find(pairKey(A.id, B.id));
            if (it != old.end()) {
                // warm start: copy accumulated impulses from matching points
                const Manifold& om = manifolds[it->second];
                for (int k = 0; k < m.count; ++k)
                    for (int l = 0; l < om.count; ++l)
                        if ((m.pts[k].point - om.pts[l].point).lengthSq() < 0.05f * 0.05f) {
                            m.pts[k].Pn = om.pts[l].Pn;
                            m.pts[k].Pt = om.pts[l].Pt;
                            break;
                        }
            } else {
                // brand-new contact: is it a noticeable impact?
                const Vec2 p = m.pts[0].point;
                float approach = -dot(B.velocityAt(p) - A.velocityAt(p), m.normal);
                if (approach > kImpactThreshold) {
                    const bool aFaster = !A.isStatic() && (B.isStatic() || A.velocity.lengthSq() >= B.velocity.lengthSq());
                    impacts.push_back({ p, m.normal, approach, aFaster ? A.material : B.material, A.id, B.id });
                    float amount = std::min(0.4f, approach * 0.035f);
                    if (!A.isStatic()) {
                        A.squash = std::max(A.squash, amount);
                        A.squashAxis = m.normal;
                    }
                    if (!B.isStatic()) {
                        B.squash = std::max(B.squash, amount);
                        B.squashAxis = m.normal;
                    }
                }
            }
            next.push_back(m);
        }
    }
    manifolds = std::move(next);
}

void World::integrateForces(float dt)
{
    for (Body& b : bodies) {
        if (b.type != BodyType::Dynamic)
            continue;
        Vec2 acc = b.force * b.invMass;
        if (gravityEnabled)
            acc += gravity;
        b.velocity += acc * dt;
        b.angularVelocity += b.torque * b.invInertia * dt;
        b.velocity *= 1.f / (1.f + dt * 0.05f);
        b.angularVelocity *= 1.f / (1.f + dt * 0.2f);
        b.velocity = clampLength(b.velocity, kMaxSpeed);
    }
}

void World::prepareContacts(float dt)
{
    for (Manifold& m : manifolds) {
        Body& A = bodies[m.ia];
        Body& B = bodies[m.ib];
        const Vec2 n = m.normal;
        const Vec2 t = cross(n, 1.f);
        for (int k = 0; k < m.count; ++k) {
            ContactPoint& c = m.pts[k];
            c.rA = c.point - A.position;
            c.rB = c.point - B.position;

            float rnA = cross(c.rA, n), rnB = cross(c.rB, n);
            float kN = A.invMass + B.invMass + A.invInertia * rnA * rnA + B.invInertia * rnB * rnB;
            c.normalMass = kN > 0.f ? 1.f / kN : 0.f;

            float rtA = cross(c.rA, t), rtB = cross(c.rB, t);
            float kT = A.invMass + B.invMass + A.invInertia * rtA * rtA + B.invInertia * rtB * rtB;
            c.tangentMass = kT > 0.f ? 1.f / kT : 0.f;

            c.bias = std::min(kMaxBiasVelocity, (kBaumgarte / dt) * std::max(0.f, c.penetration - kSlop));

            Vec2 dv = B.velocity + cross(B.angularVelocity, c.rB) - A.velocity - cross(A.angularVelocity, c.rA);
            float vn = dot(dv, n);
            c.velocityBias = vn < -kRestitutionThreshold ? -m.restitution * vn : 0.f;

            Vec2 P = n * c.Pn + t * c.Pt; // warm start
            A.applyImpulse(-P, c.rA);
            B.applyImpulse(P, c.rB);
        }
    }
}

void World::solveContacts()
{
    for (Manifold& m : manifolds) {
        Body& A = bodies[m.ia];
        Body& B = bodies[m.ib];
        const Vec2 n = m.normal;
        const Vec2 t = cross(n, 1.f);
        for (int k = 0; k < m.count; ++k) {
            ContactPoint& c = m.pts[k];

            // friction
            Vec2 dv = B.velocity + cross(B.angularVelocity, c.rB) - A.velocity - cross(A.angularVelocity, c.rA);
            float vt = dot(dv, t);
            float lambda = -c.tangentMass * vt;
            float maxF = m.friction * c.Pn;
            float newPt = clampf(c.Pt + lambda, -maxF, maxF);
            lambda = newPt - c.Pt;
            c.Pt = newPt;
            Vec2 P = t * lambda;
            A.applyImpulse(-P, c.rA);
            B.applyImpulse(P, c.rB);

            // non-penetration + restitution
            dv = B.velocity + cross(B.angularVelocity, c.rB) - A.velocity - cross(A.angularVelocity, c.rA);
            float vn = dot(dv, n);
            lambda = -c.normalMass * (vn - std::max(c.velocityBias, c.bias));
            float newPn = std::max(c.Pn + lambda, 0.f);
            lambda = newPn - c.Pn;
            c.Pn = newPn;
            P = n * lambda;
            A.applyImpulse(-P, c.rA);
            B.applyImpulse(P, c.rB);
        }
    }
}

void World::integratePositions(float dt)
{
    for (Body& b : bodies) {
        if (b.type != BodyType::Dynamic)
            continue;
        b.position += b.velocity * dt;
        b.angle += b.angularVelocity * dt;
        b.updateRot();
    }
}

// ------------------------------------------------------------ joints

void World::prepareJoint(Joint& j, float dt)
{
    j.active = false;
    Body* A = getBody(j.bodyA);
    Body* B = getBody(j.bodyB);

    switch (j.type) {
    case JointType::Spring: {
        if (!A || !B) {
            j.broken = true;
            return;
        }
        j.rA = A->rot.rotate(j.localAnchorA);
        j.rB = B->rot.rotate(j.localAnchorB);
        Vec2 pA = A->position + j.rA, pB = B->position + j.rB;
        Vec2 d = pB - pA;
        float len = d.length();
        j.currentLength = len;
        if (len > j.restLength * j.maxStretch) { // SNAP!
            j.broken = true;
            j.breakPoint = (pA + pB) * 0.5f;
            return;
        }
        j.u = len > 1e-4f ? d / len : Vec2 { 0.f, 1.f };
        float crA = cross(j.rA, j.u), crB = cross(j.rB, j.u);
        float invMass = A->invMass + B->invMass + A->invInertia * crA * crA + B->invInertia * crB * crB;
        if (invMass <= 0.f)
            return;
        float m = 1.f / invMass;
        float C = len - j.restLength;
        float omega = 2.f * PI * j.frequency;
        float dcoef = 2.f * m * j.dampingRatio * omega;
        float k = m * omega * omega;
        float g = dt * (dcoef + dt * k);
        j.gamma = g > 0.f ? 1.f / g : 0.f;
        j.bias = C * dt * k * j.gamma;
        invMass += j.gamma;
        j.mass = invMass > 0.f ? 1.f / invMass : 0.f;
        Vec2 P = j.u * j.impulse; // warm start
        A->applyImpulse(-P, j.rA);
        B->applyImpulse(P, j.rB);
        j.active = true;
        break;
    }
    case JointType::Pin: {
        if (!A || !B) {
            j.broken = true;
            return;
        }
        j.rA = A->rot.rotate(j.localAnchorA);
        j.rB = B->rot.rotate(j.localAnchorB);
        float mA = A->invMass, mB = B->invMass, iA = A->invInertia, iB = B->invInertia;
        if (mA + mB <= 0.f)
            return;
        float k11 = mA + mB + iA * j.rA.y * j.rA.y + iB * j.rB.y * j.rB.y;
        float k12 = -iA * j.rA.x * j.rA.y - iB * j.rB.x * j.rB.y;
        float k22 = mA + mB + iA * j.rA.x * j.rA.x + iB * j.rB.x * j.rB.x;
        invert2x2(k11, k12, k22, j);
        A->applyImpulse(-j.impulse2, j.rA);
        B->applyImpulse(j.impulse2, j.rB);
        j.active = true;
        break;
    }
    case JointType::Pulley: {
        if (!A || !B) {
            j.broken = true;
            return;
        }
        j.rA = A->rot.rotate(j.localAnchorA);
        j.rB = B->rot.rotate(j.localAnchorB);
        Vec2 pA = A->position + j.rA, pB = B->position + j.rB;
        Vec2 dA = pA - j.groundA, dB = pB - j.groundB;
        float lenA = dA.length(), lenB = dB.length();
        j.uA = lenA > 1e-3f ? dA / lenA : Vec2 { 0.f, -1.f };
        j.uB = lenB > 1e-3f ? dB / lenB : Vec2 { 0.f, -1.f };
        float spin = j.groundA.x <= j.groundB.x ? 1.f : -1.f;
        j.wheelAngle += spin * (lenA - j.lengthA) / j.wheelRadius;
        j.lengthA = lenA;
        j.lengthB = lenB;
        float ruA = cross(j.rA, j.uA), ruB = cross(j.rB, j.uB);
        float mA = A->invMass + A->invInertia * ruA * ruA;
        float mB = B->invMass + B->invInertia * ruB * ruB;
        float m = mA + j.ratio * j.ratio * mB;
        j.mass = m > 0.f ? 1.f / m : 0.f;
        float C = j.constant - lenA - j.ratio * lenB;
        if (C > 0.02f) {
            j.impulse = 0.f;
            return;
        } // rope is slack
        Vec2 PA = j.uA * (-j.impulse);
        Vec2 PB = j.uB * (-j.ratio * j.impulse);
        A->applyImpulse(PA, j.rA);
        B->applyImpulse(PB, j.rB);
        j.active = true;
        break;
    }
    case JointType::Mouse: {
        if (!B || B->isStatic())
            return;
        j.rB = B->rot.rotate(j.localAnchorB);
        float m = B->mass;
        float omega = 2.f * PI * j.frequency;
        float dcoef = 2.f * m * j.dampingRatio * omega;
        float k = m * omega * omega;
        float g = dt * (dcoef + dt * k);
        j.gamma = g > 0.f ? 1.f / g : 0.f;
        float beta = dt * k * j.gamma;
        float mB = B->invMass, iB = B->invInertia;
        float k11 = mB + iB * j.rB.y * j.rB.y + j.gamma;
        float k12 = -iB * j.rB.x * j.rB.y;
        float k22 = mB + iB * j.rB.x * j.rB.x + j.gamma;
        invert2x2(k11, k12, k22, j);
        j.C = (B->position + j.rB - j.target) * beta;
        j.maxImpulse = j.maxForce * dt;
        B->angularVelocity *= 0.98f;
        B->applyImpulse(j.impulse2, j.rB);
        j.active = true;
        break;
    }
    }
}

void World::solveJointVelocity(Joint& j)
{
    if (!j.active)
        return;
    Body* A = getBody(j.bodyA);
    Body* B = getBody(j.bodyB);

    switch (j.type) {
    case JointType::Spring: {
        Vec2 vpA = A->velocity + cross(A->angularVelocity, j.rA);
        Vec2 vpB = B->velocity + cross(B->angularVelocity, j.rB);
        float Cdot = dot(j.u, vpB - vpA);
        float imp = -j.mass * (Cdot + j.bias + j.gamma * j.impulse);
        j.impulse += imp;
        Vec2 P = j.u * imp;
        A->applyImpulse(-P, j.rA);
        B->applyImpulse(P, j.rB);
        break;
    }
    case JointType::Pin: {
        Vec2 vpA = A->velocity + cross(A->angularVelocity, j.rA);
        Vec2 vpB = B->velocity + cross(B->angularVelocity, j.rB);
        Vec2 imp = -mulK(j, vpB - vpA);
        j.impulse2 += imp;
        A->applyImpulse(-imp, j.rA);
        B->applyImpulse(imp, j.rB);
        break;
    }
    case JointType::Pulley: {
        Vec2 vpA = A->velocity + cross(A->angularVelocity, j.rA);
        Vec2 vpB = B->velocity + cross(B->angularVelocity, j.rB);
        float Cdot = -dot(j.uA, vpA) - j.ratio * dot(j.uB, vpB);
        float imp = -j.mass * Cdot;
        float old = j.impulse;
        j.impulse = std::max(0.f, old + imp); // a rope can only pull
        imp = j.impulse - old;
        A->applyImpulse(j.uA * (-imp), j.rA);
        B->applyImpulse(j.uB * (-j.ratio * imp), j.rB);
        break;
    }
    case JointType::Mouse: {
        Vec2 Cdot = B->velocity + cross(B->angularVelocity, j.rB);
        Vec2 imp = -mulK(j, Cdot + j.C + j.impulse2 * j.gamma);
        Vec2 old = j.impulse2;
        j.impulse2 += imp;
        float len = j.impulse2.length();
        if (len > j.maxImpulse)
            j.impulse2 *= j.maxImpulse / len;
        imp = j.impulse2 - old;
        B->applyImpulse(imp, j.rB);
        break;
    }
    }
}

void World::solveJointPosition(Joint& j)
{
    Body* A = getBody(j.bodyA);
    Body* B = getBody(j.bodyB);
    if (!A || !B)
        return;

    if (j.type == JointType::Pin && j.active) {
        Vec2 rA = A->rot.rotate(j.localAnchorA), rB = B->rot.rotate(j.localAnchorB);
        Vec2 C = (B->position + rB) - (A->position + rA);
        float mA = A->invMass, mB = B->invMass, iA = A->invInertia, iB = B->invInertia;
        float k11 = mA + mB + iA * rA.y * rA.y + iB * rB.y * rB.y;
        float k12 = -iA * rA.x * rA.y - iB * rB.x * rB.y;
        float k22 = mA + mB + iA * rA.x * rA.x + iB * rB.x * rB.x;
        Joint tmp;
        invert2x2(k11, k12, k22, tmp);
        Vec2 imp = -mulK(tmp, C);
        A->position -= imp * mA;
        A->angle -= iA * cross(rA, imp);
        B->position += imp * mB;
        B->angle += iB * cross(rB, imp);
        A->updateRot();
        B->updateRot();
    } else if (j.type == JointType::Pulley) {
        Vec2 rA = A->rot.rotate(j.localAnchorA), rB = B->rot.rotate(j.localAnchorB);
        Vec2 dA = A->position + rA - j.groundA, dB = B->position + rB - j.groundB;
        float lenA = dA.length(), lenB = dB.length();
        Vec2 uA = lenA > 1e-3f ? dA / lenA : Vec2 { 0.f, -1.f };
        Vec2 uB = lenB > 1e-3f ? dB / lenB : Vec2 { 0.f, -1.f };
        float C = j.constant - lenA - j.ratio * lenB;
        if (C >= 0.f)
            return; // slack rope: nothing to fix
        float imp = -j.mass * C;
        Vec2 PA = uA * (-imp), PB = uB * (-j.ratio * imp);
        A->position += PA * A->invMass;
        A->angle += A->invInertia * cross(rA, PA);
        B->position += PB * B->invMass;
        B->angle += B->invInertia * cross(rB, PB);
        A->updateRot();
        B->updateRot();
    }
}

} // namespace sb
