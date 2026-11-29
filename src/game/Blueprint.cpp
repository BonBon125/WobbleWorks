#include "game/Blueprint.hpp"

#include <unordered_map>

Blueprint capture(const phys::World& world)
{
    Blueprint bp;
    std::unordered_map<const phys::Body*, int> index;
    for (const auto& b : world.bodies()) {
        index[b.get()] = static_cast<int>(bp.bodies.size());
        BodyRecord r;
        r.shape = b->shape;
        r.material = b->material;
        r.isStatic = b->isStatic;
        r.permanent = b->permanent;
        r.position = b->position;
        r.angle = b->angle;
        bp.bodies.push_back(r);
    }
    auto indexOf = [&](const phys::Body* b) {
        const auto it = index.find(b);
        return it == index.end() ? -1 : it->second;
    };
    for (const auto& j : world.joints()) {
        if (j->type == phys::JointType::Spring) {
            const auto& s = static_cast<const phys::SpringJoint&>(*j);
            bp.springs.push_back({ indexOf(s.a), indexOf(s.b), s.localA, s.localB, s.restLength, s.frequency, s.dampingRatio });
        } else if (j->type == phys::JointType::Pulley) {
            const auto& p = static_cast<const phys::PulleyJoint&>(*j);
            bp.pulleys.push_back({ indexOf(p.a), indexOf(p.b), p.localA, p.localB, p.groundA, p.groundB, p.ratio, p.constant });
        }
        // mouse joints are transient and never saved
    }
    return bp;
}

void restore(phys::World& world, const Blueprint& bp)
{
    world.clear();
    std::vector<phys::Body*> made;
    made.reserve(bp.bodies.size());
    for (const BodyRecord& r : bp.bodies) {
        phys::Body* b = world.createBody(r.shape, r.material, r.position, r.angle, r.isStatic);
        b->permanent = r.permanent;
        made.push_back(b);
    }
    auto at = [&](int i) -> phys::Body* {
        return (i >= 0 && i < static_cast<int>(made.size())) ? made[static_cast<std::size_t>(i)] : nullptr;
    };
    for (const SpringRecord& s : bp.springs) {
        world.createSpring(at(s.a), s.localA, at(s.b), s.localB, s.restLength, s.frequency, s.damping);
    }
    for (const PulleyRecord& p : bp.pulleys) {
        phys::PulleyJoint* j = world.createPulley(at(p.a), p.localA, at(p.b), p.localB, p.groundA, p.groundB, p.ratio);
        j->constant = p.constant;
        j->resetTravel();
    }
}
