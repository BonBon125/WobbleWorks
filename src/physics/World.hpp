#pragma once
#include "physics/Body.hpp"
#include "physics/Collision.hpp"
#include "physics/Joint.hpp"
#include <vector>

namespace sb {

struct Impact {
    Vec2 point, normal;
    float speed; // approach speed (m/s)
    MaterialType material; // material of the faster body (used for the sound)
    int bodyA, bodyB;
};

class World {
public:
    Vec2 gravity { 0.f, -9.8f };
    bool gravityEnabled = true;
    int velocityIterations = 10;
    int positionIterations = 3;

    std::vector<Body> bodies;
    std::vector<Joint> joints;

    // events produced by the last step()
    std::vector<Impact> impacts;
    std::vector<Vec2> breakEvents;

    int addBody(Body b);
    Body* getBody(int id);
    const Body* getBody(int id) const;
    void removeBody(int id);

    int addJoint(Joint j);
    Joint* getJoint(int id);
    const Joint* getJoint(int id) const;
    void removeJoint(int id);

    void step(float dt);

private:
    int nextBodyId = 1, nextJointId = 1;
    std::vector<Manifold> manifolds; // persisted for warm starting

    void collide();
    void integrateForces(float dt);
    void prepareContacts(float dt);
    void solveContacts();
    void integratePositions(float dt);
    void prepareJoint(Joint& j, float dt);
    void solveJointVelocity(Joint& j);
    void solveJointPosition(Joint& j);
    bool connectedByPin(int a, int b) const;
};

} // namespace sb
