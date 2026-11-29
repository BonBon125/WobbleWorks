#include "physics/World.hpp"

#include <cmath>
#include <cstdio>

using phys::MaterialType;
using phys::Shape;
using phys::Vec2;

#define CHECK(cond, msg)                                                         \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::fprintf(stderr, "FAIL: %s (%s:%d)\n", msg, __FILE__, __LINE__); \
            return 1;                                                            \
        }                                                                        \
    } while (0)

namespace {

constexpr float kDt = 1.0f / 120.0f;

void makeFloor(phys::World& w)
{ // top surface at y = 0 (y points down)
    w.createBody(Shape::box(20.0f, 1.0f), MaterialType::Wood, { 0.0f, 1.0f }, 0.0f, true);
}

int boxRestsOnFloor()
{
    phys::World w;
    makeFloor(w);
    auto* box = w.createBody(Shape::box(0.5f, 0.5f), MaterialType::Wood, { 0.0f, -3.0f });
    for (int i = 0; i < 600; ++i)
        w.step(kDt);
    CHECK(std::abs(box->position.y + 0.5f) < 0.05f, "box should rest on the floor");
    CHECK(box->velocity.length() < 0.05f, "resting box should be still");
    return 0;
}

int rubberBounces()
{
    phys::World w;
    makeFloor(w);
    auto* ball = w.createBody(Shape::circle(0.5f), MaterialType::Rubber, { 0.0f, -5.0f });
    bool falling = false, bounced = false;
    for (int i = 0; i < 240; ++i) {
        w.step(kDt);
        if (ball->velocity.y > 5.0f)
            falling = true;
        if (falling && ball->velocity.y < -5.0f)
            bounced = true;
    }
    CHECK(bounced, "rubber ball should bounce high");
    return 0;
}

int iceSlidesWoodStops()
{
    phys::World ice, wood;
    makeFloor(ice);
    makeFloor(wood);
    auto* a = ice.createBody(Shape::box(0.5f, 0.5f), MaterialType::Ice, { 0.0f, -0.5f });
    auto* b = wood.createBody(Shape::box(0.5f, 0.5f), MaterialType::Wood, { 0.0f, -0.5f });
    a->velocity = { 5.0f, 0.0f };
    b->velocity = { 5.0f, 0.0f };
    for (int i = 0; i < 120; ++i) {
        ice.step(kDt);
        wood.step(kDt);
    }
    CHECK(a->velocity.x > 3.5f, "ice should keep sliding");
    CHECK(b->velocity.x < 0.5f, "wood should stop quickly");
    return 0;
}

int pulleyHeavierWins()
{
    phys::World w;
    auto* lead = w.createBody(Shape::box(0.5f, 0.5f), MaterialType::Lead, { -2.0f, -5.0f });
    auto* wood = w.createBody(Shape::box(0.5f, 0.5f), MaterialType::Wood, { 2.0f, -5.0f });
    w.createPulley(lead, { 0.0f, -0.5f }, wood, { 0.0f, -0.5f }, { -2.0f, -10.0f }, { 2.0f, -10.0f });
    for (int i = 0; i < 120; ++i)
        w.step(kDt);
    CHECK(lead->position.y > -4.0f, "lead should go down");
    CHECK(wood->position.y < -6.0f, "wood should go up");
    return 0;
}

int springHangs()
{
    phys::World w;
    auto* box = w.createBody(Shape::box(0.5f, 0.5f), MaterialType::Wood, { 0.0f, 2.0f }); // 1 kg
    w.createSpring(nullptr, { 0.0f, 0.0f }, box, { 0.0f, 0.0f }, 2.0f, 1.0f, 0.7f);
    for (int i = 0; i < 1200; ++i)
        w.step(kDt);
    const float expected = 9.81f / (4.0f * phys::kPi * phys::kPi); // g / omega^2
    CHECK(std::abs((box->position.y - 2.0f) - expected) < 0.03f, "spring stretch should match g/omega^2");
    return 0;
}

int springSnaps()
{
    phys::World w;
    auto* lead = w.createBody(Shape::box(0.5f, 0.5f), MaterialType::Lead, { 0.0f, 2.0f });
    w.createSpring(nullptr, { 0.0f, 0.0f }, lead, { 0.0f, 0.0f }, 2.0f, 0.3f, 0.2f);
    for (int i = 0; i < 360; ++i)
        w.step(kDt);
    CHECK(!w.snaps.empty(), "weak spring should snap under lead");
    CHECK(w.joints().empty(), "snapped spring should be removed");
    return 0;
}

} // namespace

int main()
{
    int failures = 0;
    failures += boxRestsOnFloor();
    failures += rubberBounces();
    failures += iceSlidesWoodStops();
    failures += pulleyHeavierWins();
    failures += springHangs();
    failures += springSnaps();
    if (failures == 0)
        std::puts("All physics tests passed!");
    return failures;
}
