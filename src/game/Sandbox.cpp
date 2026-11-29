#include "game/Sandbox.hpp"

#include "game/Renderer.hpp"

#include <algorithm>
#include <cmath>

using namespace gfx;
using phys::MaterialType;
using phys::Vec2;

namespace {

constexpr float kToolbarHeight = 84.0f;
constexpr float kFixedStep = 1.0f / 120.0f;
constexpr int kMaxStepsPerFrame = 6;
constexpr float kGridSize = 0.25f;
constexpr float kOverlapTolerance = 0.03f;
constexpr float kDeg = phys::kPi / 180.0f;
constexpr std::size_t kMaxUndo = 100;
constexpr const char* kToolNames[] = { "Move", "Box", "Ball", "Triangle", "Hexagon", "Plank", "Spring", "Pulley", "Nail", "Eraser" };

float pointSegmentDistance(Vec2 p, Vec2 a, Vec2 b)
{
    const Vec2 ab = b - a;
    const float l2 = ab.lengthSq();
    const float t = l2 > 1e-9f ? std::clamp(phys::dot(p - a, ab) / l2, 0.0f, 1.0f) : 0.0f;
    return phys::distance(p, a + ab * t);
}

Sfx impactSound(MaterialType m)
{
    switch (m) {
    case MaterialType::Wood:
        return Sfx::Knock;
    case MaterialType::Rubber:
        return Sfx::Boing;
    case MaterialType::Ice:
        return Sfx::Clink;
    case MaterialType::Lead:
        return Sfx::Thud;
    }
    return Sfx::Knock;
}

float randomRange(float lo, float hi)
{
    return lo + (hi - lo) * static_cast<float>(GetRandomValue(0, 10000)) / 10000.0f;
}

Vec2 jointCenter(const phys::Joint& j)
{
    if (j.type == phys::JointType::Spring) {
        const auto& s = static_cast<const phys::SpringJoint&>(j);
        return (s.anchorA() + s.anchorB()) * 0.5f;
    }
    if (j.type == phys::JointType::Pulley) {
        const auto& p = static_cast<const phys::PulleyJoint&>(j);
        return (p.groundA + p.groundB) * 0.5f;
    }
    return j.b->position;
}

// Try nudging a body upward until it no longer overlaps (kid-friendly "pop up").
bool liftToFree(const phys::World& world, phys::Body* b)
{
    const Vec2 start = b->position;
    for (int i = 0; i <= 40; ++i) {
        b->setTransform(start - Vec2 { 0.0f, 0.05f * static_cast<float>(i) }, b->angle);
        if (!world.overlaps(*b, b->id, kOverlapTolerance))
            return true;
    }
    b->setTransform(start, b->angle);
    return false;
}

void drawArcArrow(Vector2 c, float r, bool headLeft, Color col)
{
    const float a0 = 200.0f * kDeg;
    const float a1 = 340.0f * kDeg;
    std::vector<Vector2> pts;
    for (int i = 0; i <= 12; ++i) {
        const float a = a0 + (a1 - a0) * static_cast<float>(i) / 12.0f;
        pts.push_back({ c.x + std::cos(a) * r, c.y + std::sin(a) * r });
    }
    render::polyline(pts, 3.0f, col, false, true);
    const float a = headLeft ? a0 : a1;
    const Vector2 e { c.x + std::cos(a) * r, c.y + std::sin(a) * r };
    const Vector2 dir = headLeft ? Vector2 { std::sin(a), -std::cos(a) } : Vector2 { -std::sin(a), std::cos(a) };
    const Vector2 perp { -dir.y, dir.x };
    DrawTriangle(e + dir * 6.0f, e + perp * 5.0f, e - perp * 5.0f, col);
}

} // namespace

// ====================================================================== setup
Sandbox::Sandbox(int screenWidth, int screenHeight)
    : width_(screenWidth)
    , height_(screenHeight)
{
    view_.ppm = 50.0f;
    worldWidth_ = static_cast<float>(width_) / view_.ppm;
    floorTop_ = static_cast<float>(height_) / view_.ppm - 1.0f;
    buildEnvironment();
    buildDemoScene();
}

void Sandbox::buildEnvironment()
{
    const float w = worldWidth_;
    auto* floor = world_.createBody(phys::Shape::box(w * 0.5f + 2.0f, 1.0f), MaterialType::Wood, { w * 0.5f, floorTop_ + 1.0f }, 0.0f, true);
    floor->permanent = true;
    auto* left = world_.createBody(phys::Shape::box(1.0f, 30.0f), MaterialType::Wood, { -1.0f, floorTop_ - 28.0f }, 0.0f, true);
    left->permanent = true;
    auto* right = world_.createBody(phys::Shape::box(1.0f, 30.0f), MaterialType::Wood, { w + 1.0f, floorTop_ - 28.0f }, 0.0f, true);
    right->permanent = true;
}

void Sandbox::buildDemoScene()
{
    using phys::Shape;
    const float F = floorTop_;

    // 1) a stack of wooden boxes
    for (int i = 0; i < 3; ++i)
        world_.createBody(Shape::box(0.5f, 0.5f), MaterialType::Wood, { 2.5f, F - 0.5f - static_cast<float>(i) });

    // 2) a bouncy rubber ball
    world_.createBody(Shape::circle(0.5f), MaterialType::Rubber, { 5.0f, F - 7.0f });

    // 3) an ice cube on a nailed-down ramp
    const Vec2 rampPos { 8.5f, F - 4.0f };
    const float rampAngle = 0.35f;
    world_.createBody(Shape::box(1.8f, 0.15f), MaterialType::Wood, rampPos, rampAngle, true);
    const Vec2 iceLocal { -1.2f, -0.15f - 0.4f - 0.01f };
    world_.createBody(Shape::box(0.4f, 0.4f), MaterialType::Ice, rampPos + phys::rotate(phys::Rot(rampAngle), iceLocal), rampAngle);

    // 4) a catapult: nailed triangle, plank, little box, lead ball waiting to drop
    constexpr float triR = 0.65f;
    world_.createBody(Shape::regularPolygon(3, triR), MaterialType::Wood, { 13.0f, F - triR * 0.5f }, 0.0f, true);
    const float plankY = F - triR * 1.5f - 0.15f - 0.005f;
    world_.createBody(Shape::box(1.6f, 0.15f), MaterialType::Wood, { 13.0f, plankY });
    world_.createBody(Shape::box(0.3f, 0.3f), MaterialType::Wood, { 11.8f, plankY - 0.15f - 0.3f - 0.005f });
    world_.createBody(Shape::circle(0.45f), MaterialType::Lead, { 14.2f, F - 9.0f });

    // 5) a pulley: heavy lead vs light wood
    auto* heavy = world_.createBody(Shape::box(0.5f, 0.5f), MaterialType::Lead, { 17.0f, F - 6.0f });
    auto* light = world_.createBody(Shape::box(0.5f, 0.5f), MaterialType::Wood, { 20.0f, F - 4.0f });
    world_.createPulley(heavy, { 0.0f, -0.5f }, light, { 0.0f, -0.5f }, { 17.0f, 3.2f }, { 20.0f, 3.2f });

    // 6) a rubber ball hanging from the ceiling on a soft spring
    auto* bob = world_.createBody(Shape::circle(0.5f), MaterialType::Rubber, { 23.5f, 6.0f });
    world_.createSpring(nullptr, { 23.5f, 2.6f }, bob, { 0.0f, 0.0f }, 3.4f, 0.7f, 0.1f);
}

// ====================================================================== modes & history
void Sandbox::enterPlay()
{
    beforePlay_ = capture(world_);
    mode_ = Mode::Play;
    pending_ = { };
    drag_ = { };
    wheelDrag_ = { };
    activeSlider_ = -1;
    clearSelection();
    world_.clearContacts();
    world_.impacts.clear();
    world_.snaps.clear();
    accumulator_ = 0.0f;
    soundCooldown_.clear();
    audio_.play(Sfx::Zap, 1.2f, 0.5f);
}

void Sandbox::enterBuild()
{
    releaseGrab();
    restoreScene(beforePlay_); // everything jumps back to where it was built
    mode_ = Mode::Build;
    effects_.clear();
    soundCooldown_.clear();
    audio_.play(Sfx::Pop, 0.8f, 0.6f);
}

void Sandbox::pushUndo(Blueprint before)
{
    undoStack_.push_back(std::move(before));
    if (undoStack_.size() > kMaxUndo)
        undoStack_.erase(undoStack_.begin());
    redoStack_.clear();
}

void Sandbox::checkpoint() { pushUndo(capture(world_)); }

void Sandbox::undo()
{
    if (mode_ != Mode::Build || undoStack_.empty()) {
        audio_.play(Sfx::Bonk, 1.0f, 0.5f);
        return;
    }
    redoStack_.push_back(capture(world_));
    const Blueprint bp = std::move(undoStack_.back());
    undoStack_.pop_back();
    restoreScene(bp);
    audio_.play(Sfx::Whoosh, 1.6f, 0.5f);
}

void Sandbox::redo()
{
    if (mode_ != Mode::Build || redoStack_.empty()) {
        audio_.play(Sfx::Bonk, 1.0f, 0.5f);
        return;
    }
    undoStack_.push_back(capture(world_));
    const Blueprint bp = std::move(redoStack_.back());
    redoStack_.pop_back();
    restoreScene(bp);
    audio_.play(Sfx::Whoosh, 1.9f, 0.5f);
}

void Sandbox::restoreScene(const Blueprint& bp)
{
    restore(world_, bp);
    clearSelection();
    pending_ = { };
    drag_ = { };
    wheelDrag_ = { };
    activeSlider_ = -1;
}

// ====================================================================== frame update
void Sandbox::update(float dt)
{
    dt = std::min(dt, 0.05f);
    time_ += dt;
    const Vector2 mouse = GetMousePosition();
    const Vec2 mouseWorld = view_.toWorld(mouse);

    handleKeyboard();
    const bool overUi = handleUi(mouse);

    if (mode_ == Mode::Build) {
        updateBuild(mouseWorld, overUi);
    } else {
        updatePlay(dt, mouseWorld, overUi);
    }
    effects_.update(dt);

    int cursor = MOUSE_CURSOR_DEFAULT;
    if (!overUi) {
        if (mode_ == Mode::Play) {
            const phys::Body* b = world_.bodyAt(mouseWorld);
            if (mouseJoint_)
                cursor = MOUSE_CURSOR_RESIZE_ALL;
            else if (b && !b->isStatic)
                cursor = MOUSE_CURSOR_POINTING_HAND;
        } else if (tool_ == Tool::Hand && pickBody(mouseWorld, false)) {
            cursor = MOUSE_CURSOR_POINTING_HAND;
        } else if (isShapeTool(tool_)) {
            cursor = MOUSE_CURSOR_CROSSHAIR;
        }
    }
    if (cursor != cursor_) {
        SetMouseCursor(cursor);
        cursor_ = cursor;
    }
}

void Sandbox::handleKeyboard()
{
    const bool ctrl = IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL);
    const bool shift = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
    if (IsKeyPressed(KEY_SPACE))
        perform(Action::TogglePlay, 0);

    if (mode_ == Mode::Build) {
        if (ctrl && IsKeyPressed(KEY_Z)) {
            if (shift)
                redo();
            else
                undo();
        }
        if (ctrl && IsKeyPressed(KEY_Y))
            redo();
        if (IsKeyPressed(KEY_DELETE) || IsKeyPressed(KEY_BACKSPACE))
            perform(Action::Delete, 0);
        if (!ctrl && IsKeyPressed(KEY_G))
            perform(Action::Grid, 0);
        if (!ctrl && IsKeyPressed(KEY_R))
            perform(Action::Rotate, 0);
        if (IsKeyPressed(KEY_ESCAPE)) {
            pending_ = { };
            clearSelection();
        }
        if (!ctrl) {
            for (int i = 0; i < 9; ++i) {
                if (IsKeyPressed(KEY_ONE + i))
                    perform(Action::PickTool, i);
            }
            if (IsKeyPressed(KEY_ZERO))
                perform(Action::PickTool, 9);
        }
    } else if (IsKeyPressed(KEY_S)) {
        perform(Action::SlowMo, 0);
    }
}

bool Sandbox::handleUi(Vector2 mouse)
{
    bool over = mouse.y < kToolbarHeight;
    if (panelVisible() && CheckCollisionPointRec(mouse, panelRect()))
        over = true;

    if (activeSlider_ >= 0) {
        std::vector<Slider> sliders = layoutSliders();
        if (activeSlider_ < static_cast<int>(sliders.size()) && IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
            Slider& s = sliders[static_cast<std::size_t>(activeSlider_)];
            const float t = std::clamp((mouse.x - s.rect.x) / s.rect.width, 0.0f, 1.0f);
            *s.value = s.lo + t * (s.hi - s.lo);
        } else {
            activeSlider_ = -1;
        }
        return true;
    }

    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        for (const Button& b : layoutButtons()) {
            if (CheckCollisionPointRec(mouse, b.rect)) {
                perform(b.action, b.param);
                return true;
            }
        }
        std::vector<Slider> sliders = layoutSliders();
        for (std::size_t i = 0; i < sliders.size(); ++i) {
            Rectangle hit = sliders[i].rect;
            hit.y -= 8.0f;
            hit.height += 16.0f;
            if (CheckCollisionPointRec(mouse, hit)) {
                checkpoint();
                activeSlider_ = static_cast<int>(i);
                const float t = std::clamp((mouse.x - sliders[i].rect.x) / sliders[i].rect.width, 0.0f, 1.0f);
                *sliders[i].value = sliders[i].lo + t * (sliders[i].hi - sliders[i].lo);
                return true;
            }
        }
    }
    return over;
}

void Sandbox::perform(Action action, int param)
{
    switch (action) {
    case Action::TogglePlay:
        if (mode_ == Mode::Build)
            enterPlay();
        else
            enterBuild();
        break;
    case Action::PickTool:
        tool_ = static_cast<Tool>(param);
        pending_ = { };
        if (tool_ != Tool::Hand && tool_ != Tool::Spring && tool_ != Tool::Pulley)
            clearSelection();
        audio_.play(Sfx::Click, 1.0f, 0.5f);
        break;
    case Action::PickMaterial: {
        material_ = static_cast<MaterialType>(param);
        audio_.play(impactSound(material_), 1.1f, 0.4f);
        phys::Body* b = selectedBody();
        if (b && !b->permanent && b->material != material_) { // "paint" the selected thing
            checkpoint();
            b->setMaterial(material_);
            effects_.sparkle(b->position, render::palette(material_).fill);
        }
        break;
    }
    case Action::Undo:
        undo();
        break;
    case Action::Redo:
        redo();
        break;
    case Action::Grid:
        gridSnap_ = !gridSnap_;
        audio_.play(Sfx::Click, gridSnap_ ? 1.2f : 0.9f, 0.5f);
        break;
    case Action::Clear: {
        if (mode_ != Mode::Build)
            break;
        std::vector<phys::Body*> doomed;
        for (const auto& b : world_.bodies()) {
            if (!b->permanent)
                doomed.push_back(b.get());
        }
        if (doomed.empty()) {
            audio_.play(Sfx::Bonk, 1.0f, 0.5f);
            break;
        }
        checkpoint();
        for (phys::Body* b : doomed) {
            effects_.poof(b->position, b->shape.boundingRadius(), render::palette(b->material).fill);
            world_.destroyBody(b);
        }
        clearSelection();
        pending_ = { };
        audio_.play(Sfx::Poof, 0.8f, 1.0f);
        break;
    }
    case Action::SlowMo:
        slowMo_ = !slowMo_;
        audio_.play(Sfx::Click, slowMo_ ? 0.7f : 1.2f, 0.6f);
        break;
    case Action::Bigger:
        resizeSelected(1.25f);
        break;
    case Action::Smaller:
        resizeSelected(0.8f);
        break;
    case Action::Rotate:
        if (selectedBody())
            rotateSelected(15.0f * kDeg);
        else if (isShapeTool(tool_))
            placeAngle_ += 15.0f * kDeg;
        break;
    case Action::ToggleNail:
        toggleNail(selectedBody());
        break;
    case Action::Delete:
        deleteSelection();
        break;
    }
}

// ====================================================================== build mode
void Sandbox::updateBuild(Vec2 mouseWorld, bool overUi)
{
    if (selectedJointId_ && !world_.findJoint(selectedJointId_))
        selectedJointId_ = 0;
    if (selectedBodyId_ && !world_.findBody(selectedBodyId_))
        selectedBodyId_ = 0;

    // Ropes stay snug while building.
    for (const auto& j : world_.joints()) {
        if (j->type == phys::JointType::Pulley)
            static_cast<phys::PulleyJoint*>(j.get())->fitRope();
    }

    if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
        pending_ = { };
        if (!drag_.active)
            clearSelection();
    }

    const float wheel = GetMouseWheelMove();
    if (wheel != 0.0f && !overUi) {
        const bool shift = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
        const float delta = (wheel > 0.0f ? 15.0f : -15.0f) * kDeg;
        if (isShapeTool(tool_)) {
            placeAngle_ += delta;
        } else if (tool_ == Tool::Hand) {
            if (drag_.active) {
                if (phys::Body* b = world_.findBody(drag_.bodyId)) {
                    b->setTransform(b->position, b->angle + delta);
                    drag_.moved = true;
                }
            } else {
                phys::Body* target = pickBody(mouseWorld, false);
                if (!target)
                    target = selectedBody();
                if (target) {
                    selectedBodyId_ = target->id;
                    selectedJointId_ = 0;
                    if (shift)
                        resizeSelected(wheel > 0.0f ? 1.1f : 1.0f / 1.1f);
                    else
                        rotateSelected(delta);
                }
            }
        }
    }

    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && !overUi)
        buildPress(mouseWorld);

    if (drag_.active) {
        phys::Body* b = world_.findBody(drag_.bodyId);
        if (!b) {
            drag_ = { };
        } else if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
            Vec2 p = mouseWorld + drag_.grabOffset;
            if (gridSnap_)
                p = snap(p);
            p.x = std::clamp(p.x, 0.2f, worldWidth_ - 0.2f);
            p.y = std::clamp(p.y, kToolbarHeight / view_.ppm + 0.3f, floorTop_);
            if ((p - b->position).lengthSq() > 1e-8f) {
                b->setTransform(p, b->angle);
                drag_.moved = true;
            }
        } else {
            if (drag_.moved) {
                if (world_.overlaps(*b, b->id, kOverlapTolerance)) {
                    b->setTransform(drag_.startPos, drag_.startAngle); // no room there: snap back
                    audio_.play(Sfx::Bonk, 1.0f, 0.7f);
                } else {
                    pushUndo(std::move(drag_.before));
                    audio_.play(Sfx::Pop, 0.9f, 0.6f);
                    effects_.sparkle(b->position, rgba(255, 240, 150));
                }
            }
            drag_ = { };
        }
    }

    if (wheelDrag_.active) {
        auto* pj = dynamic_cast<phys::PulleyJoint*>(world_.findJoint(wheelDrag_.jointId));
        if (!pj) {
            wheelDrag_ = { };
        } else if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
            Vec2 p = gridSnap_ ? snap(mouseWorld) : mouseWorld;
            p.y = std::max(p.y, kToolbarHeight / view_.ppm + 0.8f);
            Vec2& g = wheelDrag_.sideA ? pj->groundA : pj->groundB;
            if ((g - p).lengthSq() > 1e-8f) {
                g = p;
                wheelDrag_.moved = true;
            }
        } else {
            if (wheelDrag_.moved) {
                pushUndo(std::move(wheelDrag_.before));
                audio_.play(Sfx::Click, 1.1f, 0.5f);
            }
            wheelDrag_ = { };
        }
    }
}

void Sandbox::buildPress(Vec2 mw)
{
    switch (tool_) {
    case Tool::Hand: {
        for (const auto& j : world_.joints()) { // grab a pulley wheel?
            if (j->type != phys::JointType::Pulley)
                continue;
            const auto* p = static_cast<const phys::PulleyJoint*>(j.get());
            const float reach = phys::PulleyJoint::kWheelRadius + 0.2f;
            const bool onA = phys::distance(mw, p->groundA) < reach;
            const bool onB = phys::distance(mw, p->groundB) < reach;
            if (onA || onB) {
                wheelDrag_.active = true;
                wheelDrag_.moved = false;
                wheelDrag_.jointId = j->id;
                wheelDrag_.sideA = onA;
                wheelDrag_.before = capture(world_);
                selectedJointId_ = j->id;
                selectedBodyId_ = 0;
                audio_.play(Sfx::Click, 1.0f, 0.5f);
                return;
            }
        }
        if (phys::Body* b = pickBody(mw, false)) {
            selectedBodyId_ = b->id;
            selectedJointId_ = 0;
            drag_.active = true;
            drag_.moved = false;
            drag_.bodyId = b->id;
            drag_.grabOffset = b->position - mw;
            drag_.startPos = b->position;
            drag_.startAngle = b->angle;
            drag_.before = capture(world_);
            audio_.play(Sfx::Click, 1.0f, 0.5f);
            return;
        }
        if (phys::Joint* j = jointAt(mw)) {
            selectedJointId_ = j->id;
            selectedBodyId_ = 0;
            audio_.play(Sfx::Click, 1.0f, 0.5f);
            return;
        }
        clearSelection();
        return;
    }
    case Tool::Box:
    case Tool::Ball:
    case Tool::Triangle:
    case Tool::Hexagon:
    case Tool::Plank:
        placeShape(mw);
        return;
    case Tool::Spring:
        connectSpring(mw);
        return;
    case Tool::Pulley:
        connectPulley(mw);
        return;
    case Tool::Nail:
        toggleNail(pickBody(mw, false));
        return;
    case Tool::Eraser:
        if (phys::Body* b = pickBody(mw, false)) {
            eraseBody(b);
        } else if (phys::Joint* j = jointAt(mw)) {
            checkpoint();
            effects_.poof(jointCenter(*j), 0.5f, rgba(200, 200, 200));
            world_.destroyJoint(j);
            audio_.play(Sfx::Poof, 1.2f, 0.8f);
        }
        return;
    case Tool::Count:
        return;
    }
}

void Sandbox::placeShape(Vec2 mw)
{
    const Vec2 p = gridSnap_ ? snap(mw) : mw;
    const phys::Body probe(0xFFFFFFFFu, shapeForTool(tool_), material_, p, placeAngle_, false);
    if (world_.overlaps(probe, probe.id, kOverlapTolerance)) {
        audio_.play(Sfx::Bonk, 1.0f, 0.7f);
        return;
    }
    checkpoint();
    world_.createBody(probe.shape, material_, p, placeAngle_);
    audio_.play(Sfx::Pop, randomRange(0.9f, 1.2f), 0.7f);
    effects_.sparkle(p, render::palette(material_).fill);
}

void Sandbox::connectSpring(Vec2 mw)
{
    phys::Body* b = pickBody(mw, true); // floor counts as "the world"
    if (b && b->permanent)
        b = nullptr;
    const Vec2 anchor = anchorFor(b, mw);

    if (!pending_.active) {
        pending_.active = true;
        pending_.bodyId = b ? b->id : 0u;
        pending_.local = b ? b->localPoint(anchor) : anchor;
        audio_.play(Sfx::Click, 1.3f, 0.6f);
        return;
    }
    phys::Body* a = pending_.bodyId ? world_.findBody(pending_.bodyId) : nullptr;
    if (pending_.bodyId && !a) {
        pending_ = { };
        return;
    }
    const bool aFixed = !a || a->isStatic;
    const bool bFixed = !b || b->isStatic;
    if ((a && a == b) || (aFixed && bFixed)) { // needs at least one thing that can move
        audio_.play(Sfx::Bonk, 1.0f, 0.7f);
        pending_ = { };
        return;
    }
    const Vec2 wa = a ? a->worldPoint(pending_.local) : pending_.local;
    const float rest = std::max(0.3f, phys::distance(wa, anchor));
    checkpoint();
    phys::SpringJoint* s = world_.createSpring(a, pending_.local, b, b ? b->localPoint(anchor) : anchor, rest, 1.5f, 0.2f);
    pending_ = { };
    selectedJointId_ = s->id; // show the tuning sliders right away
    selectedBodyId_ = 0;
    audio_.play(Sfx::Boing, 1.4f, 0.6f);
    effects_.sparkle(wa, rgba(120, 230, 120));
    effects_.sparkle(anchor, rgba(120, 230, 120));
}

void Sandbox::connectPulley(Vec2 mw)
{
    phys::Body* b = pickBody(mw, false);
    if (!b || b->isStatic) {
        audio_.play(Sfx::Bonk, 1.0f, 0.7f);
        return;
    }
    const Vec2 anchor = anchorFor(b, mw);
    if (!pending_.active) {
        pending_.active = true;
        pending_.bodyId = b->id;
        pending_.local = b->localPoint(anchor);
        audio_.play(Sfx::Click, 1.3f, 0.6f);
        return;
    }
    phys::Body* a = world_.findBody(pending_.bodyId);
    if (!a || a == b) {
        audio_.play(Sfx::Bonk, 1.0f, 0.7f);
        pending_ = { };
        return;
    }
    const Vec2 pA = a->worldPoint(pending_.local);
    const Vec2 pB = anchor;
    const float top = std::max(kToolbarHeight / view_.ppm + 0.8f, std::min(pA.y, pB.y) - 3.0f);
    float xA = pA.x;
    float xB = pB.x;
    if (std::abs(xA - xB) < 1.5f) { // keep wheels apart so the rope reads clearly
        const float mid = (xA + xB) * 0.5f;
        const float s = xA <= xB ? 1.0f : -1.0f;
        xA = mid - 0.75f * s;
        xB = mid + 0.75f * s;
    }
    checkpoint();
    phys::PulleyJoint* pj = world_.createPulley(a, pending_.local, b, b->localPoint(anchor), { xA, top }, { xB, top });
    pending_ = { };
    selectedJointId_ = pj->id;
    selectedBodyId_ = 0;
    audio_.play(Sfx::Pop, 0.8f, 0.7f);
    effects_.sparkle({ xA, top }, rgba(255, 230, 150));
    effects_.sparkle({ xB, top }, rgba(255, 230, 150));
}

void Sandbox::resizeSelected(float factor)
{
    phys::Body* b = selectedBody();
    if (!b || b->permanent)
        return;
    const float newRadius = b->shape.boundingRadius() * factor;
    if (newRadius < 0.2f || newRadius > 3.0f) {
        audio_.play(Sfx::Bonk, 1.0f, 0.6f);
        return;
    }
    Blueprint before = capture(world_);
    const phys::Shape oldShape = b->shape;
    const Vec2 oldPos = b->position;
    b->setShape(oldShape.scaled(factor));
    if (!liftToFree(world_, b)) {
        b->setShape(oldShape);
        b->setTransform(oldPos, b->angle);
        audio_.play(Sfx::Bonk, 1.0f, 0.6f);
        return;
    }
    pushUndo(std::move(before));
    audio_.play(Sfx::Pop, factor > 1.0f ? 0.8f : 1.4f, 0.6f);
}

void Sandbox::rotateSelected(float radians)
{
    phys::Body* b = selectedBody();
    if (!b || b->permanent)
        return;
    Blueprint before = capture(world_);
    const float oldAngle = b->angle;
    const Vec2 oldPos = b->position;
    float a = oldAngle + radians;
    if (gridSnap_)
        a = std::round(a / (15.0f * kDeg)) * (15.0f * kDeg);
    b->setTransform(b->position, a);
    if (!liftToFree(world_, b)) {
        b->setTransform(oldPos, oldAngle);
        audio_.play(Sfx::Bonk, 1.0f, 0.6f);
        return;
    }
    pushUndo(std::move(before));
    audio_.play(Sfx::Click, 1.2f, 0.4f);
}

void Sandbox::toggleNail(phys::Body* b)
{
    if (!b || b->permanent) {
        audio_.play(Sfx::Bonk, 1.0f, 0.6f);
        return;
    }
    checkpoint();
    b->setStatic(!b->isStatic);
    audio_.play(Sfx::Knock, b->isStatic ? 1.4f : 1.0f, 0.8f);
    effects_.sparkle(b->position, rgba(255, 255, 255));
}

void Sandbox::eraseBody(phys::Body* b)
{
    if (!b || b->permanent)
        return;
    checkpoint();
    effects_.poof(b->position, b->shape.boundingRadius(), render::palette(b->material).fill);
    if (b->id == selectedBodyId_)
        selectedBodyId_ = 0;
    world_.destroyBody(b);
    audio_.play(Sfx::Poof, 1.0f, 0.9f);
}

void Sandbox::deleteSelection()
{
    if (mode_ != Mode::Build)
        return;
    if (phys::Body* b = selectedBody()) {
        eraseBody(b);
    } else if (phys::Joint* j = selectedJoint()) {
        checkpoint();
        effects_.poof(jointCenter(*j), 0.5f, rgba(200, 200, 200));
        world_.destroyJoint(j);
        selectedJointId_ = 0;
        audio_.play(Sfx::Poof, 1.2f, 0.8f);
    }
}

// ====================================================================== play mode
void Sandbox::updatePlay(float dt, Vec2 mw, bool overUi)
{
    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && !overUi && !mouseJoint_) {
        phys::Body* b = world_.bodyAt(mw);
        if (b && !b->isStatic) {
            // Heavier things are harder to lift: the beam strains and turns pink.
            const float maxForce = b->mass * 9.81f * 1.2f + 150.0f;
            mouseJoint_ = world_.createMouseJoint(b, mw, maxForce);
            grabbedId_ = b->id;
            audio_.play(Sfx::Zap, std::clamp(1.3f - b->mass * 0.03f, 0.7f, 1.3f), 0.6f);
            effects_.sparkle(mw, rgba(120, 230, 255));
        }
    }
    if (mouseJoint_) {
        if (IsMouseButtonDown(MOUSE_BUTTON_LEFT))
            mouseJoint_->target = mw;
        else
            releaseGrab();
    }

    accumulator_ += dt * (slowMo_ ? 0.3f : 1.0f);
    int steps = 0;
    while (accumulator_ >= kFixedStep && steps < kMaxStepsPerFrame) {
        world_.step(kFixedStep);
        accumulator_ -= kFixedStep;
        ++steps;
    }
    if (steps == kMaxStepsPerFrame)
        accumulator_ = 0.0f;

    processPhysicsEvents();

    std::vector<phys::Body*> lost; // flung into the void
    for (const auto& b : world_.bodies()) {
        if (!b->permanent && (b->position.y > floorTop_ + 20.0f || b->position.x < -30.0f || b->position.x > worldWidth_ + 30.0f)) {
            lost.push_back(b.get());
        }
    }
    for (phys::Body* b : lost) {
        if (b->id == grabbedId_)
            releaseGrab();
        world_.destroyBody(b);
    }
}

void Sandbox::releaseGrab()
{
    if (!mouseJoint_)
        return;
    if (const phys::Body* b = world_.findBody(grabbedId_)) {
        const float speed = b->velocity.length();
        if (speed > 7.0f)
            audio_.play(Sfx::Whoosh, std::clamp(0.7f + speed * 0.02f, 0.7f, 1.6f), std::min(1.0f, speed / 25.0f));
    }
    world_.destroyJoint(mouseJoint_);
    mouseJoint_ = nullptr;
    grabbedId_ = 0;
}

void Sandbox::processPhysicsEvents()
{
    for (const phys::ImpactEvent& e : world_.impacts) {
        if (e.speed < 2.0f)
            continue;
        const bool voiceA = e.massA > 0.0f && (e.massB == 0.0f || e.massA >= e.massB);
        const std::uint32_t id = voiceA ? e.bodyA : e.bodyB;
        const MaterialType mat = voiceA ? e.materialA : e.materialB;
        const float mass = voiceA ? e.massA : e.massB;

        if (e.massA > 0.0f)
            effects_.addSquash(e.bodyA, e.normal, std::min(0.42f, e.speed * 0.02f * squishiness(e.materialA)));
        if (e.massB > 0.0f)
            effects_.addSquash(e.bodyB, e.normal, std::min(0.42f, e.speed * 0.02f * squishiness(e.materialB)));

        float& nextAllowed = soundCooldown_[id];
        if (time_ < nextAllowed)
            continue;
        nextAllowed = time_ + 0.09f;

        // faster hit => higher, louder sound
        const float strength = std::clamp((e.speed - 2.0f) / 12.0f, 0.0f, 1.0f);
        const float pitch = (0.75f + 0.75f * strength) * randomRange(0.94f, 1.06f);
        audio_.play(impactSound(mat), pitch, 0.25f + 0.75f * strength);
        if (e.speed > 4.0f)
            effects_.impact(e.point, e.normal, e.speed, mat);
        if (mass > 5.0f && e.speed > 5.0f)
            effects_.addShake(std::min(9.0f, e.speed * 0.5f));
    }
    world_.impacts.clear();

    for (const phys::SnapEvent& s : world_.snaps) {
        effects_.snap(s.a, s.b);
        audio_.play(Sfx::Snap, randomRange(0.9f, 1.1f), 1.0f);
    }
    world_.snaps.clear();
}

// ====================================================================== queries
bool Sandbox::isShapeTool(Tool t) const
{
    return t == Tool::Box || t == Tool::Ball || t == Tool::Triangle || t == Tool::Hexagon || t == Tool::Plank;
}

phys::Shape Sandbox::shapeForTool(Tool t) const
{
    switch (t) {
    case Tool::Ball:
        return phys::Shape::circle(0.5f);
    case Tool::Triangle:
        return phys::Shape::regularPolygon(3, 0.7f);
    case Tool::Hexagon:
        return phys::Shape::regularPolygon(6, 0.55f);
    case Tool::Plank:
        return phys::Shape::box(1.5f, 0.15f);
    default:
        return phys::Shape::box(0.5f, 0.5f);
    }
}

Vec2 Sandbox::snap(Vec2 p) const
{
    return { std::round(p.x / kGridSize) * kGridSize, std::round(p.y / kGridSize) * kGridSize };
}

Vec2 Sandbox::anchorFor(const phys::Body* body, Vec2 p) const
{
    if (body && !body->permanent && phys::distance(p, body->position) < 0.35f)
        return body->position;
    if (!body && gridSnap_)
        return snap(p);
    return p;
}

phys::Body* Sandbox::pickBody(Vec2 p, bool allowPermanent) const
{
    phys::Body* b = world_.bodyAt(p);
    if (b && b->permanent && !allowPermanent)
        return nullptr;
    return b;
}

phys::Joint* Sandbox::jointAt(Vec2 p) const
{
    const auto& joints = world_.joints();
    for (auto it = joints.rbegin(); it != joints.rend(); ++it) {
        phys::Joint* j = it->get();
        if (j->type == phys::JointType::Spring) {
            const auto* s = static_cast<const phys::SpringJoint*>(j);
            if (pointSegmentDistance(p, s->anchorA(), s->anchorB()) < 0.25f)
                return j;
        } else if (j->type == phys::JointType::Pulley) {
            const auto* q = static_cast<const phys::PulleyJoint*>(j);
            const float reach = phys::PulleyJoint::kWheelRadius + 0.2f;
            if (phys::distance(p, q->groundA) < reach || phys::distance(p, q->groundB) < reach || pointSegmentDistance(p, q->anchorA(), q->groundA) < 0.2f || pointSegmentDistance(p, q->anchorB(), q->groundB) < 0.2f || pointSegmentDistance(p, q->groundA, q->groundB) < 0.2f) {
                return j;
            }
        }
    }
    return nullptr;
}

phys::Body* Sandbox::selectedBody() const { return selectedBodyId_ ? world_.findBody(selectedBodyId_) : nullptr; }
phys::Joint* Sandbox::selectedJoint() const { return selectedJointId_ ? world_.findJoint(selectedJointId_) : nullptr; }

void Sandbox::clearSelection()
{
    selectedBodyId_ = 0;
    selectedJointId_ = 0;
    activeSlider_ = -1;
}

// ====================================================================== UI layout
Rectangle Sandbox::panelRect() const { return { 10.0f, kToolbarHeight + 10.0f, 300.0f, 200.0f }; }

bool Sandbox::panelVisible() const
{
    return mode_ == Mode::Build && (selectedBody() != nullptr || selectedJoint() != nullptr);
}

std::vector<Sandbox::Button> Sandbox::layoutButtons() const
{
    std::vector<Button> out;
    const bool build = mode_ == Mode::Build;
    out.push_back({ { 10.0f, 8.0f, 120.0f, 68.0f }, Action::TogglePlay, 0, build ? "PLAY" : "STOP", false });

    if (!build) {
        out.push_back({ { 140.0f, 12.0f, 80.0f, 60.0f }, Action::SlowMo, 0, "Slow-mo", slowMo_ });
        return out;
    }
    float x = 140.0f;
    for (int i = 0; i < static_cast<int>(Tool::Count); ++i) {
        out.push_back({ { x, 12.0f, 56.0f, 60.0f }, Action::PickTool, i, kToolNames[i], tool_ == static_cast<Tool>(i) });
        x += 60.0f;
    }
    x += 12.0f;
    for (int m = 0; m < phys::kMaterialCount; ++m) {
        out.push_back({ { x, 12.0f, 56.0f, 60.0f }, Action::PickMaterial, m, phys::kMaterials[static_cast<std::size_t>(m)].name,
            material_ == static_cast<MaterialType>(m) });
        x += 60.0f;
    }
    x += 12.0f;
    out.push_back({ { x, 12.0f, 56.0f, 60.0f }, Action::Undo, 0, "Undo", false });
    x += 60.0f;
    out.push_back({ { x, 12.0f, 56.0f, 60.0f }, Action::Redo, 0, "Redo", false });
    x += 60.0f;
    out.push_back({ { x, 12.0f, 56.0f, 60.0f }, Action::Grid, 0, "Snap", gridSnap_ });
    x += 60.0f;
    out.push_back({ { x, 12.0f, 56.0f, 60.0f }, Action::Clear, 0, "Clear", false });

    if (panelVisible()) {
        const Rectangle p = panelRect();
        const float by = p.y + p.height - 46.0f;
        if (const phys::Body* b = selectedBody()) {
            const Action acts[5] = { Action::Bigger, Action::Smaller, Action::Rotate, Action::ToggleNail, Action::Delete };
            const char* labels[5] = { "Bigger", "Smaller", "Spin", b->isStatic ? "Un-nail" : "Nail", "Delete" };
            for (int i = 0; i < 5; ++i) {
                out.push_back({ { p.x + 12.0f + static_cast<float>(i) * 56.0f, by, 52.0f, 38.0f }, acts[i], 0, labels[i],
                    acts[i] == Action::ToggleNail && b->isStatic });
            }
        } else {
            out.push_back({ { p.x + p.width - 76.0f, by, 64.0f, 38.0f }, Action::Delete, 0, "Delete", false });
        }
    }
    return out;
}

std::vector<Sandbox::Slider> Sandbox::layoutSliders()
{
    std::vector<Slider> out;
    if (mode_ != Mode::Build)
        return out;
    phys::Joint* j = selectedJoint();
    if (!j || j->type != phys::JointType::Spring)
        return out;
    auto* s = static_cast<phys::SpringJoint*>(j);
    const Rectangle p = panelRect();
    const float x = p.x + 14.0f;
    const float w = p.width - 28.0f;
    out.push_back({ { x, p.y + 62.0f, w, 10.0f }, "Stiffness: %.1f Hz", 0.3f, 5.0f, &s->frequency });
    out.push_back({ { x, p.y + 96.0f, w, 10.0f }, "Damping (calm-down): %.2f", 0.0f, 1.5f, &s->dampingRatio });
    out.push_back({ { x, p.y + 130.0f, w, 10.0f }, "Relaxed length: %.1f m", 0.3f, 10.0f, &s->restLength });
    return out;
}

// ====================================================================== drawing
void Sandbox::draw()
{
    View v = view_;
    const Vector2 shake = effects_.shakeOffset();
    v.offset.x += shake.x;
    v.offset.y += shake.y;
    const bool build = mode_ == Mode::Build;
    const Vector2 mouse = GetMousePosition();
    const Vec2 mw = view_.toWorld(mouse);

    render::background(v, build, time_, width_, height_);

    const bool mouseInWorld = mouse.y > kToolbarHeight && !(panelVisible() && CheckCollisionPointRec(mouse, panelRect()));
    const phys::Body* hovered = nullptr;
    Color hoverColor = rgba(255, 255, 255);
    if (mouseInWorld) {
        if (build) {
            if (!isShapeTool(tool_))
                hovered = pickBody(mw, false);
            if (tool_ == Tool::Eraser)
                hoverColor = rgba(255, 70, 70);
        } else if (!mouseJoint_) {
            const phys::Body* b = world_.bodyAt(mw);
            if (b && !b->isStatic)
                hovered = b;
            hoverColor = rgba(120, 230, 255);
        }
    }
    const phys::Joint* selJoint = build ? selectedJoint() : nullptr;
    const phys::Joint* hoverJoint = (build && mouseInWorld && tool_ == Tool::Eraser && !hovered) ? jointAt(mw) : nullptr;

    for (const auto& j : world_.joints()) {
        if (j->type == phys::JointType::Pulley) {
            render::pulley(v, static_cast<const phys::PulleyJoint&>(*j), j.get() == selJoint || j.get() == hoverJoint);
        }
    }
    for (const auto& bp : world_.bodies()) {
        const phys::Body& b = *bp;
        const Squash* sq = effects_.squash(b.id);
        render::body(v, b, sq, build && b.id == selectedBodyId_, &b == hovered, hoverColor, time_);
        if (build && drag_.active && drag_.moved && b.id == drag_.bodyId && world_.overlaps(b, b.id, kOverlapTolerance)) {
            render::bodyOutline(v, b, sq, rgba(255, 60, 60), 4.0f);
        }
    }
    for (const auto& j : world_.joints()) {
        if (j->type == phys::JointType::Spring) {
            render::spring(v, static_cast<const phys::SpringJoint&>(*j), j.get() == selJoint || j.get() == hoverJoint, time_);
        }
    }
    effects_.draw(v);
    drawPreviews(v, mw);
    if (mouseJoint_)
        render::tractorBeam(v, mouseJoint_->target, mouseJoint_->anchor(), time_);
    drawUi();
}

void Sandbox::drawPreviews(const View& v, Vec2 mw)
{
    if (mode_ != Mode::Build)
        return;
    const Vector2 mouse = GetMousePosition();
    const bool inWorld = mouse.y > kToolbarHeight && !(panelVisible() && CheckCollisionPointRec(mouse, panelRect()));

    if (isShapeTool(tool_) && inWorld) {
        const Vec2 p = gridSnap_ ? snap(mw) : mw;
        const phys::Body probe(0xFFFFFFFFu, shapeForTool(tool_), material_, p, placeAngle_, false);
        render::ghost(v, probe, !world_.overlaps(probe, probe.id, kOverlapTolerance), time_);
    }

    if (pending_.active) {
        const phys::Body* a = pending_.bodyId ? world_.findBody(pending_.bodyId) : nullptr;
        const Vec2 start = a ? a->worldPoint(pending_.local) : pending_.local;
        const phys::Body* hb = pickBody(mw, false);
        const Vec2 end = anchorFor(hb, mw);
        if (tool_ == Tool::Spring) {
            render::springCoil(v, start, end, 0.0f, std::max(0.3f, phys::distance(start, end)), false, time_);
        } else {
            render::dashedLine(v.toScreen(start), v.toScreen(end), 3.0f, 10.0f, rgba(230, 180, 110), time_ * 40.0f);
        }
        const float pulse = 8.0f + 3.0f * std::sin(time_ * 8.0f);
        DrawRing(v.toScreen(start), pulse - 3.0f, pulse, 0.0f, 360.0f, 24, rgba(255, 230, 80));
    }

    if ((tool_ == Tool::Spring || tool_ == Tool::Pulley) && inWorld) {
        const phys::Body* hb = pickBody(mw, false);
        if (hb && phys::distance(mw, hb->position) < 0.35f) { // "snaps to the middle" hint
            DrawRing(v.toScreen(hb->position), 5.0f, 8.0f, 0.0f, 360.0f, 20, rgba(255, 255, 255, 220));
        }
    }
}

void Sandbox::drawUi()
{
    const Vector2 mouse = GetMousePosition();
    const bool build = mode_ == Mode::Build;
    DrawRectangle(0, 0, width_, static_cast<int>(kToolbarHeight), build ? rgba(36, 58, 104, 240) : rgba(28, 96, 64, 240));
    DrawRectangle(0, static_cast<int>(kToolbarHeight) - 3, width_, 3, rgba(0, 0, 0, 60));
    if (!build) {
        DrawText("PLAY MODE", 240, 14, 30, rgba(255, 255, 255));
        DrawText("Grab things and fling them!", 240, 50, 20, rgba(220, 255, 230));
    }
    drawPanel();
    for (const Button& b : layoutButtons())
        drawButton(b, mouse);
    drawHints();
}

void Sandbox::drawButton(const Button& b, Vector2 mouse) const
{
    const bool hover = CheckCollisionPointRec(mouse, b.rect);
    Color bg = b.active ? rgba(255, 214, 90) : rgba(238, 242, 250);
    if (b.action == Action::TogglePlay)
        bg = mode_ == Mode::Build ? rgba(76, 196, 96) : rgba(226, 86, 74);
    if (b.action == Action::Delete)
        bg = rgba(255, 200, 200);
    if (hover)
        bg = shade(bg, 1.08f);

    const Rectangle border { b.rect.x - 2.0f, b.rect.y - 2.0f, b.rect.width + 4.0f, b.rect.height + 4.0f };
    DrawRectangleRounded(border, 0.25f, 8, b.active ? rgba(255, 255, 255) : rgba(20, 30, 50, 180));
    Rectangle face = b.rect;
    if (hover && IsMouseButtonDown(MOUSE_BUTTON_LEFT))
        face.y += 2.0f;
    DrawRectangleRounded(face, 0.25f, 8, bg);

    if (b.action == Action::TogglePlay) {
        const float cx = face.x + 30.0f;
        const float cy = face.y + face.height * 0.5f;
        if (mode_ == Mode::Build)
            DrawTriangle({ cx - 10.0f, cy - 16.0f }, { cx - 10.0f, cy + 16.0f }, { cx + 16.0f, cy }, rgba(255, 255, 255));
        else
            DrawRectangleRec({ cx - 13.0f, cy - 13.0f, 26.0f, 26.0f }, rgba(255, 255, 255));
        DrawText(b.label, static_cast<int>(face.x + 52.0f), static_cast<int>(cy - 12.0f), 26, rgba(255, 255, 255));
        return;
    }
    drawIcon(b, { face.x + 4.0f, face.y + 3.0f, face.width - 8.0f, face.height - 19.0f });
    const int tw = MeasureText(b.label, 10);
    DrawText(b.label, static_cast<int>(face.x + (face.width - static_cast<float>(tw)) * 0.5f),
        static_cast<int>(face.y + face.height - 14.0f), 10, rgba(30, 40, 60));
}

void Sandbox::drawIcon(const Button& b, Rectangle r) const
{
    const Vector2 c { r.x + r.width * 0.5f, r.y + r.height * 0.5f };
    const float s = std::min(r.width, r.height) * 0.5f;
    const Color dark = rgba(40, 50, 72);
    const render::Palette pal = render::palette(material_);

    switch (b.action) {
    case Action::PickTool:
        switch (static_cast<Tool>(b.param)) {
        case Tool::Hand:
            DrawTriangle({ c.x - s * 0.5f, c.y - s * 0.9f }, { c.x - s * 0.5f, c.y + s * 0.6f }, { c.x + s * 0.55f, c.y + s * 0.25f }, dark);
            DrawLineEx({ c.x - s * 0.05f, c.y + s * 0.2f }, { c.x + s * 0.3f, c.y + s * 0.9f }, 4.0f, dark);
            break;
        case Tool::Box:
            DrawRectangleRec({ c.x - s * 0.7f, c.y - s * 0.7f, s * 1.4f, s * 1.4f }, pal.fill);
            DrawRectangleLinesEx({ c.x - s * 0.7f, c.y - s * 0.7f, s * 1.4f, s * 1.4f }, 2.0f, pal.outline);
            break;
        case Tool::Ball:
            DrawCircleV(c, s * 0.75f, pal.fill);
            DrawRing(c, s * 0.75f - 2.0f, s * 0.75f, 0.0f, 360.0f, 32, pal.outline);
            break;
        case Tool::Triangle: {
            const Vector2 p1 { c.x, c.y - s * 0.85f }, p2 { c.x - s * 0.8f, c.y + s * 0.6f }, p3 { c.x + s * 0.8f, c.y + s * 0.6f };
            DrawTriangle(p1, p2, p3, pal.fill);
            DrawTriangleLines(p1, p2, p3, pal.outline);
            break;
        }
        case Tool::Hexagon:
            DrawPoly(c, 6, s * 0.8f, 0.0f, pal.fill);
            DrawPolyLinesEx(c, 6, s * 0.8f, 0.0f, 2.0f, pal.outline);
            break;
        case Tool::Plank:
            DrawRectangleRec({ c.x - s * 1.1f, c.y - s * 0.2f, s * 2.2f, s * 0.4f }, pal.fill);
            DrawRectangleLinesEx({ c.x - s * 1.1f, c.y - s * 0.2f, s * 2.2f, s * 0.4f }, 2.0f, pal.outline);
            break;
        case Tool::Spring: {
            std::vector<Vector2> pts;
            pts.push_back({ c.x - s, c.y });
            for (int i = 0; i < 8; ++i) {
                pts.push_back({ c.x - s * 0.8f + s * 1.6f * (static_cast<float>(i) + 0.5f) / 8.0f, c.y + (i % 2 ? -1.0f : 1.0f) * s * 0.4f });
            }
            pts.push_back({ c.x + s, c.y });
            render::polyline(pts, 2.5f, rgba(60, 170, 80), false, true);
            break;
        }
        case Tool::Pulley:
            DrawLineEx({ c.x - s * 0.45f, c.y - s * 0.3f }, { c.x - s * 0.45f, c.y + s * 0.6f }, 2.0f, rgba(140, 100, 60));
            DrawLineEx({ c.x + s * 0.45f, c.y - s * 0.3f }, { c.x + s * 0.45f, c.y + s * 0.3f }, 2.0f, rgba(140, 100, 60));
            DrawCircleV({ c.x, c.y - s * 0.3f }, s * 0.45f, rgba(150, 155, 170));
            DrawCircleV({ c.x, c.y - s * 0.3f }, s * 0.12f, dark);
            DrawRectangleRec({ c.x - s * 0.65f, c.y + s * 0.55f, s * 0.4f, s * 0.4f }, rgba(105, 110, 122));
            DrawRectangleRec({ c.x + s * 0.25f, c.y + s * 0.25f, s * 0.4f, s * 0.4f }, rgba(205, 150, 90));
            break;
        case Tool::Nail:
            DrawRectangleRec({ c.x - s * 0.5f, c.y - s * 0.8f, s, s * 0.25f }, rgba(120, 125, 140));
            DrawTriangle({ c.x - s * 0.15f, c.y - s * 0.55f }, { c.x + s * 0.15f, c.y - s * 0.55f }, { c.x, c.y + s * 0.9f }, rgba(150, 155, 170));
            break;
        case Tool::Eraser:
            DrawRectanglePro({ c.x, c.y, s * 1.6f, s * 0.8f }, { s * 0.8f, s * 0.4f }, -30.0f, rgba(255, 140, 170));
            DrawRectanglePro({ c.x - s * 0.35f, c.y + s * 0.2f, s * 0.6f, s * 0.8f }, { s * 0.3f, s * 0.4f }, -30.0f, rgba(90, 120, 200));
            break;
        case Tool::Count:
            break;
        }
        break;
    case Action::PickMaterial: {
        const render::Palette p = render::palette(static_cast<MaterialType>(b.param));
        DrawCircleV(c, s * 0.8f, p.outline);
        DrawCircleV(c, s * 0.8f - 2.5f, p.fill);
        DrawCircleV({ c.x - s * 0.25f, c.y - s * 0.25f }, s * 0.18f, rgba(255, 255, 255, 150));
        break;
    }
    case Action::Undo:
        drawArcArrow({ c.x, c.y + s * 0.35f }, s * 0.7f, true, dark);
        break;
    case Action::Redo:
        drawArcArrow({ c.x, c.y + s * 0.35f }, s * 0.7f, false, dark);
        break;
    case Action::Rotate:
        drawArcArrow({ c.x, c.y + s * 0.35f }, s * 0.6f, false, dark);
        break;
    case Action::Grid:
        for (int i = -1; i <= 1; ++i) {
            const float o = static_cast<float>(i) * s * 0.5f;
            DrawLineEx({ c.x + o, c.y - s * 0.8f }, { c.x + o, c.y + s * 0.8f }, 2.0f, dark);
            DrawLineEx({ c.x - s * 0.8f, c.y + o }, { c.x + s * 0.8f, c.y + o }, 2.0f, dark);
        }
        break;
    case Action::Clear:
        DrawRectangleRec({ c.x - s * 0.5f, c.y - s * 0.45f, s, s * 1.3f }, rgba(120, 130, 150));
        DrawRectangleRec({ c.x - s * 0.7f, c.y - s * 0.75f, s * 1.4f, s * 0.2f }, dark);
        break;
    case Action::SlowMo:
        DrawCircleV({ c.x + s * 0.15f, c.y }, s * 0.6f, rgba(200, 140, 80));
        DrawRing({ c.x + s * 0.15f, c.y }, s * 0.2f, s * 0.3f, 0.0f, 360.0f, 16, rgba(140, 90, 40));
        DrawRectangleRec({ c.x - s * 1.0f, c.y + s * 0.4f, s * 1.8f, s * 0.25f }, rgba(120, 200, 110));
        break;
    case Action::Bigger:
        DrawRectangleRec({ c.x - s * 0.7f, c.y - s * 0.15f, s * 1.4f, s * 0.3f }, dark);
        DrawRectangleRec({ c.x - s * 0.15f, c.y - s * 0.7f, s * 0.3f, s * 1.4f }, dark);
        break;
    case Action::Smaller:
        DrawRectangleRec({ c.x - s * 0.7f, c.y - s * 0.15f, s * 1.4f, s * 0.3f }, dark);
        break;
    case Action::ToggleNail:
        DrawRectangleRec({ c.x - s * 0.5f, c.y - s * 0.8f, s, s * 0.25f }, dark);
        DrawTriangle({ c.x - s * 0.15f, c.y - s * 0.55f }, { c.x + s * 0.15f, c.y - s * 0.55f }, { c.x, c.y + s * 0.9f }, dark);
        break;
    case Action::Delete:
        DrawLineEx({ c.x - s * 0.6f, c.y - s * 0.6f }, { c.x + s * 0.6f, c.y + s * 0.6f }, 4.0f, rgba(200, 40, 40));
        DrawLineEx({ c.x - s * 0.6f, c.y + s * 0.6f }, { c.x + s * 0.6f, c.y - s * 0.6f }, 4.0f, rgba(200, 40, 40));
        break;
    case Action::TogglePlay:
        break;
    }
}

void Sandbox::drawPanel()
{
    if (!panelVisible())
        return;
    const Rectangle p = panelRect();
    DrawRectangleRounded({ p.x - 3.0f, p.y - 3.0f, p.width + 6.0f, p.height + 6.0f }, 0.12f, 8, rgba(30, 40, 70, 200));
    DrawRectangleRounded(p, 0.12f, 8, rgba(250, 250, 255, 245));
    const int x = static_cast<int>(p.x + 14.0f);
    int y = static_cast<int>(p.y + 12.0f);
    const Color ink = rgba(35, 45, 70);

    if (const phys::Body* b = selectedBody()) {
        const phys::MaterialInfo& info = phys::materialInfo(b->material);
        DrawText(TextFormat("%s %s", info.name, render::shapeName(b->shape)), x, y, 22, ink);
        y += 32;
        if (b->isStatic) {
            DrawText("Nailed down: it won't move!", x, y, 16, rgba(150, 60, 40));
        } else {
            DrawText(TextFormat("Weight: %.1f kg", b->mass), x, y, 16, ink);
            const float t = std::clamp(std::log10(1.0f + b->mass) / std::log10(60.0f), 0.0f, 1.0f);
            DrawRectangleRounded({ p.x + 150.0f, static_cast<float>(y) + 2.0f, 130.0f, 12.0f }, 0.5f, 6, rgba(220, 225, 235));
            DrawRectangleRounded({ p.x + 150.0f, static_cast<float>(y) + 2.0f, 130.0f * t + 4.0f, 12.0f }, 0.5f, 6,
                mix(rgba(120, 200, 120), rgba(220, 80, 60), t));
        }
        y += 26;
        const char* grip = info.friction < 0.1f ? "slippery!" : (info.friction > 0.8f ? "grippy" : "normal");
        DrawText(TextFormat("Bounce: %d%%   Grip: %s", static_cast<int>(info.restitution * 100.0f + 0.5f), grip), x, y, 16, ink);
        y += 26;
        DrawText("Tip: pick a material above to paint it!", x, y, 12, rgba(110, 120, 140));
    } else if (phys::Joint* j = selectedJoint()) {
        if (j->type == phys::JointType::Spring) {
            const auto* s = static_cast<const phys::SpringJoint*>(j);
            DrawText("Spring", x, y, 22, ink);
            const int pct = static_cast<int>(s->strain() * 100.0f);
            DrawText(TextFormat("tension %d%%", pct), x + 100, y + 5, 16, pct > 70 ? rgba(200, 50, 40) : rgba(60, 140, 70));
            for (const Slider& sl : layoutSliders()) {
                DrawText(TextFormat(sl.format, *sl.value), static_cast<int>(sl.rect.x), static_cast<int>(sl.rect.y - 17.0f), 14, ink);
                const float t = std::clamp((*sl.value - sl.lo) / (sl.hi - sl.lo), 0.0f, 1.0f);
                DrawRectangleRounded(sl.rect, 0.5f, 6, rgba(215, 220, 232));
                DrawRectangleRounded({ sl.rect.x, sl.rect.y, sl.rect.width * t + 2.0f, sl.rect.height }, 0.5f, 6, rgba(90, 170, 240));
                const Vector2 knob { sl.rect.x + sl.rect.width * t, sl.rect.y + sl.rect.height * 0.5f };
                DrawCircleV(knob, 9.0f, rgba(40, 90, 160));
                DrawCircleV(knob, 6.0f, rgba(255, 255, 255));
            }
        } else if (j->type == phys::JointType::Pulley) {
            const auto* pj = static_cast<const phys::PulleyJoint*>(j);
            DrawText("Pulley", x, y, 22, ink);
            y += 34;
            DrawText(TextFormat("Left rope:  %.1f m", pj->lengthA()), x, y, 16, ink);
            y += 24;
            DrawText(TextFormat("Right rope: %.1f m", pj->lengthB()), x, y, 16, ink);
            y += 28;
            DrawText("The heavier side goes down!", x, y, 14, rgba(60, 120, 70));
            y += 20;
            DrawText("Drag a wheel to move it.", x, y, 12, rgba(110, 120, 140));
        }
    }
}

void Sandbox::drawHints() const
{
    const char* hint = "";
    const char* matName = phys::materialInfo(material_).name;
    if (mode_ == Mode::Play) {
        hint = mouseJoint_ ? "Wheee! Let go to FLING it!" : "Grab anything with the mouse. Press SPACE or STOP to go back to building.";
    } else {
        switch (tool_) {
        case Tool::Hand:
            hint = "Drag things to move them. Mouse wheel = spin, Shift + wheel = resize.";
            break;
        case Tool::Box:
        case Tool::Ball:
        case Tool::Triangle:
        case Tool::Hexagon:
        case Tool::Plank:
            hint = TextFormat("Click to drop a %s %s. Mouse wheel spins it. Pick a material up top!", matName,
                kToolNames[static_cast<int>(tool_)]);
            break;
        case Tool::Spring:
            hint = pending_.active ? "Now click the other end (a thing, or empty space to hang it)."
                                   : "Click a thing (or empty space) to start a spring.";
            break;
        case Tool::Pulley:
            hint = pending_.active ? "Now click something to hang on the other side of the rope."
                                   : "Click a thing to tie it to a pulley rope.";
            break;
        case Tool::Nail:
            hint = "Click a thing to nail it in place. Click again to pull the nail out.";
            break;
        case Tool::Eraser:
            hint = "Click a thing, spring or rope to make it go POOF!";
            break;
        case Tool::Count:
            break;
        }
    }
    constexpr int fs = 20;
    const int w = MeasureText(hint, fs);
    const int x = 14;
    const int y = height_ - 38;
    DrawRectangleRounded({ static_cast<float>(x - 8), static_cast<float>(y - 6), static_cast<float>(w + 16), 32.0f }, 0.4f, 8, rgba(0, 0, 0, 120));
    DrawText(hint, x, y, fs, rgba(255, 255, 255));

    const bool on = mode_ == Mode::Play;
    const char* g = on ? "GRAVITY ON" : "GRAVITY OFF";
    const int gw = MeasureText(g, 22);
    const float bx = static_cast<float>(width_ - gw - 70);
    const float by = static_cast<float>(height_ - 42);
    DrawRectangleRounded({ bx - 12.0f, by - 8.0f, static_cast<float>(gw) + 70.0f, 38.0f }, 0.4f, 8, on ? rgba(40, 150, 80, 220) : rgba(90, 90, 110, 220));
    DrawText(g, static_cast<int>(bx + 28.0f), static_cast<int>(by), 22, rgba(255, 255, 255));
    const float ix = bx + 8.0f;
    const float iy = by + 11.0f;
    if (on) {
        const float bob = 3.0f * std::sin(time_ * 6.0f);
        DrawLineEx({ ix, iy - 9.0f + bob }, { ix, iy + 4.0f + bob }, 4.0f, rgba(255, 255, 255));
        DrawTriangle({ ix - 7.0f, iy + 2.0f + bob }, { ix + 7.0f, iy + 2.0f + bob }, { ix, iy + 11.0f + bob }, rgba(255, 255, 255));
    } else {
        DrawRectangleRec({ ix - 7.0f, iy - 9.0f, 5.0f, 18.0f }, rgba(255, 255, 255));
        DrawRectangleRec({ ix + 2.0f, iy - 9.0f, 5.0f, 18.0f }, rgba(255, 255, 255));
    }
}
