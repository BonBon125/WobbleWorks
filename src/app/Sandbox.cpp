#include "app/Sandbox.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace sb {
namespace {

    constexpr float kGrid = 0.25f;
    constexpr float kRailY = 15.5f;
    constexpr float kWorldWidth = 32.5f;
    constexpr int kMaxUndo = 100;

    ShapeKind kindForTool(Tool t)
    {
        switch (t) {
        case Tool::Plank:
            return ShapeKind::Plank;
        case Tool::Ball:
            return ShapeKind::Ball;
        case Tool::Triangle:
            return ShapeKind::Triangle;
        case Tool::Hexagon:
            return ShapeKind::Hexagon;
        default:
            return ShapeKind::Box;
        }
    }

    bool isShapeTool(Tool t)
    {
        return t == Tool::Box || t == Tool::Plank || t == Tool::Ball || t == Tool::Triangle || t == Tool::Hexagon;
    }

    void finalize(Body& b)
    {
        b.computeMass();
        b.updateRot();
        b.updateAABB();
    }

    Body makeBody(ShapeKind kind, MaterialType mat, bool fixed, float size, Vec2 pos, float angle)
    {
        Body b;
        b.type = fixed ? BodyType::Static : BodyType::Dynamic;
        b.setShape(kind, size);
        b.material = mat;
        b.position = pos;
        b.angle = angle;
        finalize(b);
        return b;
    }

    Vec2 pointOnPath(const std::vector<Vec2>& path, float s)
    {
        for (size_t i = 0; i + 1 < path.size(); ++i) {
            float seg = distance(path[i], path[i + 1]);
            if (s <= seg)
                return seg > 1e-6f ? path[i] + (path[i + 1] - path[i]) * (s / seg) : path[i];
            s -= seg;
        }
        return path.back();
    }

} // namespace

// ============================================================ setup

Sandbox::Sandbox(Renderer& r, Audio& a)
    : renderer(r)
    , audio(a)
{
    toolbar.layout(static_cast<float>(renderer.width()));
    applyCamera();
    resetScene();
    loadStarterScene();
    showMessage("WELCOME! BUILD STUFF, THEN PRESS PLAY", 3.f);
}

void Sandbox::applyCamera()
{
    float ppm = renderer.width() / kWorldWidth;
    renderer.setCamera({ 0.f, (renderer.height() * 0.5f - 30.f) / ppm }, ppm);
    mouseWorld = renderer.toWorld(mousePx);
}

void Sandbox::resetScene()
{
    world = World { };
    world.gravityEnabled = (mode == Mode::Play);

    Body floor;
    floor.type = BodyType::Static;
    floor.style = BodyStyle::Floor;
    floor.shape = Shape::box(24.f, 1.f);
    floor.position = { 0.f, -1.f };
    world.addBody(floor);

    for (float sx : { -1.f, 1.f }) {
        Body wall;
        wall.type = BodyType::Static;
        wall.style = BodyStyle::Wall;
        wall.shape = Shape::box(0.5f, 30.f);
        wall.position = { sx * (kWorldWidth * 0.5f), 29.f };
        world.addBody(wall);
    }
}

int Sandbox::spawn(ShapeKind k, MaterialType m, bool fixed, float size, Vec2 pos, float angle)
{
    return world.addBody(makeBody(k, m, fixed, size, pos, angle));
}

int Sandbox::createNail(Vec2 p)
{
    Body n;
    n.type = BodyType::Static;
    n.style = BodyStyle::Nail;
    n.setShape(ShapeKind::Nail, 0.2f);
    n.collidable = false;
    n.position = p;
    return world.addBody(n);
}

void Sandbox::loadStarterScene()
{
    spawn(ShapeKind::Box, MaterialType::Wood, false, 1.f, { -9.f, 0.5f });
    spawn(ShapeKind::Box, MaterialType::Wood, false, 1.f, { -9.f, 1.5f });
    spawn(ShapeKind::Ball, MaterialType::Rubber, false, 0.8f, { -5.f, 0.4f });
    spawn(ShapeKind::Box, MaterialType::Ice, false, 1.f, { -1.f, 0.5f });
    spawn(ShapeKind::Hexagon, MaterialType::Lead, false, 0.9f, { 3.f, 0.5f });
    spawn(ShapeKind::Plank, MaterialType::Ice, true, 1.2f, { 10.f, 3.f }, -0.45f);
    spawn(ShapeKind::Ball, MaterialType::Wood, false, 0.7f, { 8.8f, 4.6f });

    int nail = createNail({ -12.f, 11.f });
    int ball = spawn(ShapeKind::Ball, MaterialType::Rubber, false, 0.8f, { -12.f, 8.f });
    Joint s;
    s.type = JointType::Spring;
    s.bodyA = nail;
    s.bodyB = ball;
    s.localAnchorB = { 0.f, 0.4f };
    s.restLength = 2.6f;
    world.addJoint(s);
}

void Sandbox::loadPreset(int n)
{
    if (mode == Mode::Play)
        setMode(Mode::Build);
    cancelPending();
    pushUndo();
    resetScene();
    switch (n) {
    case 1: { // seesaw catapult
        spawn(ShapeKind::Triangle, MaterialType::Wood, true, 2.f, { 0.f, 0.62f });
        int plank = spawn(ShapeKind::Plank, MaterialType::Wood, false, 1.2f, { 0.f, 2.16f });
        Joint pin;
        pin.type = JointType::Pin;
        pin.bodyA = plank;
        pin.bodyB = world.bodies[0].id; // hinge to the world (floor body) at the fulcrum tip
        pin.localAnchorA = { 0.f, -0.3f };
        pin.localAnchorB = world.bodies[0].worldToLocal({ 0.f, 1.86f });
        world.addJoint(pin);
        spawn(ShapeKind::Ball, MaterialType::Rubber, false, 0.8f, { -1.4f, 2.86f });
        spawn(ShapeKind::Box, MaterialType::Lead, false, 1.f, { 1.4f, 9.f });
        showMessage("CATAPULT! PRESS PLAY AND WATCH THE LEAD BLOCK DROP");
        break;
    }
    case 2: { // pulley
        int a = spawn(ShapeKind::Box, MaterialType::Wood, false, 1.f, { -5.f, 6.f });
        int b = spawn(ShapeKind::Ball, MaterialType::Lead, false, 0.8f, { 5.f, 6.f });
        Joint p;
        p.type = JointType::Pulley;
        p.bodyA = a;
        p.bodyB = b;
        p.localAnchorA = { 0.f, 0.5f };
        p.localAnchorB = { 0.f, 0.4f };
        p.groundA = { -5.f, kRailY };
        p.groundB = { 5.f, kRailY };
        p.lengthA = distance(world.getBody(a)->localToWorld(p.localAnchorA), p.groundA);
        p.lengthB = distance(world.getBody(b)->localToWorld(p.localAnchorB), p.groundB);
        p.constant = p.lengthA + p.lengthB;
        world.addJoint(p);
        spawn(ShapeKind::Box, MaterialType::Wood, false, 0.6f, { -5.f, 6.8f });
        showMessage("PULLEY! THE HEAVY LEAD BALL LIFTS THE WOOD");
        break;
    }
    case 3: { // spring bed
        int nl = createNail({ -4.f, 12.f });
        int nr = createNail({ 4.f, 12.f });
        int plank = spawn(ShapeKind::Plank, MaterialType::Wood, false, 1.5f, { 0.f, 7.f });
        for (int side = -1; side <= 1; side += 2) {
            Joint s;
            s.type = JointType::Spring;
            s.bodyA = side < 0 ? nl : nr;
            s.bodyB = plank;
            s.localAnchorB = { side * 2.f, 0.f };
            s.restLength = 5.f;
            s.frequency = 2.f;
            s.dampingRatio = 0.2f;
            world.addJoint(s);
        }
        spawn(ShapeKind::Ball, MaterialType::Rubber, false, 0.7f, { -1.f, 12.f });
        spawn(ShapeKind::Ball, MaterialType::Rubber, false, 0.7f, { 1.5f, 13.5f });
        spawn(ShapeKind::Box, MaterialType::Lead, false, 0.8f, { 0.f, 15.f });
        showMessage("SPRING BED! WILL THE SPRINGS HOLD THE LEAD?");
        break;
    }
    default:
        break;
    }
}

// ============================================================ history / modes

void Sandbox::pushUndo()
{
    undoStack.push_back(world);
    if (static_cast<int>(undoStack.size()) > kMaxUndo)
        undoStack.erase(undoStack.begin());
    redoStack.clear();
}

void Sandbox::undo()
{
    if (mode != Mode::Build || undoStack.empty())
        return;
    cancelPending();
    redoStack.push_back(world);
    world = undoStack.back();
    undoStack.pop_back();
    audio.play(Sfx::Release);
}

void Sandbox::redo()
{
    if (mode != Mode::Build || redoStack.empty())
        return;
    cancelPending();
    undoStack.push_back(world);
    world = redoStack.back();
    redoStack.pop_back();
    audio.play(Sfx::Grab);
}

void Sandbox::setMode(Mode m)
{
    if (m == mode)
        return;
    cancelPending();
    dragging = false;
    if (m == Mode::Play) {
        buildSnapshot = world;
        world.gravityEnabled = true;
        mode = Mode::Play;
        showMessage("PLAY! GRAB AND FLING THINGS", 2.f);
    } else {
        world = buildSnapshot;
        world.gravityEnabled = false;
        mouseJointId = -1;
        particles.clear();
        mode = Mode::Build;
        showMessage("BUILD MODE", 1.5f);
    }
    audio.play(Sfx::Click);
}

void Sandbox::restartPlay()
{
    if (mode != Mode::Play)
        return;
    world = buildSnapshot;
    world.gravityEnabled = true;
    mouseJointId = -1;
    particles.clear();
    audio.play(Sfx::Pop);
}

void Sandbox::setTool(Tool t)
{
    if (t != tool)
        cancelPending();
    tool = t;
}

void Sandbox::showMessage(const std::string& text, float seconds)
{
    message = text;
    messageTimer = seconds;
}

// ============================================================ input

void Sandbox::handleEvent(const SDL_Event& e)
{
    switch (e.type) {
    case SDL_QUIT:
        quit = true;
        break;
    case SDL_WINDOWEVENT:
        if (e.window.event == SDL_WINDOWEVENT_SIZE_CHANGED) {
            renderer.resize(e.window.data1, e.window.data2);
            toolbar.layout(static_cast<float>(e.window.data1));
            applyCamera();
        }
        break;
    case SDL_MOUSEMOTION:
        mousePx = { float(e.motion.x), float(e.motion.y) };
        mouseWorld = renderer.toWorld(mousePx);
        overToolbar = toolbar.contains(mousePx.x, mousePx.y);
        onMouseMove();
        break;
    case SDL_MOUSEBUTTONDOWN:
        mousePx = { float(e.button.x), float(e.button.y) };
        mouseWorld = renderer.toWorld(mousePx);
        overToolbar = toolbar.contains(mousePx.x, mousePx.y);
        if (e.button.button == SDL_BUTTON_LEFT)
            onLeftDown();
        else if (e.button.button == SDL_BUTTON_RIGHT)
            onRightDown();
        break;
    case SDL_MOUSEBUTTONUP:
        if (e.button.button == SDL_BUTTON_LEFT)
            onLeftUp();
        break;
    case SDL_MOUSEWHEEL:
        onWheel(e.wheel.y > 0 ? 1 : (e.wheel.y < 0 ? -1 : 0));
        break;
    case SDL_KEYDOWN:
        onKey(e.key);
        break;
    default:
        break;
    }
}

void Sandbox::doAction(Action a)
{
    switch (a) {
    case Action::ToggleMode:
        setMode(mode == Mode::Build ? Mode::Play : Mode::Build);
        return;
    default:
        break;
    }
    if (mode != Mode::Build)
        return;
    switch (a) {
    case Action::ToolBox:
        setTool(Tool::Box);
        break;
    case Action::ToolPlank:
        setTool(Tool::Plank);
        break;
    case Action::ToolBall:
        setTool(Tool::Ball);
        break;
    case Action::ToolTriangle:
        setTool(Tool::Triangle);
        break;
    case Action::ToolHexagon:
        setTool(Tool::Hexagon);
        break;
    case Action::ToolMove:
        setTool(Tool::Move);
        break;
    case Action::ToolSpring:
        setTool(Tool::Spring);
        break;
    case Action::ToolPulley:
        setTool(Tool::Pulley);
        break;
    case Action::ToolPin:
        setTool(Tool::Pin);
        break;
    case Action::ToolDelete:
        setTool(Tool::Delete);
        break;
    case Action::MatWood:
        material = MaterialType::Wood;
        break;
    case Action::MatRubber:
        material = MaterialType::Rubber;
        break;
    case Action::MatIce:
        material = MaterialType::Ice;
        break;
    case Action::MatLead:
        material = MaterialType::Lead;
        break;
    case Action::ToggleFixed:
        placeFixed = !placeFixed;
        break;
    case Action::Undo:
        undo();
        return;
    case Action::Redo:
        redo();
        return;
    case Action::Clear:
        cancelPending();
        pushUndo();
        resetScene();
        showMessage("ALL CLEAR!");
        break;
    default:
        return;
    }
    audio.play(Sfx::Click);
}

void Sandbox::onLeftDown()
{
    if (overToolbar) {
        doAction(toolbar.click(mousePx.x, mousePx.y));
        return;
    }
    if (mode == Mode::Play) {
        grabAt(mouseWorld);
        return;
    }

    switch (tool) {
    case Tool::Box:
    case Tool::Plank:
    case Tool::Ball:
    case Tool::Triangle:
    case Tool::Hexagon:
    case Tool::Move: {
        Body* b = hoveredEditableBody();
        if (b) {
            pushUndo();
            dragging = true;
            dragBodyId = b->id;
            dragOffset = mouseWorld - b->position;
            audio.play(Sfx::Grab);
        } else if (tool != Tool::Move) {
            placeBody();
        }
        break;
    }
    case Tool::Spring:
    case Tool::Pulley:
        linkClick();
        break;
    case Tool::Pin:
        createPinAt(mouseWorld);
        break;
    case Tool::Delete:
        deleteAt(mouseWorld);
        break;
    }
}

void Sandbox::onLeftUp()
{
    if (mode == Mode::Play) {
        releaseGrab();
        return;
    }
    if (dragging) {
        dragging = false;
        dragBodyId = -1;
        audio.play(Sfx::Release);
    }
}

void Sandbox::onRightDown()
{
    if (overToolbar)
        return;
    if (mode == Mode::Build) {
        if (pendingBodyId >= 0)
            cancelPending();
        else
            deleteAt(mouseWorld);
    }
}

void Sandbox::onMouseMove()
{
    if (mode == Mode::Build && dragging) {
        if (Body* b = world.getBody(dragBodyId)) {
            b->position = snapGrid(mouseWorld - dragOffset);
            finalize(*b);
            resolveOverlap(*b, b->id);
        } else {
            dragging = false;
        }
    }
}

void Sandbox::onWheel(int dir)
{
    if (dir == 0 || mode != Mode::Build || overToolbar)
        return;
    const bool shift = SDL_GetModState() & KMOD_SHIFT;
    if (Body* b = hoveredEditableBody()) {
        if (lastResizeBodyId != b->id || time - lastResizeTime > 1.f)
            pushUndo();
        lastResizeBodyId = b->id;
        lastResizeTime = time;
        b->setShape(b->kind, clampf(b->size + 0.1f * dir, 0.3f, 4.f));
        finalize(*b);
        resolveOverlap(*b, b->id);
        audio.play(Sfx::Click, dir > 0 ? 1.2f : 0.8f, 0.5f);
        return;
    }
    int jid = jointAt(mouseWorld);
    if (Joint* j = jid >= 0 ? world.getJoint(jid) : nullptr; j && j->type == JointType::Spring) {
        char buf[64];
        if (shift) {
            j->dampingRatio = clampf(j->dampingRatio + 0.1f * dir, 0.f, 1.5f);
            std::snprintf(buf, sizeof buf, "SPRING DAMPING: %.1f", j->dampingRatio);
        } else {
            j->frequency = clampf(j->frequency + 0.25f * dir, 0.5f, 8.f);
            std::snprintf(buf, sizeof buf, "SPRING STIFFNESS: %.2f HZ", j->frequency);
        }
        showMessage(buf, 1.5f);
        audio.play(Sfx::Click, 0.6f + 0.15f * j->frequency, 0.5f);
        return;
    }
    placeSize = clampf(placeSize + 0.1f * dir, 0.3f, 3.f);
}

void Sandbox::onKey(const SDL_KeyboardEvent& k)
{
    const bool ctrl = k.keysym.mod & KMOD_CTRL;
    const bool shift = k.keysym.mod & KMOD_SHIFT;
    switch (k.keysym.sym) {
    case SDLK_ESCAPE:
        cancelPending();
        break;
    case SDLK_SPACE:
        setMode(mode == Mode::Build ? Mode::Play : Mode::Build);
        break;
    case SDLK_z:
        if (ctrl) {
            if (shift)
                redo();
            else
                undo();
        }
        break;
    case SDLK_y:
        if (ctrl)
            redo();
        break;
    case SDLK_q:
        rotateHovered(PI / 12.f);
        break;
    case SDLK_e:
        rotateHovered(-PI / 12.f);
        break;
    case SDLK_DELETE:
    case SDLK_BACKSPACE:
        if (mode == Mode::Build)
            deleteAt(mouseWorld);
        break;
    case SDLK_f:
        showFaces = !showFaces;
        break;
    case SDLK_r:
        restartPlay();
        break;
    case SDLK_1:
        loadPreset(1);
        break;
    case SDLK_2:
        loadPreset(2);
        break;
    case SDLK_3:
        loadPreset(3);
        break;
    default:
        break;
    }
}

// ============================================================ editing helpers

Vec2 Sandbox::snapGrid(Vec2 p) const
{
    return { std::round(p.x / kGrid) * kGrid, std::round(p.y / kGrid) * kGrid };
}

Body* Sandbox::pickBody(Vec2 p, bool includeStatic, bool includeBoundary)
{
    for (auto it = world.bodies.rbegin(); it != world.bodies.rend(); ++it) {
        Body& b = *it;
        if (!includeStatic && b.isStatic())
            continue;
        if (!includeBoundary && b.isBoundary())
            continue;
        if (b.style == BodyStyle::Nail) {
            if (distance(p, b.position) < 0.25f)
                return &b;
            continue;
        }
        if (b.containsPoint(p))
            return &b;
    }
    return nullptr;
}

Body* Sandbox::hoveredEditableBody()
{
    if (mode != Mode::Build || overToolbar)
        return nullptr;
    return pickBody(mouseWorld, true, false);
}

int Sandbox::jointAt(Vec2 p) const
{
    const float tol = 0.3f;
    for (const Joint& j : world.joints) {
        const Body* A = world.getBody(j.bodyA);
        const Body* B = world.getBody(j.bodyB);
        if (!A || !B)
            continue;
        Vec2 pA = A->localToWorld(j.localAnchorA), pB = B->localToWorld(j.localAnchorB);
        switch (j.type) {
        case JointType::Spring:
            if (distanceToSegment(p, pA, pB) < tol)
                return j.id;
            break;
        case JointType::Pin:
            if (distance(p, pA) < tol)
                return j.id;
            break;
        case JointType::Pulley:
            if (distanceToSegment(p, pA, j.groundA) < tol || distanceToSegment(p, pB, j.groundB) < tol || distanceToSegment(p, j.groundA, j.groundB) < tol)
                return j.id;
            break;
        default:
            break;
        }
    }
    return -1;
}

// Push a body out of anything it overlaps (AABB based) so parts "snap" next to / on top of each other.
void Sandbox::resolveOverlap(Body& b, int ignoreId) const
{
    if (!b.collidable)
        return;
    for (int iter = 0; iter < 6; ++iter) {
        b.updateAABB();
        AABB me { { b.aabb.min.x + 0.005f, b.aabb.min.y + 0.005f }, { b.aabb.max.x - 0.005f, b.aabb.max.y - 0.005f } };
        bool moved = false;
        for (const Body& o : world.bodies) {
            if (o.id == ignoreId || !o.collidable || o.style == BodyStyle::Nail)
                continue;
            if (!o.aabb.overlaps(me))
                continue;
            float pushUp = o.aabb.max.y - me.min.y;
            float pushDown = me.max.y - o.aabb.min.y;
            float pushRight = o.aabb.max.x - me.min.x;
            float pushLeft = me.max.x - o.aabb.min.x;
            float best = pushUp * 0.9f; // slight preference for landing on top
            Vec2 dir { 0.f, 1.f };
            float amount = pushUp;
            if (pushDown < best) {
                best = pushDown;
                dir = { 0.f, -1.f };
                amount = pushDown;
            }
            if (pushRight < best) {
                best = pushRight;
                dir = { 1.f, 0.f };
                amount = pushRight;
            }
            if (pushLeft < best) {
                best = pushLeft;
                dir = { -1.f, 0.f };
                amount = pushLeft;
            }
            b.position += dir * (amount + 0.01f);
            b.updateAABB();
            me = { { b.aabb.min.x + 0.005f, b.aabb.min.y + 0.005f }, { b.aabb.max.x - 0.005f, b.aabb.max.y - 0.005f } };
            moved = true;
        }
        if (!moved)
            break;
    }
}

void Sandbox::placeBody()
{
    Body b = makeBody(kindForTool(tool), material, placeFixed, placeSize, snapGrid(mouseWorld), placeAngle);
    resolveOverlap(b, -1);
    pushUndo();
    world.addBody(b);
    particles.puff(b.position, Color(255, 255, 255, 200));
    audio.play(Sfx::Pop, clampf(1.4f - placeSize * 0.3f, 0.6f, 1.4f));
}

void Sandbox::linkClick()
{
    Body* b = pickBody(mouseWorld, true, true);
    int id;
    Vec2 local;
    bool madeNail = false;
    if (b) {
        id = b->id;
        local = b->worldToLocal(mouseWorld);
    } else {
        if (tool == Tool::Pulley) {
            showMessage("CLICK ON A THING TO HANG IT!");
            return;
        }
        if (!pendingUndoPushed) {
            pushUndo();
            pendingUndoPushed = true;
        }
        id = createNail(snapGrid(mouseWorld));
        local = { 0.f, 0.f };
        madeNail = true;
    }

    if (pendingBodyId < 0) {
        pendingBodyId = id;
        pendingLocal = local;
        audio.play(Sfx::Click);
        showMessage(madeNail ? "NAIL PLACED! NOW CLICK THE OTHER END" : "NOW CLICK THE OTHER END", 2.f);
        return;
    }
    if (id == pendingBodyId) {
        showMessage("PICK A DIFFERENT THING!");
        return;
    }
    if (!pendingUndoPushed)
        pushUndo();

    Body* A = world.getBody(pendingBodyId);
    Body* B = world.getBody(id);
    if (A && B) {
        Joint j;
        j.bodyA = A->id;
        j.bodyB = B->id;
        j.localAnchorA = pendingLocal;
        j.localAnchorB = local;
        Vec2 pA = A->localToWorld(pendingLocal), pB = B->localToWorld(local);
        if (tool == Tool::Spring) {
            j.type = JointType::Spring;
            j.restLength = std::max(0.3f, distance(pA, pB));
            showMessage("SPRING ATTACHED! SCROLL OVER IT TO CHANGE STIFFNESS");
        } else {
            j.type = JointType::Pulley;
            float xa = pA.x, xb = pB.x;
            if (std::fabs(xa - xb) < 1.5f) {
                float mid = (xa + xb) * 0.5f;
                xa = mid - 0.75f;
                xb = mid + 0.75f;
            }
            j.groundA = { xa, kRailY };
            j.groundB = { xb, kRailY };
            j.lengthA = distance(pA, j.groundA);
            j.lengthB = distance(pB, j.groundB);
            j.constant = j.lengthA + j.lengthB;
            showMessage("PULLEY ATTACHED!");
        }
        world.addJoint(j);
        audio.play(Sfx::Pop, 1.3f);
    }
    pendingBodyId = -1;
    pendingUndoPushed = false;
}

void Sandbox::cancelPending()
{
    if (pendingBodyId < 0)
        return;
    if (pendingUndoPushed && !undoStack.empty()) { // remove the nail we created on the first click
        world = undoStack.back();
        undoStack.pop_back();
    }
    pendingBodyId = -1;
    pendingUndoPushed = false;
}

void Sandbox::createPinAt(Vec2 p)
{
    std::vector<Body*> hits;
    for (auto it = world.bodies.rbegin(); it != world.bodies.rend() && hits.size() < 2; ++it)
        if (it->style != BodyStyle::Nail && it->containsPoint(p))
            hits.push_back(&*it);
    if (hits.empty()) {
        showMessage("CLICK ON A THING TO PIN IT");
        return;
    }
    if (hits.size() == 1 && hits[0]->isStatic()) {
        showMessage("THAT'S ALREADY FIXED!");
        return;
    }

    pushUndo();
    int idA = hits[0]->id;
    int idB = hits.size() > 1 ? hits[1]->id : createNail(p);
    Body* A = world.getBody(idA);
    Body* B = world.getBody(idB);
    Joint j;
    j.type = JointType::Pin;
    j.bodyA = idA;
    j.bodyB = idB;
    j.localAnchorA = A->worldToLocal(p);
    j.localAnchorB = B->worldToLocal(p);
    world.addJoint(j);
    particles.puff(p, Color(200, 180, 255, 220));
    audio.play(Sfx::Pop, 0.8f);
    showMessage(hits.size() > 1 ? "PINNED TOGETHER!" : "PINNED TO THE AIR!");
}

void Sandbox::deleteAt(Vec2 p)
{
    if (mode != Mode::Build)
        return;
    if (Body* b = pickBody(p, true, false)) {
        pushUndo();
        particles.puff(b->position, Color(255, 120, 120, 220));
        world.removeBody(b->id);
        audio.play(Sfx::Release, 0.7f);
        return;
    }
    int jid = jointAt(p);
    if (jid >= 0) {
        pushUndo();
        world.removeJoint(jid);
        audio.play(Sfx::Release, 0.7f);
    }
}

void Sandbox::rotateHovered(float delta)
{
    if (mode != Mode::Build)
        return;
    Body* b = dragging ? world.getBody(dragBodyId) : hoveredEditableBody();
    if (!b) {
        placeAngle += delta;
        return;
    }
    if (!dragging)
        pushUndo();
    b->angle += delta;
    finalize(*b);
    resolveOverlap(*b, b->id);
    audio.play(Sfx::Click, 0.9f, 0.4f);
}

void Sandbox::grabAt(Vec2 p)
{
    Body* b = pickBody(p, false, false);
    if (!b)
        return;
    Joint j;
    j.type = JointType::Mouse;
    j.bodyB = b->id;
    j.localAnchorB = b->worldToLocal(p);
    j.target = p;
    j.frequency = 5.f;
    j.dampingRatio = 0.8f;
    j.maxForce = 600.f * b->mass + 50.f;
    mouseJointId = world.addJoint(j);
    audio.play(Sfx::Grab);
}

void Sandbox::releaseGrab()
{
    if (mouseJointId < 0)
        return;
    world.removeJoint(mouseJointId);
    mouseJointId = -1;
    audio.play(Sfx::Release);
}

// ============================================================ simulation

void Sandbox::fixedUpdate(float dt)
{
    if (mode != Mode::Play)
        return;
    if (Joint* j = world.getJoint(mouseJointId))
        j->target = mouseWorld;
    world.step(dt);
    processImpacts();
}

void Sandbox::processImpacts()
{
    int sounds = 0;
    for (const Impact& im : world.impacts) {
        const Material& m = getMaterial(im.material);
        particles.burst(im.point, im.normal, im.speed, m.accent);
        if (sounds < 3) {
            Sfx sfx = Sfx::Thud;
            switch (im.material) {
            case MaterialType::Rubber:
                sfx = Sfx::Boing;
                break;
            case MaterialType::Ice:
                sfx = Sfx::Clink;
                break;
            case MaterialType::Lead:
                sfx = Sfx::Clank;
                break;
            default:
                break;
            }
            float pitch = clampf(0.7f + im.speed * 0.07f, 0.7f, 1.9f) * randRange(0.95f, 1.05f);
            audio.play(sfx, pitch, clampf(im.speed / 12.f, 0.15f, 1.f));
            ++sounds;
        }
    }
    for (const Vec2& p : world.breakEvents) {
        particles.burst(p, { 0.f, 1.f }, 14.f, Color(255, 70, 50));
        audio.play(Sfx::Snap);
        showMessage("SNAP!", 1.f);
    }
}

void Sandbox::update(float dt)
{
    time += dt;
    particles.update(dt);
    if (messageTimer > 0.f)
        messageTimer -= dt;
}

// ============================================================ drawing

void Sandbox::render()
{
    applyCamera();
    drawBackground();

    bool anyPulley = false;
    for (const Joint& j : world.joints)
        if (j.type == JointType::Pulley)
            anyPulley = true;
    if (anyPulley)
        renderer.fillPolygon({ { -16.f, kRailY + 0.6f }, { 16.f, kRailY + 0.6f }, { 16.f, kRailY + 0.8f }, { -16.f, kRailY + 0.8f } },
            Color(70, 70, 85));

    for (const Joint& j : world.joints) {
        if (j.type == JointType::Pulley)
            drawPulley(j);
        else if (j.type == JointType::Spring)
            drawSpring(j);
    }
    for (const Body& b : world.bodies)
        drawBody(b);
    for (const Joint& j : world.joints) {
        if (j.type == JointType::Pin)
            drawPin(j);
        else if (j.type == JointType::Mouse)
            drawBeam(j);
    }

    if (mode == Mode::Build) {
        if (Body* hb = dragging ? world.getBody(dragBodyId) : hoveredEditableBody()) {
            AABB a = hb->aabb;
            renderer.strokePolygon({ { a.min.x - 0.08f, a.min.y - 0.08f }, { a.max.x + 0.08f, a.min.y - 0.08f },
                                       { a.max.x + 0.08f, a.max.y + 0.08f }, { a.min.x - 0.08f, a.max.y + 0.08f } },
                Color(255, 255, 255, 170), 2.f);
        }
        drawGhost();
        drawPending();
    }

    particles.draw(renderer);

    toolbar.draw(renderer, ToolbarState { mode, tool, material, placeFixed, !undoStack.empty(), !redoStack.empty() });
    drawHud();
    renderer.present();
}

void Sandbox::drawBackground()
{
    const float w = static_cast<float>(renderer.width()), h = static_cast<float>(renderer.height());
    renderer.clear(Color(120, 190, 255));
    renderer.gradientPx(0.f, 0.f, w, h, Color(110, 180, 255), Color(225, 245, 255));
    if (mode == Mode::Build) {
        Color grid(255, 255, 255, 45);
        for (int x = -16; x <= 16; ++x)
            renderer.line({ float(x), 0.f }, { float(x), 20.f }, grid, 1.f);
        for (int y = 0; y <= 20; ++y)
            renderer.line({ -16.5f, float(y) }, { 16.5f, float(y) }, grid, 1.f);
    }
}

void Sandbox::drawBody(const Body& b)
{
    const Material& mat = getMaterial(b.material);

    if (b.style == BodyStyle::Nail) {
        renderer.fillCircle(b.position, 0.13f, Color(70, 70, 80));
        renderer.fillCircle(b.position, 0.06f, Color(210, 210, 220));
        return;
    }

    // squash & stretch transform (visual only)
    const float s = b.squash;
    const Vec2 axis = s > 0.001f ? b.squashAxis : Vec2 { 0.f, 1.f };
    const Vec2 perpAxis = axis.perp();
    auto tf = [&](Vec2 local) {
        Vec2 r = b.rot.rotate(local);
        float al = dot(r, axis), pe = dot(r, perpAxis);
        return b.position + axis * (al * (1.f - s)) + perpAxis * (pe * (1.f + 0.5f * s));
    };

    std::vector<Vec2> pts;
    float extent;
    if (b.shape.type == ShapeType::Circle) {
        const int n = 28;
        float r = b.shape.radius;
        for (int i = 0; i < n; ++i) {
            float a = 2.f * PI * i / n;
            pts.push_back(tf({ r * std::cos(a), r * std::sin(a) }));
        }
        extent = r;
    } else {
        for (const Vec2& v : b.shape.vertices)
            pts.push_back(tf(v));
        extent = b.shape.boundingRadius() * 0.75f;
    }

    Color fill = mat.color;
    Color outline = mat.color.darker(0.55f);
    if (b.style == BodyStyle::Floor) {
        fill = Color(125, 88, 52);
        outline = Color(70, 50, 30);
    } else if (b.style == BodyStyle::Wall) {
        fill = Color(135, 135, 150);
        outline = Color(80, 80, 95);
    } else if (b.isStatic())
        fill = Color::lerp(mat.color, Color(110, 110, 125), 0.35f);

    renderer.fillPolygon(pts, fill);

    if (b.style == BodyStyle::Floor) {
        const AABB& a = b.aabb;
        renderer.fillPolygon({ { a.min.x, a.max.y - 0.35f }, { a.max.x, a.max.y - 0.35f }, { a.max.x, a.max.y }, { a.min.x, a.max.y } },
            Color(90, 190, 80));
        renderer.strokePolygon(pts, outline, 3.f);
        return;
    }
    if (b.style == BodyStyle::Wall) {
        for (float y = 1.f; y < 18.f; y += 1.f)
            renderer.line({ b.aabb.min.x, y }, { b.aabb.max.x, y }, Color(90, 90, 105), 2.f);
        renderer.strokePolygon(pts, outline, 3.f);
        return;
    }

    // material decoration
    switch (b.material) {
    case MaterialType::Wood:
        for (float k : { -0.45f, 0.f, 0.45f })
            renderer.line(tf({ -extent * 0.8f, k * extent }), tf({ extent * 0.8f, k * extent }), mat.accent, 2.f);
        break;
    case MaterialType::Rubber: {
        std::vector<Vec2> hl;
        for (int i = 0; i < 12; ++i) {
            float a = 2.f * PI * i / 12.f;
            hl.push_back(tf({ -0.35f * extent + 0.16f * extent * std::cos(a), 0.35f * extent + 0.1f * extent * std::sin(a) }));
        }
        renderer.fillPolygon(hl, mat.accent.withAlpha(170));
        break;
    }
    case MaterialType::Ice:
        renderer.line(tf({ -0.5f * extent, -0.2f * extent }), tf({ 0.1f * extent, 0.5f * extent }), Color(255, 255, 255, 210), 2.f);
        renderer.line(tf({ 0.f, -0.5f * extent }), tf({ 0.45f * extent, 0.f }), Color(255, 255, 255, 180), 2.f);
        break;
    case MaterialType::Lead:
        for (float sx : { -0.4f, 0.4f })
            for (float sy : { -0.4f, 0.4f })
                renderer.fillCircle(tf({ sx * extent, sy * extent }), 0.05f, mat.accent, 10);
        break;
    default:
        break;
    }

    renderer.strokePolygon(pts, outline, b.isStatic() ? 4.f : 3.f);
    if (b.isStatic())
        renderer.fillCircle(b.position, 0.08f, Color(50, 50, 60), 10);

    // a friendly face
    if (showFaces && b.type == BodyType::Dynamic && extent >= 0.22f) {
        float er = 0.19f * extent;
        Vec2 look = (mode == Mode::Play && b.velocity.lengthSq() > 0.25f) ? b.velocity.normalized()
                                                                          : (mouseWorld - b.position).normalized();
        for (float sx : { -0.33f, 0.33f }) {
            Vec2 eye = tf({ sx * extent, 0.22f * extent });
            renderer.fillCircle(eye, er, Color(255, 255, 255), 14);
            renderer.fillCircle(eye + look * (er * 0.4f), er * 0.5f, Color(30, 30, 40), 10);
        }
        std::vector<Vec2> smile;
        for (int k = 0; k <= 6; ++k) {
            float a = PI * (1.1f + 0.8f * k / 6.f);
            smile.push_back(tf({ 0.32f * extent * std::cos(a), -0.08f * extent + 0.32f * extent * std::sin(a) }));
        }
        renderer.polyline(smile, Color(30, 30, 40), 2.f);
    }
}

void Sandbox::drawSpring(const Joint& j)
{
    const Body* A = world.getBody(j.bodyA);
    const Body* B = world.getBody(j.bodyB);
    if (!A || !B)
        return;
    Vec2 pA = A->localToWorld(j.localAnchorA), pB = B->localToWorld(j.localAnchorB);
    Vec2 d = pB - pA;
    float len = d.length();
    if (len < 1e-4f)
        return;
    Vec2 u = d / len, p = u.perp();

    float ratio = len / std::max(j.restLength, 0.05f);
    float tension = clampf(std::fabs(ratio - 1.f) / (j.maxStretch - 1.f), 0.f, 1.f);
    const Color green(60, 200, 90), yellow(245, 220, 60), red(235, 50, 40);
    Color c = tension < 0.5f ? Color::lerp(green, yellow, tension * 2.f) : Color::lerp(yellow, red, (tension - 0.5f) * 2.f);

    int coils = std::max(3, static_cast<int>(std::round(j.restLength * 4.f)));
    int N = coils * 2;
    float amp = clampf(0.16f * j.restLength / len, 0.05f, 0.35f) + 0.03f; // squished springs get fatter
    const float lead = 0.12f;
    std::vector<Vec2> pts;
    pts.push_back(pA);
    for (int i = 0; i <= N; ++i) {
        float t = lead + (1.f - 2.f * lead) * i / N;
        float side = (i == 0 || i == N) ? 0.f : ((i % 2) ? 1.f : -1.f);
        pts.push_back(pA + u * (t * len) + p * (amp * side));
    }
    pts.push_back(pB);
    renderer.polyline(pts, c.darker(0.5f), 5.f);
    renderer.polyline(pts, c, 3.f);
    renderer.fillCircle(pA, 0.09f, Color(60, 60, 70), 10);
    renderer.fillCircle(pB, 0.09f, Color(60, 60, 70), 10);
}

void Sandbox::drawPulley(const Joint& j)
{
    const Body* A = world.getBody(j.bodyA);
    const Body* B = world.getBody(j.bodyB);
    if (!A || !B)
        return;
    Vec2 pA = A->localToWorld(j.localAnchorA), pB = B->localToWorld(j.localAnchorB);
    const float r = j.wheelRadius;
    const Vec2 gA = j.groundA, gB = j.groundB;
    const float sideA = gA.x <= gB.x ? -1.f : 1.f;
    const float sideB = -sideA;

    // wheels (spin with the rope)
    for (Vec2 g : { gA, gB }) {
        renderer.line(g, g + Vec2(0.f, 0.7f), Color(60, 60, 70), 6.f);
        renderer.fillCircle(g, r, Color(70, 70, 80));
        renderer.fillCircle(g, r * 0.82f, Color(235, 200, 70));
        for (int k = 0; k < 3; ++k) {
            float a = j.wheelAngle + k * PI / 3.f;
            Vec2 d(std::cos(a), std::sin(a));
            renderer.line(g - d * (r * 0.75f), g + d * (r * 0.75f), Color(130, 95, 30), 3.f);
        }
        renderer.fillCircle(g, 0.09f, Color(60, 60, 70), 10);
    }

    // rope path: anchor A -> up outer side of wheel A -> over the top -> across -> over wheel B -> down to anchor B
    std::vector<Vec2> path;
    path.push_back(pA);
    path.push_back(gA + Vec2(sideA * r, 0.f));
    auto arc = [&](Vec2 c, float a0, float a1) {
        const int n = 6;
        for (int k = 1; k <= n; ++k) {
            float a = a0 + (a1 - a0) * k / n;
            path.push_back(c + Vec2(std::cos(a) * r, std::sin(a) * r));
        }
    };
    arc(gA, sideA < 0.f ? PI : 0.f, PI * 0.5f);
    path.push_back(gB + Vec2(0.f, r));
    arc(gB, PI * 0.5f, sideB < 0.f ? PI : 0.f);
    path.push_back(pB);

    renderer.polyline(path, Color(110, 80, 40), 5.f);
    renderer.polyline(path, Color(215, 175, 100), 3.f);

    // marks that travel along the rope so the length transfer is visible
    float total = 0.f;
    for (size_t i = 0; i + 1 < path.size(); ++i)
        total += distance(path[i], path[i + 1]);
    const float spacing = 0.6f;
    float phase = spacing - std::fmod(j.lengthA, spacing);
    if (phase >= spacing)
        phase -= spacing;
    for (float s = phase; s < total; s += spacing)
        renderer.fillCircle(pointOnPath(path, s), 0.06f, Color(90, 60, 30), 8);

    renderer.fillCircle(pA, 0.09f, Color(60, 60, 70), 10);
    renderer.fillCircle(pB, 0.09f, Color(60, 60, 70), 10);
}

void Sandbox::drawPin(const Joint& j)
{
    const Body* A = world.getBody(j.bodyA);
    if (!A)
        return;
    Vec2 p = A->localToWorld(j.localAnchorA);
    renderer.fillCircle(p, 0.14f, Color(60, 60, 70), 14);
    renderer.fillCircle(p, 0.06f, Color(230, 230, 240), 10);
}

void Sandbox::drawBeam(const Joint& j)
{
    const Body* B = world.getBody(j.bodyB);
    if (!B)
        return;
    Vec2 pB = B->localToWorld(j.localAnchorB);
    Vec2 target = j.target;
    float stretch = clampf(distance(pB, target) / 3.f, 0.f, 1.f);
    Color core = Color::lerp(Color(140, 240, 255), Color(255, 120, 240), stretch);
    renderer.line(target, pB, core.withAlpha(45), 24.f);
    renderer.line(target, pB, core.withAlpha(110), 12.f);
    renderer.line(target, pB, Color(255, 255, 255, 230), 4.f);
    for (int k = 0; k < 4; ++k) {
        float t = std::fmod(time * 1.5f + k * 0.25f, 1.f);
        Vec2 p = target + (pB - target) * t;
        renderer.fillCircle(p, 0.08f + 0.04f * std::sin(time * 10.f + k), Color(255, 255, 255, 200), 10);
    }
    renderer.fillCircle(target, 0.3f, core.withAlpha(80));
    renderer.strokeCircle(target, 0.18f, Color(255, 255, 255), 2.f, 16);
}

void Sandbox::drawGhost()
{
    if (!isShapeTool(tool) || overToolbar || dragging || pendingBodyId >= 0)
        return;
    if (pickBody(mouseWorld, true, false))
        return;
    Body g = makeBody(kindForTool(tool), material, placeFixed, placeSize, snapGrid(mouseWorld), placeAngle);
    resolveOverlap(g, -1);
    std::vector<Vec2> pts;
    if (g.shape.type == ShapeType::Circle) {
        for (int i = 0; i < 24; ++i) {
            float a = 2.f * PI * i / 24.f;
            pts.push_back(g.position + Vec2(std::cos(a), std::sin(a)) * g.shape.radius);
        }
    } else {
        for (const Vec2& v : g.shape.vertices)
            pts.push_back(g.localToWorld(v));
    }
    renderer.fillPolygon(pts, getMaterial(material).color.withAlpha(110));
    renderer.strokePolygon(pts, Color(255, 255, 255, 200), 2.f);
}

void Sandbox::drawPending()
{
    if (pendingBodyId < 0)
        return;
    const Body* A = world.getBody(pendingBodyId);
    if (!A)
        return;
    Vec2 p = A->localToWorld(pendingLocal);
    renderer.line(p, mouseWorld, Color(255, 255, 255, 160), 3.f);
    renderer.fillCircle(p, 0.12f, Color(255, 240, 80), 12);
    renderer.strokeCircle(mouseWorld, 0.2f, Color(255, 240, 80), 2.f, 16);
}

void Sandbox::drawHud()
{
    const float w = static_cast<float>(renderer.width()), h = static_cast<float>(renderer.height());
    std::string hint;
    if (mode == Mode::Play) {
        hint = "GRAB AND FLING THINGS WITH THE MOUSE!   SPACE = BACK TO BUILD   R = RESTART";
    } else {
        switch (tool) {
        case Tool::Move:
            hint = "DRAG THINGS TO MOVE THEM.  SCROLL = SIZE, Q/E = ROTATE, RIGHT-CLICK = DELETE";
            break;
        case Tool::Spring:
            hint = pendingBodyId < 0 ? "SPRING: CLICK THE FIRST THING (OR EMPTY SPACE FOR A NAIL)"
                                     : "SPRING: NOW CLICK THE SECOND THING!";
            break;
        case Tool::Pulley:
            hint = pendingBodyId < 0 ? "PULLEY: CLICK THE FIRST THING TO HANG"
                                     : "PULLEY: NOW CLICK THE SECOND THING!";
            break;
        case Tool::Pin:
            hint = "PIN: CLICK WHERE TWO THINGS OVERLAP TO HINGE THEM (ONE THING = PIN TO AIR)";
            break;
        case Tool::Delete:
            hint = "CLICK A THING, SPRING, ROPE OR PIN TO REMOVE IT";
            break;
        default:
            hint = "CLICK TO PLACE, DRAG TO MOVE.  SCROLL = SIZE, Q/E = ROTATE, RIGHT-CLICK = DELETE";
            break;
        }
    }
    renderer.fillRectPx(0.f, h - 30.f, w, 30.f, Color(0, 0, 0, 120));
    renderer.text(hint, 10.f, h - 22.f, 2, Color(255, 255, 255));

    if (mode == Mode::Build) {
        char buf[96];
        std::snprintf(buf, sizeof buf, "SIZE %.1fM  %s %s   1/2/3 = EXAMPLES  F = FACES", placeSize,
            placeFixed ? "FIXED" : "FREE", getMaterial(material).name);
        std::string info(buf);
        renderer.text(info, w - renderer.textWidth(info, 2) - 10.f, Toolbar::Height + 8.f, 2, Color(30, 40, 60));
    }

    if (messageTimer > 0.f && !message.empty()) {
        float alpha = clampf(messageTimer * 2.f, 0.f, 1.f);
        float tw = renderer.textWidth(message, 3);
        float cx = w * 0.5f, cy = Toolbar::Height + 60.f;
        renderer.fillRectPx(cx - tw * 0.5f - 14.f, cy - 20.f, tw + 28.f, 40.f, Color(30, 30, 50, int(180 * alpha)));
        renderer.textCentered(message, cx, cy, 3, Color(255, 240, 120, int(255 * alpha)));
    }
}

} // namespace sb
