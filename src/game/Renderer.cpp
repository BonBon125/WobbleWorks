#include "game/Renderer.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>

using namespace gfx;
using phys::Vec2;

namespace render {
namespace {

    Vector2 toScreenDeformed(const View& v, const phys::Body& b, const Squash* sq, Vec2 local)
    {
        Vec2 rel = phys::rotate(b.xf.q, local);
        if (sq)
            rel = deform(*sq, rel);
        return v.toScreen(b.position + rel);
    }

    std::vector<Vector2> screenOutline(const View& v, const phys::Body& b, const Squash* sq, float scale = 1.0f)
    {
        std::vector<Vector2> out;
        if (b.shape.type == phys::ShapeType::Circle) {
            constexpr int kSegments = 36;
            for (int i = 0; i < kSegments; ++i) {
                const float a = 2.0f * phys::kPi * static_cast<float>(i) / kSegments;
                const Vec2 l { std::cos(a) * b.shape.radius * scale, std::sin(a) * b.shape.radius * scale };
                out.push_back(toScreenDeformed(v, b, sq, l));
            }
        } else {
            for (int i = 0; i < b.shape.count; ++i)
                out.push_back(toScreenDeformed(v, b, sq, b.shape.vertices[i] * scale));
        }
        return out;
    }

    void fillConvex(const std::vector<Vector2>& pts, Vector2 c, Color col)
    {
        const std::size_t n = pts.size();
        for (std::size_t i = 0; i < n; ++i)
            DrawTriangle(c, pts[i], pts[(i + 1) % n], col);
    }

    Color strainColor(float s)
    {
        const Color green = rgba(70, 200, 90);
        const Color yellow = rgba(250, 205, 50);
        const Color red = rgba(235, 50, 45);
        return s < 0.5f ? mix(green, yellow, s * 2.0f) : mix(yellow, red, (s - 0.5f) * 2.0f);
    }

    Vec2 tangentPoint(Vec2 c, float r, Vec2 p, Vec2 other)
    {
        const Vec2 d = p - c;
        const float dist = d.length();
        if (dist <= r + 1e-3f)
            return c + (dist > 1e-6f ? d * (r / dist) : Vec2 { r, 0.0f });
        const float base = std::atan2(d.y, d.x);
        const float alpha = std::acos(r / dist);
        const Vec2 t1 = c + Vec2 { std::cos(base + alpha), std::sin(base + alpha) } * r;
        const Vec2 t2 = c + Vec2 { std::cos(base - alpha), std::sin(base - alpha) } * r;
        return phys::distance(t1, other) > phys::distance(t2, other) ? t1 : t2;
    }

    void appendArc(std::vector<Vec2>& out, Vec2 c, float r, Vec2 from, Vec2 to)
    {
        const float a0 = std::atan2(from.y - c.y, from.x - c.x);
        const float a1 = std::atan2(to.y - c.y, to.x - c.x);
        float d = a1 - a0;
        while (d > phys::kPi)
            d -= 2.0f * phys::kPi;
        while (d < -phys::kPi)
            d += 2.0f * phys::kPi;
        const int n = std::max(2, static_cast<int>(std::abs(d) / 0.15f));
        for (int i = 0; i <= n; ++i) {
            const float a = a0 + d * static_cast<float>(i) / static_cast<float>(n);
            out.push_back(c + Vec2 { std::cos(a), std::sin(a) } * r);
        }
    }

    void appendRopeSegment(std::vector<Vec2>& out, Vec2 from, Vec2 to, float slack, Vec2 awayFrom)
    {
        const Vec2 seg = to - from;
        const float len = seg.length();
        const float sag = slack > 0.01f ? std::min(1.2f, std::sqrt(slack * std::max(len, 0.1f)) * 0.6f) : 0.0f;
        if (sag <= 0.0f || len < 1e-3f) {
            out.push_back(from);
            out.push_back(to);
            return;
        }
        Vec2 side { -seg.y / len, seg.x / len };
        const Vec2 mid = (from + to) * 0.5f;
        if (phys::dot(side, mid - awayFrom) < 0.0f)
            side = -side;
        const Vec2 ctrl = mid + side * sag;
        for (int i = 0; i <= 12; ++i) {
            const float t = static_cast<float>(i) / 12.0f;
            out.push_back(from * ((1 - t) * (1 - t)) + ctrl * (2 * (1 - t) * t) + to * (t * t));
        }
    }

    void drawWheel(const View& v, Vec2 c, float radius, float spin)
    {
        const Vector2 sc = v.toScreen(c);
        const float r = v.px(radius);
        DrawLineEx(sc, { sc.x, sc.y - r * 2.4f }, 5.0f, rgba(60, 65, 80));
        DrawRectangleRec({ sc.x - 16.0f, sc.y - r * 2.4f - 6.0f, 32.0f, 8.0f }, rgba(60, 65, 80));
        DrawCircleV(sc, r + 2.0f, rgba(50, 55, 70));
        DrawCircleV(sc, r, rgba(190, 195, 210));
        DrawCircleV(sc, r * 0.78f, rgba(130, 136, 152));
        for (int k = 0; k < 4; ++k) {
            const float a = spin + static_cast<float>(k) * phys::kPi * 0.5f;
            DrawLineEx(sc, { sc.x + std::cos(a) * r * 0.78f, sc.y + std::sin(a) * r * 0.78f }, 3.0f, rgba(220, 224, 235));
        }
        DrawCircleV({ sc.x + std::cos(spin) * r * 0.6f, sc.y + std::sin(spin) * r * 0.6f }, 3.5f, rgba(240, 80, 80));
        DrawCircleV(sc, 4.0f, rgba(60, 65, 80));
    }

    void groundBracket(Vector2 p)
    {
        DrawRectangleRec({ p.x - 14.0f, p.y - 9.0f, 28.0f, 8.0f }, rgba(60, 65, 80));
        DrawLineEx({ p.x, p.y - 2.0f }, p, 4.0f, rgba(60, 65, 80));
    }

} // namespace

Palette palette(phys::MaterialType m)
{
    switch (m) {
    case phys::MaterialType::Wood:
        return { rgba(205, 150, 90), rgba(115, 72, 35), rgba(160, 108, 58) };
    case phys::MaterialType::Rubber:
        return { rgba(240, 80, 100), rgba(150, 30, 55), rgba(255, 170, 180) };
    case phys::MaterialType::Ice:
        return { rgba(175, 228, 255, 200), rgba(80, 150, 210), rgba(255, 255, 255, 230) };
    case phys::MaterialType::Lead:
        return { rgba(105, 110, 122), rgba(45, 48, 58), rgba(150, 156, 168) };
    }
    return { rgba(200, 200, 200), rgba(80, 80, 80), rgba(255, 255, 255) };
}

const char* shapeName(const phys::Shape& s)
{
    if (s.type == phys::ShapeType::Circle)
        return "Ball";
    if (s.count == 3)
        return "Triangle";
    if (s.count == 6)
        return "Hexagon";
    if (s.count == 4) {
        float minX = 1e9f, maxX = -1e9f, minY = 1e9f, maxY = -1e9f;
        for (int i = 0; i < 4; ++i) {
            minX = std::min(minX, s.vertices[i].x);
            maxX = std::max(maxX, s.vertices[i].x);
            minY = std::min(minY, s.vertices[i].y);
            maxY = std::max(maxY, s.vertices[i].y);
        }
        const float w = maxX - minX, h = maxY - minY;
        return std::max(w, h) / std::max(std::min(w, h), 1e-3f) > 2.5f ? "Plank" : "Box";
    }
    return "Shape";
}

void polyline(const std::vector<Vector2>& pts, float thick, Color color, bool closed, bool roundJoins)
{
    const std::size_t n = pts.size();
    if (n < 2)
        return;
    const std::size_t segs = closed ? n : n - 1;
    for (std::size_t i = 0; i < segs; ++i)
        DrawLineEx(pts[i], pts[(i + 1) % n], thick, color);
    if (roundJoins) {
        for (const Vector2& p : pts)
            DrawCircleV(p, thick * 0.5f, color);
    }
}

void dashedLine(Vector2 a, Vector2 b, float thick, float dash, Color color, float phase)
{
    const Vector2 d = b - a;
    const float len = length(d);
    if (len < 1.0f)
        return;
    const Vector2 dir = d * (1.0f / len);
    for (float s = -std::fmod(phase, dash * 2.0f); s < len; s += dash * 2.0f) {
        const float s0 = std::max(0.0f, s);
        const float s1 = std::min(len, s + dash);
        if (s1 > s0)
            DrawLineEx(a + dir * s0, a + dir * s1, thick, color);
    }
}

void drawStar(Vector2 c, float r, float angle, Color color)
{
    Vector2 pts[10];
    for (int i = 0; i < 10; ++i) {
        const float a = angle + static_cast<float>(i) * phys::kPi / 5.0f - phys::kPi * 0.5f;
        const float rr = (i % 2 == 0) ? r : r * 0.45f;
        pts[i] = { c.x + std::cos(a) * rr, c.y + std::sin(a) * rr };
    }
    for (int i = 0; i < 10; ++i)
        DrawTriangle(c, pts[i], pts[(i + 1) % 10], color);
}

void background(const View& v, bool buildMode, float time, int width, int height)
{
    const float w = static_cast<float>(width);
    const float h = static_cast<float>(height);
    if (buildMode) { // blueprint paper: gravity is OFF
        DrawRectangleGradientV(0, 0, width, height, rgba(44, 86, 150), rgba(28, 58, 110));
        const Vec2 tl = v.toWorld({ 0.0f, 0.0f });
        const Vec2 br = v.toWorld({ w, h });
        constexpr float step = 0.5f;
        for (float x = std::floor(tl.x / step) * step; x <= br.x; x += step) {
            const float sx = v.toScreen({ x, 0.0f }).x;
            const bool major = std::fmod(std::abs(x) + 1e-3f, 2.0f) < 0.01f;
            DrawLineEx({ sx, 0.0f }, { sx, h }, major ? 1.5f : 1.0f, major ? rgba(255, 255, 255, 55) : rgba(255, 255, 255, 22));
        }
        for (float y = std::floor(tl.y / step) * step; y <= br.y; y += step) {
            const float sy = v.toScreen({ 0.0f, y }).y;
            const bool major = std::fmod(std::abs(y) + 1e-3f, 2.0f) < 0.01f;
            DrawLineEx({ 0.0f, sy }, { w, sy }, major ? 1.5f : 1.0f, major ? rgba(255, 255, 255, 55) : rgba(255, 255, 255, 22));
        }
    } else { // sunny sky: gravity is ON
        DrawRectangleGradientV(0, 0, width, height, rgba(120, 190, 255), rgba(215, 240, 255));
        DrawCircleV({ w - 90.0f, 150.0f }, 58.0f, rgba(255, 240, 160, 90));
        DrawCircleV({ w - 90.0f, 150.0f }, 40.0f, rgba(255, 228, 120));
        for (int i = 0; i < 5; ++i) {
            const float speed = 8.0f + static_cast<float>(i) * 3.0f;
            const float x = std::fmod(static_cast<float>(i) * 310.0f + time * speed, w + 300.0f) - 150.0f;
            const float y = 120.0f + static_cast<float>((i * 53) % 140);
            const Color cc = rgba(250, 252, 255);
            DrawCircleV({ x, y }, 26.0f, cc);
            DrawCircleV({ x + 28.0f, y + 6.0f }, 22.0f, cc);
            DrawCircleV({ x - 26.0f, y + 8.0f }, 18.0f, cc);
            DrawCircleV({ x + 8.0f, y + 14.0f }, 22.0f, cc);
        }
    }
}

void body(const View& v, const phys::Body& b, const Squash* sq, bool selected, bool hovered, Color hoverColor, float time)
{
    const std::vector<Vector2> pts = screenOutline(v, b, sq);
    const Vector2 c = v.toScreen(b.position);
    const bool circle = b.shape.type == phys::ShapeType::Circle;
    auto S = [&](Vec2 l) { return toScreenDeformed(v, b, sq, l); };

    if (b.permanent) { // floor & walls
        const bool isFloor = (b.aabb.upper.x - b.aabb.lower.x) > (b.aabb.upper.y - b.aabb.lower.y);
        fillConvex(pts, c, isFloor ? rgba(125, 92, 60) : rgba(120, 124, 140));
        if (isFloor) {
            const Vector2 tl = v.toScreen(b.aabb.lower);
            const Vector2 br = v.toScreen(b.aabb.upper);
            DrawRectangleRec({ tl.x, tl.y, br.x - tl.x, 10.0f }, rgba(100, 190, 80));
            for (float x = tl.x; x < br.x; x += 18.0f) {
                DrawTriangle({ x, tl.y + 2.0f }, { x + 5.0f, tl.y - 6.0f }, { x + 10.0f, tl.y + 2.0f }, rgba(90, 175, 70));
            }
        }
        polyline(pts, 3.0f, rgba(60, 45, 30), true, true);
        return;
    }

    Palette pal = palette(b.material);
    if (b.isStatic)
        pal.fill = shade(pal.fill, 0.82f);

    { // soft drop shadow
        std::vector<Vector2> sh = pts;
        for (Vector2& p : sh)
            p = p + Vector2 { 5.0f, 6.0f };
        fillConvex(sh, c + Vector2 { 5.0f, 6.0f }, rgba(0, 0, 0, 45));
    }
    fillConvex(pts, c, pal.fill);

    const float r = b.shape.boundingRadius();
    const float rpx = v.px(r);
    switch (b.material) {
    case phys::MaterialType::Wood:
        polyline(screenOutline(v, b, sq, 0.62f), 2.0f, pal.accent, true, false);
        if (circle)
            polyline(screenOutline(v, b, sq, 0.3f), 2.0f, pal.accent, true, false);
        break;
    case phys::MaterialType::Rubber:
        DrawEllipse(static_cast<int>(c.x - rpx * 0.3f), static_cast<int>(c.y - rpx * 0.35f), rpx * 0.28f, rpx * 0.16f, rgba(255, 255, 255, 120));
        break;
    case phys::MaterialType::Ice: {
        DrawLineEx(c + Vector2 { -0.45f * rpx, -0.05f * rpx }, c + Vector2 { -0.05f * rpx, -0.45f * rpx }, 3.0f, rgba(255, 255, 255, 170));
        DrawLineEx(c + Vector2 { -0.25f * rpx, 0.1f * rpx }, c + Vector2 { 0.1f * rpx, -0.25f * rpx }, 2.0f, rgba(255, 255, 255, 120));
        const float tw = 0.5f + 0.5f * std::sin(time * 3.0f + static_cast<float>(b.id));
        drawStar(c + Vector2 { 0.3f * rpx, -0.3f * rpx }, 4.0f + 2.0f * tw, 0.0f, rgba(255, 255, 255, static_cast<int>(120 + 120 * tw)));
        break;
    }
    case phys::MaterialType::Lead:
        if (circle) {
            for (int k = 0; k < 4; ++k) {
                const float a = phys::kPi * 0.25f + static_cast<float>(k) * phys::kPi * 0.5f;
                const Vector2 p = S({ std::cos(a) * r * 0.72f, std::sin(a) * r * 0.72f });
                DrawCircleV(p, 3.0f, pal.outline);
                DrawCircleV(p - Vector2 { 1.0f, 1.0f }, 1.3f, pal.accent);
            }
        } else {
            for (int i = 0; i < b.shape.count; ++i) {
                const Vector2 p = S(b.shape.vertices[i] * 0.72f);
                DrawCircleV(p, 3.0f, pal.outline);
                DrawCircleV(p - Vector2 { 1.0f, 1.0f }, 1.3f, pal.accent);
            }
        }
        break;
    }
    if (circle) { // spokes so kids can SEE it rolling
        const float rr = b.shape.radius * 0.6f;
        DrawLineEx(S({ -rr, 0.0f }), S({ rr, 0.0f }), 3.0f, pal.accent);
        DrawLineEx(S({ 0.0f, -rr }), S({ 0.0f, rr }), 3.0f, pal.accent);
    }
    polyline(pts, 3.0f, pal.outline, true, true);

    if (b.isStatic) { // a nail holds it in place
        DrawCircleV(c, 7.0f, rgba(70, 70, 80));
        DrawCircleV(c, 5.0f, rgba(190, 190, 200));
        DrawLineEx(c - Vector2 { 3.0f, 0.0f }, c + Vector2 { 3.0f, 0.0f }, 1.5f, rgba(90, 90, 100));
    }
    if (selected) {
        const float pulse = 0.5f + 0.5f * std::sin(time * 6.0f);
        polyline(pts, 3.0f + 2.0f * pulse, rgba(255, 220, 60), true, true);
    } else if (hovered) {
        polyline(pts, 2.5f, hoverColor, true, false);
    }
}

void bodyOutline(const View& v, const phys::Body& b, const Squash* sq, Color color, float thick)
{
    polyline(screenOutline(v, b, sq), thick, color, true, true);
}

void ghost(const View& v, const phys::Body& probe, bool valid, float time)
{
    const std::vector<Vector2> pts = screenOutline(v, probe, nullptr);
    const Vector2 c = v.toScreen(probe.position);
    Color fill = palette(probe.material).fill;
    fill.a = 130;
    fillConvex(pts, c, fill);
    const float pulse = 0.5f + 0.5f * std::sin(time * 8.0f);
    polyline(pts, 2.5f + pulse, valid ? rgba(120, 255, 140) : rgba(255, 80, 80), true, true);
    if (!valid) {
        DrawLineEx(c - Vector2 { 10.0f, 10.0f }, c + Vector2 { 10.0f, 10.0f }, 4.0f, rgba(255, 80, 80));
        DrawLineEx(c - Vector2 { 10.0f, -10.0f }, c + Vector2 { 10.0f, -10.0f }, 4.0f, rgba(255, 80, 80));
    }
}

void springCoil(const View& v, Vec2 wa, Vec2 wb, float strain, float restLength, bool selected, float time)
{
    const Vector2 A = v.toScreen(wa);
    const Vector2 B = v.toScreen(wb);
    const Vector2 d = B - A;
    const float len = length(d);
    if (len < 1.0f) {
        DrawCircleV(A, 5.0f, strainColor(strain));
        return;
    }
    const Vector2 dir = d * (1.0f / len);
    const Vector2 nrm { -dir.y, dir.x };
    constexpr int kCoils = 9;
    const float lead = std::min(12.0f, len * 0.15f);
    // cartoon coil: fatter when squished, skinnier when stretched
    const float width = std::clamp(9.0f * std::sqrt(v.px(restLength) / std::max(len, 1.0f)), 5.0f, 16.0f);
    const float jitter = strain > 0.8f ? std::sin(time * 70.0f) * (strain - 0.8f) * 12.0f : 0.0f;

    std::vector<Vector2> pts;
    pts.push_back(A);
    pts.push_back(A + dir * lead);
    constexpr int zig = kCoils * 2;
    for (int i = 0; i < zig; ++i) {
        const float t = (static_cast<float>(i) + 0.5f) / static_cast<float>(zig);
        const float along = lead + t * (len - 2.0f * lead);
        const float side = (i % 2 == 0 ? 1.0f : -1.0f) * width + jitter;
        pts.push_back(A + dir * along + nrm * side);
    }
    pts.push_back(B - dir * lead);
    pts.push_back(B);

    const Color col = strainColor(strain);
    if (strain > 0.7f) {
        const float pulse = 0.5f + 0.5f * std::sin(time * 20.0f);
        polyline(pts, 12.0f + 4.0f * pulse, rgba(255, 60, 40, static_cast<int>(50 + 60 * pulse)), false, false);
    }
    if (selected)
        polyline(pts, 11.0f, rgba(255, 220, 60, 150), false, false);
    polyline(pts, 6.0f, rgba(35, 40, 45), false, true);
    polyline(pts, 3.5f, col, false, true);
    for (const Vector2 e : { A, B }) {
        DrawCircleV(e, 5.5f, rgba(40, 45, 55));
        DrawCircleV(e, 3.0f, rgba(200, 205, 215));
    }
}

void spring(const View& v, const phys::SpringJoint& s, bool selected, float time)
{
    const Vec2 a = s.anchorA();
    const Vec2 b = s.anchorB();
    if (!s.a->collides)
        groundBracket(v.toScreen(a));
    if (!s.b->collides)
        groundBracket(v.toScreen(b));
    springCoil(v, a, b, s.strain(), s.restLength, selected, time);
}

void pulley(const View& v, const phys::PulleyJoint& p, bool selected)
{
    const float R = phys::PulleyJoint::kWheelRadius;
    const Vec2 cA = p.groundA;
    const Vec2 cB = p.groundB;
    const Vec2 pA = p.anchorA();
    const Vec2 pB = p.anchorB();

    Vec2 d = (cB - cA).normalized();
    if (d.lengthSq() < 0.5f)
        d = { 1.0f, 0.0f };
    Vec2 up { d.y, -d.x };
    if (up.y > 0.0f)
        up = -up; // y is down, so "up" has negative y
    const Vec2 topA = cA + up * R;
    const Vec2 topB = cB + up * R;
    const Vec2 tanA = tangentPoint(cA, R, pA, cB);
    const Vec2 tanB = tangentPoint(cB, R, pB, cA);
    const float slack = std::max(0.0f, p.slack());
    const Vec2 wheelMid = (cA + cB) * 0.5f;

    // wheels spin by (rope travel / radius): kids see the rope moving through
    const float spin = p.ropeTravel() / R * (cA.x <= cB.x ? -1.0f : 1.0f);
    drawWheel(v, cA, R, spin);
    drawWheel(v, cB, R, spin);

    std::vector<Vec2> rope;
    appendRopeSegment(rope, pA, tanA, slack * 0.5f, wheelMid);
    appendArc(rope, cA, R, tanA, topA);
    appendArc(rope, cB, R, topB, tanB);
    appendRopeSegment(rope, tanB, pB, slack * 0.5f, wheelMid);
    std::vector<Vector2> s;
    s.reserve(rope.size());
    for (const Vec2& q : rope)
        s.push_back(v.toScreen(q));

    if (selected)
        polyline(s, 10.0f, rgba(255, 220, 60, 150), false, false);
    polyline(s, 5.0f, rgba(90, 60, 30), false, true);
    polyline(s, 2.5f, rgba(215, 175, 115), false, true);
    for (const Vec2 hook : { pA, pB }) {
        DrawCircleV(v.toScreen(hook), 5.0f, rgba(70, 70, 80));
        DrawCircleV(v.toScreen(hook), 2.5f, rgba(200, 200, 210));
    }
}

void tractorBeam(const View& v, Vec2 hand, Vec2 grab, float time)
{
    const Vector2 H = v.toScreen(hand);
    const Vector2 G = v.toScreen(grab);
    const Vector2 d = G - H;
    const float len = length(d);
    const float strain = std::clamp(len / v.px(4.0f), 0.0f, 1.0f);
    const Color core = mix(rgba(90, 230, 255), rgba(255, 90, 210), strain);
    const Vector2 dir = len > 1e-3f ? d * (1.0f / len) : Vector2 { 1.0f, 0.0f };
    const Vector2 nrm { -dir.y, dir.x };
    const Vector2 mid = (H + G) * 0.5f;
    const float wobble = std::sin(time * 9.0f) * std::min(len * 0.12f, 22.0f) * (0.3f + strain);
    const Vector2 ctrl = mid + nrm * wobble + Vector2 { 0.0f, len * 0.08f };
    auto bez = [&](float t) {
        const float u = 1.0f - t;
        return H * (u * u) + ctrl * (2.0f * u * t) + G * (t * t);
    };

    std::vector<Vector2> pts;
    constexpr int kSamples = 32;
    for (int i = 0; i <= kSamples; ++i) {
        const float t = static_cast<float>(i) / kSamples;
        const float ripple = std::sin(t * phys::kPi * 6.0f - time * 20.0f) * (1.5f + 4.0f * strain) * std::sin(t * phys::kPi);
        pts.push_back(bez(t) + nrm * ripple);
    }
    polyline(pts, 22.0f, fade(core, 0.14f), false, false);
    polyline(pts, 12.0f, fade(core, 0.28f), false, false);
    polyline(pts, 6.0f, fade(core, 0.65f), false, false);
    polyline(pts, 2.5f, rgba(255, 255, 255, 235), false, true);

    for (int k = 0; k < 5; ++k) { // energy orbs flowing toward the object
        const float t = std::fmod(time * 1.3f + static_cast<float>(k) * 0.2f, 1.0f);
        const Vector2 q = bez(t);
        DrawCircleV(q, 7.0f, fade(core, 0.35f));
        DrawCircleV(q, 3.0f, rgba(255, 255, 255, 220));
    }
    DrawCircleV(G, 9.0f, fade(core, 0.4f));
    DrawCircleV(G, 4.5f, rgba(255, 255, 255));

    const float r = 14.0f + 2.0f * std::sin(time * 8.0f);
    DrawCircleV(H, r + 8.0f, fade(core, 0.18f));
    DrawCircleV(H, r, fade(core, 0.35f));
    const float spinDeg = time * 240.0f;
    DrawRing(H, r - 3.0f, r, spinDeg, spinDeg + 270.0f, 24, core);
    DrawCircleV(H, 4.0f, rgba(255, 255, 255));
}

} // namespace render
