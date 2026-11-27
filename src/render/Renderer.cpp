#include "render/Font.hpp"
#include "render/Renderer.hpp"
#include <cmath>

#if !SDL_VERSION_ATLEAST(2, 0, 18)
#error "SDL 2.0.18 or newer is required (SDL_RenderGeometry)"
#endif

namespace sb {

Renderer::Renderer(SDL_Renderer* r, int w, int h)
    : sdl(r)
    , width_(w)
    , height_(h)
{
    SDL_SetRenderDrawBlendMode(sdl, SDL_BLENDMODE_BLEND);
}

void Renderer::clear(Color c)
{
    SDL_SetRenderDrawColor(sdl, c.r, c.g, c.b, c.a);
    SDL_RenderClear(sdl);
}

void Renderer::present() { SDL_RenderPresent(sdl); }

void Renderer::fillPolygonPx(const std::vector<Vec2>& pts, Color c)
{
    if (pts.size() < 3)
        return;
    verts.clear();
    indices.clear();
    SDL_Color col { c.r, c.g, c.b, c.a };
    for (const Vec2& p : pts)
        verts.push_back(SDL_Vertex { SDL_FPoint { p.x, p.y }, col, SDL_FPoint { 0.f, 0.f } });
    for (int i = 1; i + 1 < static_cast<int>(pts.size()); ++i) {
        indices.push_back(0);
        indices.push_back(i);
        indices.push_back(i + 1);
    }
    SDL_RenderGeometry(sdl, nullptr, verts.data(), static_cast<int>(verts.size()), indices.data(),
        static_cast<int>(indices.size()));
}

void Renderer::fillPolygon(const std::vector<Vec2>& pts, Color c)
{
    std::vector<Vec2> s;
    s.reserve(pts.size());
    for (const Vec2& p : pts)
        s.push_back(toScreen(p));
    fillPolygonPx(s, c);
}

void Renderer::strokePolygon(const std::vector<Vec2>& pts, Color c, float widthPx)
{
    for (size_t i = 0; i < pts.size(); ++i)
        line(pts[i], pts[(i + 1) % pts.size()], c, widthPx);
    for (const Vec2& p : pts)
        fillCirclePx(toScreen(p), widthPx * 0.5f, c, 8);
}

void Renderer::fillCirclePx(Vec2 center, float rPx, Color c, int segments)
{
    std::vector<Vec2> pts;
    pts.reserve(segments);
    for (int i = 0; i < segments; ++i) {
        float a = 2.f * PI * i / segments;
        pts.push_back({ center.x + rPx * std::cos(a), center.y + rPx * std::sin(a) });
    }
    fillPolygonPx(pts, c);
}

void Renderer::fillCircle(Vec2 center, float r, Color c, int segments)
{
    fillCirclePx(toScreen(center), r * ppm_, c, segments);
}

void Renderer::strokeCircle(Vec2 center, float r, Color c, float widthPx, int segments)
{
    std::vector<Vec2> pts;
    for (int i = 0; i < segments; ++i) {
        float a = 2.f * PI * i / segments;
        pts.push_back({ center.x + r * std::cos(a), center.y + r * std::sin(a) });
    }
    strokePolygon(pts, c, widthPx);
}

void Renderer::linePx(Vec2 a, Vec2 b, Color c, float widthPx)
{
    Vec2 d = b - a;
    float len = d.length();
    if (len < 1e-3f)
        return;
    Vec2 n = Vec2(-d.y, d.x) * (widthPx * 0.5f / len);
    fillPolygonPx({ a + n, b + n, b - n, a - n }, c);
}

void Renderer::line(Vec2 a, Vec2 b, Color c, float widthPx) { linePx(toScreen(a), toScreen(b), c, widthPx); }

void Renderer::polyline(const std::vector<Vec2>& pts, Color c, float widthPx)
{
    for (size_t i = 0; i + 1 < pts.size(); ++i)
        line(pts[i], pts[i + 1], c, widthPx);
    if (widthPx >= 3.f)
        for (size_t i = 1; i + 1 < pts.size(); ++i)
            fillCirclePx(toScreen(pts[i]), widthPx * 0.5f, c, 8);
}

void Renderer::fillRectPx(float x, float y, float w, float h, Color c)
{
    SDL_SetRenderDrawColor(sdl, c.r, c.g, c.b, c.a);
    SDL_FRect r { x, y, w, h };
    SDL_RenderFillRectF(sdl, &r);
}

void Renderer::strokeRectPx(float x, float y, float w, float h, Color c, float widthPx)
{
    fillRectPx(x, y, w, widthPx, c);
    fillRectPx(x, y + h - widthPx, w, widthPx, c);
    fillRectPx(x, y, widthPx, h, c);
    fillRectPx(x + w - widthPx, y, widthPx, h, c);
}

void Renderer::gradientPx(float x, float y, float w, float h, Color top, Color bottom)
{
    SDL_Color ct { top.r, top.g, top.b, top.a }, cb { bottom.r, bottom.g, bottom.b, bottom.a };
    SDL_Vertex v[4] = {
        { SDL_FPoint { x, y }, ct, SDL_FPoint { 0, 0 } },
        { SDL_FPoint { x + w, y }, ct, SDL_FPoint { 0, 0 } },
        { SDL_FPoint { x + w, y + h }, cb, SDL_FPoint { 0, 0 } },
        { SDL_FPoint { x, y + h }, cb, SDL_FPoint { 0, 0 } },
    };
    const int idx[6] = { 0, 1, 2, 0, 2, 3 };
    SDL_RenderGeometry(sdl, nullptr, v, 4, idx, 6);
}

void Renderer::text(const std::string& s, float x, float y, int scale, Color c)
{
    rects.clear();
    float cx = x;
    for (char ch : s) {
        if (const uint8_t* g = fontGlyph(ch)) {
            for (int r = 0; r < 7; ++r)
                for (int col = 0; col < 5; ++col)
                    if (g[r] & (1 << (4 - col)))
                        rects.push_back(SDL_FRect { cx + col * scale, y + r * scale, float(scale), float(scale) });
        }
        cx += 6.f * scale;
    }
    if (rects.empty())
        return;
    SDL_SetRenderDrawColor(sdl, c.r, c.g, c.b, c.a);
    SDL_RenderFillRectsF(sdl, rects.data(), static_cast<int>(rects.size()));
}

float Renderer::textWidth(const std::string& s, int scale) const
{
    return s.empty() ? 0.f : (s.size() * 6.f - 1.f) * scale;
}

void Renderer::textCentered(const std::string& s, float cx, float cy, int scale, Color c)
{
    text(s, cx - textWidth(s, scale) * 0.5f, cy - 3.5f * scale, scale, c);
}

} // namespace sb
