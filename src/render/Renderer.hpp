#pragma once
#include "core/Math.hpp"
#include <SDL.h>
#include <string>
#include <vector>

namespace sb {

// Thin wrapper over SDL_Renderer with a world camera (metres, y-up) and pixel-space helpers.
class Renderer {
public:
    Renderer(SDL_Renderer* r, int w, int h);

    void resize(int w, int h)
    {
        width_ = w;
        height_ = h;
    }
    int width() const { return width_; }
    int height() const { return height_; }

    void setCamera(Vec2 center, float pixelsPerMeter)
    {
        camCenter = center;
        ppm_ = pixelsPerMeter;
    }
    float ppm() const { return ppm_; }
    Vec2 toScreen(Vec2 w) const
    {
        return { (w.x - camCenter.x) * ppm_ + width_ * 0.5f, height_ * 0.5f - (w.y - camCenter.y) * ppm_ };
    }
    Vec2 toWorld(Vec2 s) const
    {
        return { (s.x - width_ * 0.5f) / ppm_ + camCenter.x, (height_ * 0.5f - s.y) / ppm_ + camCenter.y };
    }

    void clear(Color c);
    void present();

    // world space (metres)
    void fillPolygon(const std::vector<Vec2>& pts, Color c);
    void strokePolygon(const std::vector<Vec2>& pts, Color c, float widthPx);
    void fillCircle(Vec2 center, float r, Color c, int segments = 28);
    void strokeCircle(Vec2 center, float r, Color c, float widthPx, int segments = 28);
    void line(Vec2 a, Vec2 b, Color c, float widthPx);
    void polyline(const std::vector<Vec2>& pts, Color c, float widthPx);

    // screen space (pixels)
    void fillRectPx(float x, float y, float w, float h, Color c);
    void strokeRectPx(float x, float y, float w, float h, Color c, float widthPx);
    void linePx(Vec2 a, Vec2 b, Color c, float widthPx);
    void fillPolygonPx(const std::vector<Vec2>& pts, Color c);
    void fillCirclePx(Vec2 center, float rPx, Color c, int segments = 24);
    void gradientPx(float x, float y, float w, float h, Color top, Color bottom);
    void text(const std::string& s, float x, float y, int scale, Color c);
    void textCentered(const std::string& s, float cx, float cy, int scale, Color c);
    float textWidth(const std::string& s, int scale) const;

private:
    SDL_Renderer* sdl;
    int width_, height_;
    Vec2 camCenter { 0.f, 0.f };
    float ppm_ = 40.f;
    std::vector<SDL_Vertex> verts;
    std::vector<int> indices;
    std::vector<SDL_FRect> rects;
};

} // namespace sb
