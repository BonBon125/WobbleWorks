#include "physics/Collision.hpp"

#include <cfloat>
#include <cmath>

namespace phys {
namespace {

    struct WorldPolygon {
        int count = 0;
        std::array<Vec2, kMaxPolygonVertices> v { };
        std::array<Vec2, kMaxPolygonVertices> n { };
    };

    WorldPolygon toWorld(const Body& b)
    {
        WorldPolygon wp;
        wp.count = b.shape.count;
        for (int i = 0; i < wp.count; ++i) {
            wp.v[i] = mul(b.xf, b.shape.vertices[i]);
            wp.n[i] = rotate(b.xf.q, b.shape.normals[i]);
        }
        return wp;
    }

    bool circleVsCircle(const Body& a, const Body& b, Manifold& m, float margin)
    {
        const Vec2 d = b.position - a.position;
        const float rSum = a.shape.radius + b.shape.radius;
        const float distSq = d.lengthSq();
        if (distSq > (rSum + margin) * (rSum + margin))
            return false;
        const float dist = std::sqrt(distSq);
        const Vec2 n = dist > 1e-6f ? d * (1.0f / dist) : Vec2 { 0.0f, 1.0f };
        const Vec2 pA = a.position + n * a.shape.radius;
        const Vec2 pB = b.position - n * b.shape.radius;
        m.normal = n;
        m.count = 1;
        m.points[0].point = (pA + pB) * 0.5f;
        m.points[0].separation = dist - rSum;
        m.points[0].feature = 0;
        return true;
    }

    // Polygon is A, circle is B. Normal points from polygon to circle.
    bool polygonVsCircle(const Body& poly, const Body& circ, Manifold& m, float margin)
    {
        const Shape& s = poly.shape;
        const Vec2 c = poly.localPoint(circ.position);
        const float r = circ.shape.radius;

        int face = 0;
        float separation = -FLT_MAX;
        for (int i = 0; i < s.count; ++i) {
            const float d = dot(s.normals[i], c - s.vertices[i]);
            if (d > r + margin)
                return false;
            if (d > separation) {
                separation = d;
                face = i;
            }
        }
        const int next = (face + 1) % s.count;
        const Vec2 v1 = s.vertices[face];
        const Vec2 v2 = s.vertices[next];

        Vec2 normal;
        Vec2 polyPoint;
        float sep = 0.0f;
        std::uint32_t feature = 0;

        if (separation < 1e-6f) { // center inside polygon
            normal = s.normals[face];
            polyPoint = c - normal * separation;
            sep = separation - r;
            feature = static_cast<std::uint32_t>(face);
        } else {
            const float u1 = dot(c - v1, v2 - v1);
            const float u2 = dot(c - v2, v1 - v2);
            if (u1 <= 0.0f || u2 <= 0.0f) { // vertex region
                const Vec2 corner = u1 <= 0.0f ? v1 : v2;
                const Vec2 d = c - corner;
                const float dist = d.length();
                if (dist > r + margin)
                    return false;
                normal = dist > 1e-6f ? d * (1.0f / dist) : s.normals[face];
                polyPoint = corner;
                sep = dist - r;
                feature = 0x100u | static_cast<std::uint32_t>(u1 <= 0.0f ? face : next);
            } else { // face region
                normal = s.normals[face];
                polyPoint = c - normal * separation;
                sep = separation - r;
                feature = static_cast<std::uint32_t>(face);
            }
        }
        const Vec2 circlePoint = c - normal * r;
        m.normal = rotate(poly.xf.q, normal);
        m.count = 1;
        m.points[0].point = poly.worldPoint((polyPoint + circlePoint) * 0.5f);
        m.points[0].separation = sep;
        m.points[0].feature = feature;
        return true;
    }

    float findMaxSeparation(int& edgeIndex, const WorldPolygon& p1, const WorldPolygon& p2)
    {
        float best = -FLT_MAX;
        edgeIndex = 0;
        for (int i = 0; i < p1.count; ++i) {
            const Vec2 n = p1.n[i];
            const Vec2 v1 = p1.v[i];
            float si = FLT_MAX;
            for (int j = 0; j < p2.count; ++j)
                si = std::min(si, dot(n, p2.v[j] - v1));
            if (si > best) {
                best = si;
                edgeIndex = i;
            }
        }
        return best;
    }

    struct ClipVertex {
        Vec2 v;
        std::uint32_t id = 0;
    };

    int clipSegment(ClipVertex out[2], const ClipVertex in[2], Vec2 normal, float offset, std::uint32_t clipId)
    {
        int count = 0;
        const float d0 = dot(normal, in[0].v) - offset;
        const float d1 = dot(normal, in[1].v) - offset;
        if (d0 <= 0.0f)
            out[count++] = in[0];
        if (d1 <= 0.0f)
            out[count++] = in[1];
        if (d0 * d1 < 0.0f && count < 2) {
            const float t = d0 / (d0 - d1);
            out[count].v = in[0].v + (in[1].v - in[0].v) * t;
            out[count].id = 0x80u | clipId;
            ++count;
        }
        return count;
    }

    // SAT to find the reference face, then clip the incident edge against it.
    bool polygonVsPolygon(const Body& a, const Body& b, Manifold& m, float margin)
    {
        const WorldPolygon pa = toWorld(a);
        const WorldPolygon pb = toWorld(b);

        int edgeA = 0;
        const float sepA = findMaxSeparation(edgeA, pa, pb);
        if (sepA > margin)
            return false;
        int edgeB = 0;
        const float sepB = findMaxSeparation(edgeB, pb, pa);
        if (sepB > margin)
            return false;

        const WorldPolygon* p1 = &pa;
        const WorldPolygon* p2 = &pb;
        int edge1 = edgeA;
        bool flip = false;
        constexpr float kTolerance = 0.0005f;
        if (sepB > sepA + kTolerance) {
            p1 = &pb;
            p2 = &pa;
            edge1 = edgeB;
            flip = true;
        }

        const Vec2 refNormal = p1->n[edge1];

        int incident = 0;
        float minDot = FLT_MAX;
        for (int i = 0; i < p2->count; ++i) {
            const float d = dot(refNormal, p2->n[i]);
            if (d < minDot) {
                minDot = d;
                incident = i;
            }
        }
        const int i1 = incident;
        const int i2 = (incident + 1) % p2->count;
        const ClipVertex incidentEdge[2] = { { p2->v[i1], static_cast<std::uint32_t>(i1) },
            { p2->v[i2], static_cast<std::uint32_t>(i2) } };

        const int e1 = edge1;
        const int e2 = (edge1 + 1) % p1->count;
        const Vec2 v11 = p1->v[e1];
        const Vec2 v12 = p1->v[e2];
        const Vec2 tangent = (v12 - v11).normalized();
        const float frontOffset = dot(refNormal, v11);
        const float sideOffset1 = -dot(tangent, v11);
        const float sideOffset2 = dot(tangent, v12);

        ClipVertex clip1[2];
        ClipVertex clip2[2];
        if (clipSegment(clip1, incidentEdge, -tangent, sideOffset1, static_cast<std::uint32_t>(e1)) < 2)
            return false;
        if (clipSegment(clip2, clip1, tangent, sideOffset2, static_cast<std::uint32_t>(e2)) < 2)
            return false;

        m.normal = flip ? -refNormal : refNormal;
        m.count = 0;
        for (const ClipVertex& cv : clip2) {
            const float sep = dot(refNormal, cv.v) - frontOffset;
            if (sep <= margin) {
                ManifoldPoint& mp = m.points[m.count++];
                mp.point = cv.v - refNormal * (0.5f * sep);
                mp.separation = sep;
                mp.feature = (flip ? 0x10000u : 0u) | (static_cast<std::uint32_t>(e1) << 8) | cv.id;
            }
        }
        return m.count > 0;
    }

} // namespace

bool collide(const Body& a, const Body& b, Manifold& out, float margin)
{
    const bool ac = a.shape.type == ShapeType::Circle;
    const bool bc = b.shape.type == ShapeType::Circle;
    out.count = 0;
    if (ac && bc)
        return circleVsCircle(a, b, out, margin);
    if (!ac && bc)
        return polygonVsCircle(a, b, out, margin);
    if (ac && !bc) {
        if (!polygonVsCircle(b, a, out, margin))
            return false;
        out.normal = -out.normal;
        return true;
    }
    return polygonVsPolygon(a, b, out, margin);
}

} // namespace phys
