#include "physics/Collision.hpp"
#include <cfloat>
#include <cmath>

namespace sb {
namespace {

    bool circleCircle(const Body& a, const Body& b, Manifold& m)
    {
        Vec2 d = b.position - a.position;
        float rA = a.shape.radius, rB = b.shape.radius, rsum = rA + rB;
        float distSq = d.lengthSq();
        if (distSq >= rsum * rsum)
            return false;
        float dist = std::sqrt(distSq);
        if (dist < 1e-6f) {
            m.normal = { 0.f, 1.f };
            m.pts[0].penetration = rA;
            m.pts[0].point = a.position;
        } else {
            m.normal = d / dist;
            m.pts[0].penetration = rsum - dist;
            m.pts[0].point = a.position + m.normal * (rA - m.pts[0].penetration * 0.5f);
        }
        m.count = 1;
        return true;
    }

    // a = polygon, b = circle. Normal points from a to b.
    bool polygonCircle(const Body& a, const Body& b, Manifold& m)
    {
        const Shape& s = a.shape;
        const Vec2 c = a.worldToLocal(b.position);
        const float r = b.shape.radius;
        const int n = static_cast<int>(s.vertices.size());

        float separation = -FLT_MAX;
        int face = 0;
        for (int i = 0; i < n; ++i) {
            float sep = dot(s.normals[i], c - s.vertices[i]);
            if (sep > r)
                return false;
            if (sep > separation) {
                separation = sep;
                face = i;
            }
        }
        const Vec2 v1 = s.vertices[face], v2 = s.vertices[(face + 1) % n];

        if (separation < 1e-5f) { // centre inside polygon
            m.normal = a.rot.rotate(s.normals[face]);
            m.pts[0].penetration = r - separation;
            m.pts[0].point = b.position - m.normal * r;
            m.count = 1;
            return true;
        }

        const float dot1 = dot(c - v1, v2 - v1);
        const float dot2 = dot(c - v2, v1 - v2);
        if (dot1 <= 0.f || dot2 <= 0.f) { // vertex regions
            const Vec2 v = dot1 <= 0.f ? v1 : v2;
            float d2 = (c - v).lengthSq();
            if (d2 > r * r)
                return false;
            float d = std::sqrt(d2);
            Vec2 nl = d > 1e-6f ? (c - v) / d : s.normals[face];
            m.normal = a.rot.rotate(nl);
            m.pts[0].penetration = r - d;
            m.pts[0].point = a.localToWorld(v);
            m.count = 1;
            return true;
        }
        // face region
        m.normal = a.rot.rotate(s.normals[face]);
        m.pts[0].penetration = r - separation;
        m.pts[0].point = b.position - m.normal * r;
        m.count = 1;
        return true;
    }

    float findAxisLeastPenetration(int& faceIndex, const Body& a, const Body& b)
    {
        float bestDist = -FLT_MAX;
        int best = 0;
        const int n = static_cast<int>(a.shape.vertices.size());
        for (int i = 0; i < n; ++i) {
            Vec2 nw = a.rot.rotate(a.shape.normals[i]);
            Vec2 s = b.support(-nw);
            Vec2 v = a.localToWorld(a.shape.vertices[i]);
            float d = dot(nw, s - v);
            if (d > bestDist) {
                bestDist = d;
                best = i;
            }
        }
        faceIndex = best;
        return bestDist;
    }

    void findIncidentFace(Vec2 out[2], const Body& ref, const Body& inc, int refIndex)
    {
        Vec2 refNormalLocal = inc.rot.inverseRotate(ref.rot.rotate(ref.shape.normals[refIndex]));
        int incFace = 0;
        float minDot = FLT_MAX;
        const int n = static_cast<int>(inc.shape.vertices.size());
        for (int i = 0; i < n; ++i) {
            float d = dot(refNormalLocal, inc.shape.normals[i]);
            if (d < minDot) {
                minDot = d;
                incFace = i;
            }
        }
        out[0] = inc.localToWorld(inc.shape.vertices[incFace]);
        out[1] = inc.localToWorld(inc.shape.vertices[(incFace + 1) % n]);
    }

    int clip(Vec2 n, float c, Vec2 face[2])
    {
        int sp = 0;
        Vec2 out[2] = { face[0], face[1] };
        float d1 = dot(n, face[0]) - c;
        float d2 = dot(n, face[1]) - c;
        if (d1 <= 0.f)
            out[sp++] = face[0];
        if (d2 <= 0.f)
            out[sp++] = face[1];
        if (d1 * d2 < 0.f) {
            float alpha = d1 / (d1 - d2);
            out[sp++] = face[0] + (face[1] - face[0]) * alpha;
        }
        face[0] = out[0];
        face[1] = out[1];
        return sp;
    }

    bool polygonPolygon(const Body& a, const Body& b, Manifold& m)
    {
        int faceA = 0, faceB = 0;
        float penA = findAxisLeastPenetration(faceA, a, b);
        if (penA >= 0.f)
            return false;
        float penB = findAxisLeastPenetration(faceB, b, a);
        if (penB >= 0.f)
            return false;

        const Body* ref;
        const Body* inc;
        int refIndex;
        bool flip;
        if (penA >= penB * 0.95f + penA * 0.01f) {
            ref = &a;
            inc = &b;
            refIndex = faceA;
            flip = false;
        } else {
            ref = &b;
            inc = &a;
            refIndex = faceB;
            flip = true;
        }

        Vec2 incidentFace[2];
        findIncidentFace(incidentFace, *ref, *inc, refIndex);

        const int n = static_cast<int>(ref->shape.vertices.size());
        Vec2 v1 = ref->localToWorld(ref->shape.vertices[refIndex]);
        Vec2 v2 = ref->localToWorld(ref->shape.vertices[(refIndex + 1) % n]);
        Vec2 sidePlaneNormal = (v2 - v1).normalized();
        Vec2 refFaceNormal(sidePlaneNormal.y, -sidePlaneNormal.x);

        float refC = dot(refFaceNormal, v1);
        float negSide = -dot(sidePlaneNormal, v1);
        float posSide = dot(sidePlaneNormal, v2);

        if (clip(-sidePlaneNormal, negSide, incidentFace) < 2)
            return false;
        if (clip(sidePlaneNormal, posSide, incidentFace) < 2)
            return false;

        m.normal = flip ? -refFaceNormal : refFaceNormal;
        int cp = 0;
        for (int i = 0; i < 2; ++i) {
            float sep = dot(refFaceNormal, incidentFace[i]) - refC;
            if (sep <= 0.f) {
                m.pts[cp].point = incidentFace[i];
                m.pts[cp].penetration = -sep;
                ++cp;
            }
        }
        m.count = cp;
        return cp > 0;
    }

} // namespace

bool collide(const Body& a, const Body& b, Manifold& m)
{
    m.count = 0;
    const bool ca = a.shape.type == ShapeType::Circle;
    const bool cb = b.shape.type == ShapeType::Circle;
    if (ca && cb)
        return circleCircle(a, b, m);
    if (!ca && cb)
        return polygonCircle(a, b, m);
    if (ca && !cb) {
        bool hit = polygonCircle(b, a, m);
        if (hit)
            m.normal = -m.normal;
        return hit;
    }
    return polygonPolygon(a, b, m);
}

} // namespace sb
