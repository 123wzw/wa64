#pragma once

#include "math3d.h"
#include <vector>

class CollisionDetector {
public:
    CollisionDetector() : m_margin(0.1) {}
    CollisionDetector(double margin) : m_margin(margin) {}

    void setMargin(double margin) { m_margin = margin; }
    double getMargin() const { return m_margin; }

    void addTriangle(const Triangle& tri) {
        m_triangles.push_back(tri);
        m_bbox.expand(tri.a);
        m_bbox.expand(tri.b);
        m_bbox.expand(tri.c);
    }

    void setTriangles(const std::vector<Triangle>& tris) {
        m_triangles = tris;
        m_bbox = BBox();
        for (const auto& tri : tris) {
            m_bbox.expand(tri.a);
            m_bbox.expand(tri.b);
            m_bbox.expand(tri.c);
        }
    }

    const std::vector<Triangle>& getTriangles() const { return m_triangles; }
    const BBox& getBBox() const { return m_bbox; }

    bool checkPointCollision(const Vec3& p) const {
        for (const auto& tri : m_triangles) {
            if (GeometricAlgebra::shortestDistance(p, tri) < m_margin) {
                return true;
            }
        }
        return false;
    }

    bool checkSegmentCollision(const Vec3& a, const Vec3& b) const {
        double segLen = Vec3::distance(a, b);
        if (segLen < 1e-10) return checkPointCollision(a);

        int steps = static_cast<int>(segLen / (m_margin * 0.5)) + 2;
        for (int i = 0; i <= steps; ++i) {
            double t = static_cast<double>(i) / steps;
            Vec3 p = a + (b - a) * t;
            if (checkPointCollision(p)) {
                return true;
            }
        }
        return false;
    }

    bool checkRayTriangle(const Ray& ray, const Triangle& tri, double& t) const {
        const double EPS = 1e-8;
        Vec3 edge1 = tri.b - tri.a;
        Vec3 edge2 = tri.c - tri.a;
        Vec3 h = ray.direction.cross(edge2);
        double a = edge1.dot(h);

        if (a > -EPS && a < EPS) return false;

        double f = 1.0 / a;
        Vec3 s = ray.origin - tri.a;
        double u = f * s.dot(h);

        if (u < 0.0 || u > 1.0) return false;

        Vec3 q = s.cross(edge1);
        double v = f * ray.direction.dot(q);

        if (v < 0.0 || u + v > 1.0) return false;

        t = f * edge2.dot(q);
        return t > EPS;
    }

    double getMinimumDistance(const Vec3& p) const {
        double minDist = 1e20;
        for (const auto& tri : m_triangles) {
            double d = GeometricAlgebra::shortestDistance(p, tri);
            if (d < minDist) minDist = d;
        }
        return minDist;
    }

private:
    std::vector<Triangle> m_triangles;
    BBox m_bbox;
    double m_margin;
};
