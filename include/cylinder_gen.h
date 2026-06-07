#pragma once

#include "math3d.h"
#include "obj_io.h"
#include <vector>
#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

class CylinderGenerator {
public:
    CylinderGenerator() : m_radius(0.05), m_segments(16) {}
    CylinderGenerator(double radius, int segments = 16) : m_radius(radius), m_segments(segments) {}

    void setRadius(double r) { m_radius = r; }
    void setSegments(int s) { m_segments = s; }

    ObjModel createPathCylinders(const std::vector<Vec3>& path) const {
        ObjModel model;
        if (path.size() < 2) return model;

        for (size_t i = 0; i < path.size() - 1; ++i) {
            addCylinder(model, path[i], path[i + 1]);
        }

        for (size_t i = 0; i < path.size(); ++i) {
            addSphere(model, path[i], m_radius * 1.05, 8);
        }

        return model;
    }

private:
    double m_radius;
    int m_segments;

    void addCylinder(ObjModel& model, const Vec3& p1, const Vec3& p2) const {
        Vec3 dir = p2 - p1;
        double len = dir.length();
        if (len < 1e-10) return;
        dir = dir.normalized();

        Vec3 up(0, 1, 0);
        if (std::abs(dir.dot(up)) > 0.9) {
            up = Vec3(1, 0, 0);
        }
        Vec3 right = dir.cross(up).normalized();
        Vec3 realUp = right.cross(dir).normalized();

        int baseIdx = (int)model.vertices.size();
        int normalBaseIdx = (int)model.normals.size();

        for (int i = 0; i < m_segments; ++i) {
            double angle = 2.0 * M_PI * i / m_segments;
            double c = std::cos(angle);
            double s = std::sin(angle);
            Vec3 offset = right * c + realUp * s;
            model.vertices.push_back(p1 + offset * m_radius);
            model.vertices.push_back(p2 + offset * m_radius);
            model.normals.push_back(offset);
            model.normals.push_back(offset);
        }

        for (int i = 0; i < m_segments; ++i) {
            int i0 = baseIdx + i * 2;
            int i1 = baseIdx + i * 2 + 1;
            int i2 = baseIdx + ((i + 1) % m_segments) * 2;
            int i3 = baseIdx + ((i + 1) % m_segments) * 2 + 1;

            model.faces.emplace_back(i0 + 1, i1 + 1, i2 + 1);
            model.faces.emplace_back(i1 + 1, i3 + 1, i2 + 1);
        }
    }

    void addSphere(ObjModel& model, const Vec3& center, double radius, int detail) const {
        int baseIdx = (int)model.vertices.size();

        std::vector<Vec3> sphereVerts;
        std::vector<std::tuple<int, int, int>> sphereFaces;

        sphereVerts.emplace_back(0, 1, 0);
        sphereVerts.emplace_back(0, -1, 0);

        for (int i = 0; i < detail; ++i) {
            double phi = 2.0 * M_PI * i / detail;
            sphereVerts.emplace_back(std::cos(phi), 0, std::sin(phi));
        }

        for (int i = 0; i < detail; ++i) {
            int next = (i + 1) % detail;
            sphereFaces.emplace_back(0, i + 2, next + 2);
            sphereFaces.emplace_back(1, next + 2, i + 2);
        }

        for (int level = 0; level < 2; ++level) {
            std::vector<Vec3> newVerts = sphereVerts;
            std::vector<std::tuple<int, int, int>> newFaces;

            for (const auto& face : sphereFaces) {
                int a = std::get<0>(face);
                int b = std::get<1>(face);
                int c = std::get<2>(face);

                Vec3 ab = ((sphereVerts[a] + sphereVerts[b]) * 0.5).normalized();
                Vec3 bc = ((sphereVerts[b] + sphereVerts[c]) * 0.5).normalized();
                Vec3 ca = ((sphereVerts[c] + sphereVerts[a]) * 0.5).normalized();

                int abIdx = (int)newVerts.size();
                int bcIdx = abIdx + 1;
                int caIdx = abIdx + 2;

                newVerts.push_back(ab);
                newVerts.push_back(bc);
                newVerts.push_back(ca);

                newFaces.emplace_back(a, abIdx, caIdx);
                newFaces.emplace_back(abIdx, b, bcIdx);
                newFaces.emplace_back(caIdx, bcIdx, c);
                newFaces.emplace_back(abIdx, bcIdx, caIdx);
            }

            sphereVerts = newVerts;
            sphereFaces = newFaces;
        }

        for (const auto& v : sphereVerts) {
            Vec3 normal = v.normalized();
            model.vertices.push_back(center + normal * radius);
            model.normals.push_back(normal);
        }

        for (const auto& face : sphereFaces) {
            model.faces.emplace_back(
                std::get<0>(face) + baseIdx + 1,
                std::get<1>(face) + baseIdx + 1,
                std::get<2>(face) + baseIdx + 1
            );
        }
    }
};
