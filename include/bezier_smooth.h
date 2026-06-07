#pragma once

#include "math3d.h"
#include "collision.h"
#include <vector>
#include <cmath>
#include <algorithm>

class BezierSmoother {
public:
    BezierSmoother() : m_smoothFactor(0.3), m_samplesPerSegment(20) {}

    void setSmoothFactor(double factor) { m_smoothFactor = std::clamp(factor, 0.0, 0.5); }
    void setSamplesPerSegment(int samples) { m_samplesPerSegment = samples; }

    std::vector<Vec3> smoothPath(const std::vector<Vec3>& path, const CollisionDetector* cd = nullptr) const {
        if (path.size() < 3) return path;

        std::vector<Vec3> smoothed;

        smoothed.push_back(path.front());

        for (size_t i = 1; i < path.size() - 1; ++i) {
            Vec3 p0 = path[i - 1];
            Vec3 p1 = path[i];
            Vec3 p2 = path[i + 1];

            Vec3 inDir = (p1 - p0).normalized();
            Vec3 outDir = (p2 - p1).normalized();

            double inLen = Vec3::distance(p0, p1) * m_smoothFactor;
            double outLen = Vec3::distance(p1, p2) * m_smoothFactor;

            Vec3 cp1 = p1 - inDir * inLen;
            Vec3 cp2 = p1 + outDir * outLen;

            for (int j = 0; j < m_samplesPerSegment; ++j) {
                double t = static_cast<double>(j) / m_samplesPerSegment;
                Vec3 point = cubicBezier(p0, cp1, cp2, p2, t);

                if (cd && cd->checkPointCollision(point)) {
                    continue;
                }

                if (smoothed.empty() || Vec3::distance(smoothed.back(), point) > 1e-3) {
                    smoothed.push_back(point);
                }
            }
        }

        smoothed.push_back(path.back());

        return smoothed;
    }

    std::vector<Vec3> smoothPathCatmullRom(const std::vector<Vec3>& path, const CollisionDetector* cd = nullptr) const {
        if (path.size() < 2) return path;
        if (path.size() == 2) {
            std::vector<Vec3> result;
            for (int i = 0; i <= m_samplesPerSegment; ++i) {
                double t = static_cast<double>(i) / m_samplesPerSegment;
                result.push_back(path[0] + (path[1] - path[0]) * t);
            }
            return result;
        }

        std::vector<Vec3> extended;
        extended.push_back(path[0] - (path[1] - path[0]) * 0.5);
        extended.insert(extended.end(), path.begin(), path.end());
        extended.push_back(path.back() + (path.back() - path[path.size() - 2]) * 0.5);

        std::vector<Vec3> smoothed;

        for (size_t i = 1; i < extended.size() - 2; ++i) {
            Vec3 p0 = extended[i - 1];
            Vec3 p1 = extended[i];
            Vec3 p2 = extended[i + 1];
            Vec3 p3 = extended[i + 2];

            for (int j = 0; j < m_samplesPerSegment; ++j) {
                double t = static_cast<double>(j) / m_samplesPerSegment;
                Vec3 point = catmullRom(p0, p1, p2, p3, t);

                if (cd && cd->checkPointCollision(point)) {
                    continue;
                }

                if (smoothed.empty() || Vec3::distance(smoothed.back(), point) > 1e-3) {
                    smoothed.push_back(point);
                }
            }
        }

        smoothed.push_back(path.back());

        return smoothed;
    }

private:
    double m_smoothFactor;
    int m_samplesPerSegment;

    static Vec3 cubicBezier(const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3, double t) {
        double mt = 1.0 - t;
        double mt2 = mt * mt;
        double mt3 = mt2 * mt;
        double t2 = t * t;
        double t3 = t2 * t;

        return p0 * mt3 + p1 * (3.0 * mt2 * t) + p2 * (3.0 * mt * t2) + p3 * t3;
    }

    static Vec3 catmullRom(const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3, double t) {
        double t2 = t * t;
        double t3 = t2 * t;

        Vec3 v = p1 * 2.0 +
                (-p0 + p2) * t +
                (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3) * t2 +
                (-p0 + p1 * 3.0 - p2 * 3.0 + p3) * t3;

        return v * 0.5;
    }
};
