#pragma once

#include "math3d.h"
#include "collision.h"
#include <vector>
#include <cmath>
#include <algorithm>
#include <iostream>

class PotentialField {
public:
    PotentialField(const CollisionDetector& cd)
        : m_collision(cd),
          m_repulsiveThreshold(0.5),
          m_repulsiveGain(2.0),
          m_attractiveGain(0.5),
          m_stepSize(0.05),
          m_maxIterations(1000),
          m_safeDistance(0.1) {}

    void setRepulsiveThreshold(double t) { m_repulsiveThreshold = t; }
    void setRepulsiveGain(double g) { m_repulsiveGain = g; }
    void setAttractiveGain(double g) { m_attractiveGain = g; }
    void setStepSize(double s) { m_stepSize = s; }
    void setMaxIterations(int n) { m_maxIterations = n; }
    void setSafeDistance(double d) { m_safeDistance = d; }

    double getSafeDistance() const { return m_safeDistance; }

    Vec3 computeForce(const Vec3& position, const Vec3& goal) const {
        Vec3 attractive = computeAttractiveForce(position, goal);
        Vec3 repulsive = computeRepulsiveForce(position);
        return attractive + repulsive;
    }

    std::vector<Vec3> optimizePath(const std::vector<Vec3>& initialPath) {
        if (initialPath.size() < 2) return initialPath;

        std::cout << "[势场法] 开始优化路径，初始点数: " << initialPath.size() << std::endl;

        std::vector<Vec3> optimized = initialPath;
        int collisionCount = countNearCollisionPoints(optimized);
        std::cout << "[势场法] 距离过近的点数: " << collisionCount << std::endl;

        if (collisionCount == 0) {
            std::cout << "[势场法] 路径安全，无需优化" << std::endl;
            return optimized;
        }

        for (int iter = 0; iter < m_maxIterations; ++iter) {
            std::vector<Vec3> newPath = optimized;
            bool improved = false;

            for (size_t i = 1; i < optimized.size() - 1; ++i) {
                double dist = m_collision.getMinimumDistance(optimized[i]);
                if (dist < m_safeDistance) {
                    Vec3 goal;
                    if (i < optimized.size() / 2) {
                        goal = optimized.back();
                    } else {
                        goal = optimized.front();
                    }

                    Vec3 force = computeForce(optimized[i], goal);
                    double forceMag = force.length();

                    if (forceMag > 1e-6) {
                        Vec3 direction = force / forceMag;
                        double step = std::min(m_stepSize, forceMag * 0.1);
                        Vec3 newPos = optimized[i] + direction * step;

                        if (!m_collision.checkPointCollision(newPos)) {
                            newPath[i] = newPos;
                            improved = true;
                        } else {
                            Vec3 repulsive = computeRepulsiveForce(optimized[i]);
                            if (repulsive.length() > 1e-6) {
                                newPos = optimized[i] + repulsive.normalized() * m_stepSize * 0.5;
                                if (!m_collision.checkPointCollision(newPos)) {
                                    newPath[i] = newPos;
                                    improved = true;
                                }
                            }
                        }
                    }
                }
            }

            optimized = newPath;

            int newCollisionCount = countNearCollisionPoints(optimized);
            if (newCollisionCount == 0 || !improved) {
                std::cout << "[势场法] 迭代 " << iter + 1 << " 次后完成，剩余近点: " << newCollisionCount << std::endl;
                break;
            }

            if (iter % 100 == 99) {
                std::cout << "[势场法] 迭代 " << iter + 1 << "，剩余近点: " << newCollisionCount << std::endl;
            }
        }

        return optimized;
    }

    std::vector<Vec3> localReplanning(const std::vector<Vec3>& path, size_t startIdx, size_t endIdx) {
        if (startIdx >= endIdx || endIdx >= path.size()) return path;

        std::cout << "[势场法] 局部重规划: 段 " << startIdx << " -> " << endIdx << std::endl;

        std::vector<Vec3> localPath;
        for (size_t i = startIdx; i <= endIdx; ++i) {
            localPath.push_back(path[i]);
        }

        size_t localSize = localPath.size();
        if (localSize < 3) return path;

        const int subDivisions = 3;
        std::vector<Vec3> finePath;
        for (size_t i = 0; i < localSize - 1; ++i) {
            for (int j = 0; j <= subDivisions; ++j) {
                double t = (double)j / subDivisions;
                finePath.push_back(localPath[i] + (localPath[i + 1] - localPath[i]) * t);
            }
        }

        for (int iter = 0; iter < 200; ++iter) {
            bool moved = false;
            for (size_t i = 1; i < finePath.size() - 1; ++i) {
                double dist = m_collision.getMinimumDistance(finePath[i]);
                if (dist < m_safeDistance) {
                    Vec3 force = computeForce(finePath[i], finePath.back());
                    if (force.length() > 1e-6) {
                        Vec3 newPos = finePath[i] + force.normalized() * m_stepSize * 0.5;
                        if (!m_collision.checkPointCollision(newPos)) {
                            if (i > 1 && i < finePath.size() - 2) {
                                Vec3 smooth = (finePath[i - 1] + finePath[i + 1]) * 0.5;
                                newPos = newPos * 0.7 + smooth * 0.3;
                            }
                            if (!m_collision.checkPointCollision(newPos)) {
                                finePath[i] = newPos;
                                moved = true;
                            }
                        }
                    }
                }
            }
            if (!moved) break;
        }

        std::vector<Vec3> result = path;
        size_t fineIdx = 0;
        for (size_t i = startIdx; i <= endIdx; ++i) {
            if (fineIdx < finePath.size()) {
                result[i] = finePath[fineIdx];
                fineIdx += subDivisions + 1;
            }
        }

        return result;
    }

    std::vector<Vec3> fullDynamicAvoidance(const std::vector<Vec3>& initialPath) {
        if (initialPath.size() < 2) return initialPath;

        std::cout << "\n========== 动态避障开始 ==========" << std::endl;
        std::cout << "安全距离阈值: " << m_safeDistance << std::endl;

        std::vector<Vec3> path = initialPath;

        printPathDistanceStats(path);

        std::vector<std::pair<size_t, size_t>> collisionSegments;
        findCollisionSegments(path, collisionSegments);

        if (collisionSegments.empty()) {
            std::cout << "[动态避障] 路径完全安全，无需调整" << std::endl;
            std::cout << "========== 动态避障完成 ==========\n" << std::endl;
            return path;
        }

        std::cout << "[动态避障] 发现 " << collisionSegments.size() << " 个危险段" << std::endl;

        for (const auto& seg : collisionSegments) {
            std::cout << "  - 段 " << seg.first << " ~ " << seg.second << std::endl;
        }

        for (const auto& seg : collisionSegments) {
            path = localReplanning(path, seg.first, seg.second);
        }

        path = optimizePath(path);

        std::cout << "\n优化后路径统计:" << std::endl;
        printPathDistanceStats(path);

        std::cout << "========== 动态避障完成 ==========\n" << std::endl;
        return path;
    }

private:
    const CollisionDetector& m_collision;
    double m_repulsiveThreshold;
    double m_repulsiveGain;
    double m_attractiveGain;
    double m_stepSize;
    int m_maxIterations;
    double m_safeDistance;

    Vec3 computeAttractiveForce(const Vec3& position, const Vec3& goal) const {
        Vec3 diff = goal - position;
        double dist = diff.length();
        if (dist < 1e-6) return Vec3();
        return diff.normalized() * m_attractiveGain;
    }

    Vec3 computeRepulsiveForce(const Vec3& position) const {
        Vec3 totalForce;

        const auto& triangles = m_collision.getTriangles();
        for (const auto& tri : triangles) {
            Vec3 closestPoint = findClosestPointOnTriangle(position, tri);
            Vec3 diff = position - closestPoint;
            double dist = diff.length();

            if (dist < 1e-6) {
                Vec3 awayFromSurface = tri.normal * 0.1;
                totalForce += awayFromSurface.normalized() * m_repulsiveGain * 10.0;
                continue;
            }

            if (dist < m_repulsiveThreshold) {
                double strength = m_repulsiveGain * (1.0 / dist - 1.0 / m_repulsiveThreshold) / (dist * dist);
                totalForce += diff.normalized() * strength;
            }
        }

        return totalForce;
    }

    Vec3 findClosestPointOnTriangle(const Vec3& p, const Triangle& tri) const {
        Vec3 edge0 = tri.b - tri.a;
        Vec3 edge1 = tri.c - tri.a;
        Vec3 v0 = tri.a - p;

        double a = edge0.dot(edge0);
        double b = edge0.dot(edge1);
        double c = edge1.dot(edge1);
        double d = edge0.dot(v0);
        double e = edge1.dot(v0);

        double det = a * c - b * b;
        double s = b * e - c * d;
        double t = b * d - a * e;

        if (s + t <= det) {
            if (s < 0) {
                if (t < 0) {
                    if (d < 0) {
                        t = 0;
                        s = (-d >= a) ? 1.0 : (-d / a);
                    } else {
                        s = 0;
                        t = (e >= 0) ? 0.0 : (-e >= c) ? 1.0 : (-e / c);
                    }
                } else {
                    s = 0;
                    t = (e >= 0) ? 0.0 : (-e >= c) ? 1.0 : (-e / c);
                }
            } else if (t < 0) {
                t = 0;
                s = (-d >= a) ? 1.0 : (-d / a);
            } else {
                double invDet = 1.0 / det;
                s *= invDet;
                t *= invDet;
            }
        } else {
            if (s < 0) {
                double tmp0 = b + d;
                double tmp1 = c + e;
                if (tmp1 > tmp0) {
                    double numer = tmp1 - tmp0;
                    double denom = a - 2 * b + c;
                    s = (numer >= denom) ? 1.0 : (numer / denom);
                    t = 1 - s;
                } else {
                    s = 0;
                    t = (tmp1 <= 0) ? 1.0 : (e >= 0) ? 0.0 : (-e / c);
                }
            } else if (t < 0) {
                if (a + d > b + e) {
                    double numer = c + e - b - d;
                    double denom = a - 2 * b + c;
                    t = (numer >= denom) ? 1.0 : (numer / denom);
                    s = 1 - t;
                } else {
                    t = 0;
                    s = (-d >= a) ? 1.0 : (-d / a);
                }
            } else {
                double numer = c + e - b - d;
                double denom = a - 2 * b + c;
                s = (numer >= denom) ? 1.0 : (numer / denom);
                t = 1 - s;
            }
        }

        return tri.a + s * edge0 + t * edge1;
    }

    int countNearCollisionPoints(const std::vector<Vec3>& path) const {
        int count = 0;
        for (const auto& p : path) {
            if (m_collision.getMinimumDistance(p) < m_safeDistance) {
                count++;
            }
        }
        return count;
    }

    void findCollisionSegments(const std::vector<Vec3>& path, std::vector<std::pair<size_t, size_t>>& segments) const {
        segments.clear();
        size_t start = (size_t)-1;

        for (size_t i = 0; i < path.size(); ++i) {
            double dist = m_collision.getMinimumDistance(path[i]);
            bool inDanger = dist < m_safeDistance;

            if (inDanger && start == (size_t)-1) {
                start = i > 0 ? i - 1 : 0;
            } else if (!inDanger && start != (size_t)-1) {
                size_t end = (i < path.size() - 1) ? i : path.size() - 1;
                segments.emplace_back(start, end);
                start = (size_t)-1;
            }
        }

        if (start != (size_t)-1) {
            segments.emplace_back(start, path.size() - 1);
        }

        for (size_t i = 1; i < path.size() - 1; ++i) {
            Vec3 p0 = path[i - 1];
            Vec3 p1 = path[i];
            Vec3 p2 = path[i + 1];

            if (m_collision.checkSegmentCollision(p0, p1) ||
                m_collision.checkSegmentCollision(p1, p2)) {
                bool hasSegment = false;
                for (const auto& seg : segments) {
                    if (i >= seg.first && i <= seg.second) {
                        hasSegment = true;
                        break;
                    }
                }
                if (!hasSegment) {
                    segments.emplace_back(
                        std::max((size_t)0, i - 2),
                        std::min(path.size() - 1, i + 2)
                    );
                }
            }
        }
    }

    void printPathDistanceStats(const std::vector<Vec3>& path) const {
        double minDist = 1e20;
        double maxDist = 0;
        double avgDist = 0;
        size_t minIdx = 0;

        for (size_t i = 0; i < path.size(); ++i) {
            double d = m_collision.getMinimumDistance(path[i]);
            if (d < minDist) {
                minDist = d;
                minIdx = i;
            }
            maxDist = std::max(maxDist, d);
            avgDist += d;
        }
        avgDist /= path.size();

        std::cout << "路径距离统计:" << std::endl;
        std::cout << "  最小距离: " << minDist << " (点 " << minIdx << ")" << std::endl;
        std::cout << "  最大距离: " << maxDist << std::endl;
        std::cout << "  平均距离: " << avgDist << std::endl;
        std::cout << "  小于安全距离的点数: " << countNearCollisionPoints(path) << std::endl;
    }
};
