#pragma once

#include "math3d.h"
#include "obj_io.h"
#include <vector>
#include <tuple>
#include <string>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <cmath>
#include <ctime>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

struct InterferencePoint {
    Vec3 position;
    size_t pathIndexA;
    size_t pathIndexB;
    size_t pointIndexA;
    size_t pointIndexB;
    double distance;

    InterferencePoint()
        : pathIndexA(0), pathIndexB(0), pointIndexA(0), pointIndexB(0), distance(0) {}
    InterferencePoint(const Vec3& pos, size_t pa, size_t pb, size_t pia, size_t pib, double d)
        : position(pos), pathIndexA(pa), pathIndexB(pb), pointIndexA(pia), pointIndexB(pib), distance(d) {}
};

struct PathInterferenceResult {
    std::vector<InterferencePoint> interferencePoints;
    std::vector<std::tuple<size_t, size_t>> interferingPairs;
    double minDistanceBetweenPaths;

    PathInterferenceResult() : minDistanceBetweenPaths(1e20) {}
};

class PathInterferenceDetector {
public:
    PathInterferenceDetector() : m_interferenceThreshold(0.05), m_checkDensity(1) {}

    void setInterferenceThreshold(double t) { m_interferenceThreshold = t; }
    double getInterferenceThreshold() const { return m_interferenceThreshold; }
    void setCheckDensity(int density) { m_checkDensity = std::max(1, density); }

    PathInterferenceResult detect(const std::vector<std::vector<Vec3>>& paths) {
        PathInterferenceResult result;

        if (paths.size() < 2) {
            std::cout << "[干涉检测] 路径数量不足 2 条，无需检测" << std::endl;
            return result;
        }

        std::cout << "\n========== 路径干涉检测开始 ==========" << std::endl;
        std::cout << "检测阈值: " << m_interferenceThreshold << " 单位" << std::endl;
        std::cout << "路径数量: " << paths.size() << std::endl;

        for (size_t i = 0; i < paths.size(); ++i) {
            std::cout << "  路径 " << i << ": " << paths[i].size() << " 个点" << std::endl;
        }

        int totalPairs = 0;
        for (size_t i = 0; i < paths.size(); ++i) {
            for (size_t j = i + 1; j < paths.size(); ++j) {
                totalPairs++;
                bool hasInterference = checkPathPair(paths[i], paths[j], i, j, result);
                if (hasInterference) {
                    result.interferingPairs.emplace_back(i, j);
                }
            }
        }

        std::cout << "\n检测完成:" << std::endl;
        std::cout << "  路径对总数: " << totalPairs << std::endl;
        std::cout << "  干涉路径对: " << result.interferingPairs.size() << std::endl;
        std::cout << "  干涉点总数: " << result.interferencePoints.size() << std::endl;
        std::cout << "  路径间最小距离: " << result.minDistanceBetweenPaths << std::endl;

        if (result.interferencePoints.empty()) {
            std::cout << "  ✓ 无干涉，所有路径安全" << std::endl;
        } else {
            std::cout << "  ⚠ 发现干涉，详见报告" << std::endl;
        }

        std::cout << "========== 路径干涉检测完成 ==========\n" << std::endl;

        return result;
    }

    bool generateReport(const PathInterferenceResult& result,
                       const std::vector<std::vector<Vec3>>& paths,
                       const std::string& filename) {
        std::ofstream file(filename);
        if (!file.is_open()) {
            std::cerr << "错误: 无法写入报告文件 " << filename << std::endl;
            return false;
        }

        file << "============================================\n";
        file << "       3D 布线路径干涉检测报告\n";
        file << "============================================\n\n";
        file << "检测时间: " << getCurrentTime() << "\n";
        file << "干涉阈值: " << m_interferenceThreshold << " 单位\n";
        file << "路径数量: " << paths.size() << "\n\n";

        file << "--------------------------------------------\n";
        file << "路径信息\n";
        file << "--------------------------------------------\n";
        for (size_t i = 0; i < paths.size(); ++i) {
            double len = 0.0;
            for (size_t j = 0; j < paths[i].size() - 1; ++j) {
                len += Vec3::distance(paths[i][j], paths[i][j + 1]);
            }
            file << "  路径 " << std::setw(2) << i << ": "
                 << std::setw(4) << paths[i].size() << " 个点, "
                 << "长度 " << std::fixed << std::setprecision(3) << len << " 单位\n";
        }
        file << "\n";

        file << "--------------------------------------------\n";
        file << "路径对距离统计\n";
        file << "--------------------------------------------\n";
        file << std::setw(8) << "路径A" << std::setw(8) << "路径B"
             << std::setw(15) << "最小距离" << std::setw(10) << "状态\n";
        file << "--------------------------------------------\n";

        for (const auto& pair : result.interferingPairs) {
            double minD = 1e20;
            for (const auto& ip : result.interferencePoints) {
                if ((ip.pathIndexA == std::get<0>(pair) && ip.pathIndexB == std::get<1>(pair)) ||
                    (ip.pathIndexA == std::get<1>(pair) && ip.pathIndexB == std::get<0>(pair))) {
                    minD = std::min(minD, ip.distance);
                }
            }
            file << std::setw(8) << std::get<0>(pair)
                 << std::setw(8) << std::get<1>(pair)
                 << std::setw(15) << std::fixed << std::setprecision(4) << minD
                 << std::setw(10) << "⚠ 干涉" << "\n";
        }
        file << "\n";

        if (!result.interferencePoints.empty()) {
            file << "--------------------------------------------\n";
            file << "干涉点详情 (共 " << result.interferencePoints.size() << " 个)\n";
            file << "--------------------------------------------\n";
            file << std::setw(4) << "#"
                 << std::setw(8) << "路径A"
                 << std::setw(8) << "路径B"
                 << std::setw(10) << "点A"
                 << std::setw(10) << "点B"
                 << std::setw(12) << "距离"
                 << std::setw(12) << "X"
                 << std::setw(12) << "Y"
                 << std::setw(12) << "Z\n";
            file << "--------------------------------------------\n";

            for (size_t i = 0; i < result.interferencePoints.size(); ++i) {
                const auto& ip = result.interferencePoints[i];
                file << std::setw(4) << (i + 1)
                     << std::setw(8) << ip.pathIndexA
                     << std::setw(8) << ip.pathIndexB
                     << std::setw(10) << ip.pointIndexA
                     << std::setw(10) << ip.pointIndexB
                     << std::setw(12) << std::fixed << std::setprecision(5) << ip.distance
                     << std::setw(12) << std::fixed << std::setprecision(4) << ip.position.x
                     << std::setw(12) << std::fixed << std::setprecision(4) << ip.position.y
                     << std::setw(12) << std::fixed << std::setprecision(4) << ip.position.z << "\n";
            }
            file << "\n";
        }

        file << "--------------------------------------------\n";
        file << "总结\n";
        file << "--------------------------------------------\n";
        file << "  路径间最小距离: " << std::fixed << std::setprecision(4)
             << result.minDistanceBetweenPaths << " 单位\n";
        file << "  干涉路径对数量: " << result.interferingPairs.size() << "\n";
        file << "  干涉点总数: " << result.interferencePoints.size() << "\n";

        if (result.interferencePoints.empty()) {
            file << "\n  ✓ 所有路径之间无干涉，布局安全\n";
        } else {
            file << "\n  ⚠ 存在路径干涉，请调整布线方案\n";
            file << "    建议: 将干涉的路径沿法向偏移至少 "
                 << (m_interferenceThreshold - result.minDistanceBetweenPaths + 0.01)
                 << " 单位\n";
        }

        file << "\n============================================\n";
        file << "             报告结束\n";
        file << "============================================\n";

        file.close();
        std::cout << "[干涉检测] 报告已保存到: " << filename << std::endl;
        return true;
    }

    ObjModel createInterferenceMarkers(const PathInterferenceResult& result, double radius = 0.08) {
        ObjModel model;

        if (result.interferencePoints.empty()) {
            return model;
        }

        std::cout << "[干涉检测] 生成 " << result.interferencePoints.size()
                  << " 个干涉点标记球体" << std::endl;

        for (const auto& ip : result.interferencePoints) {
            addSphere(model, ip.position, radius, 8);
        }

        return model;
    }

private:
    double m_interferenceThreshold;
    int m_checkDensity;

    bool checkPathPair(const std::vector<Vec3>& pathA,
                       const std::vector<Vec3>& pathB,
                       size_t indexA, size_t indexB,
                       PathInterferenceResult& result) {
        bool hasInterference = false;

        for (size_t i = 0; i < pathA.size(); i += m_checkDensity) {
            for (size_t j = 0; j < pathB.size(); j += m_checkDensity) {
                double dist = Vec3::distance(pathA[i], pathB[j]);

                if (dist < result.minDistanceBetweenPaths) {
                    result.minDistanceBetweenPaths = dist;
                }

                if (dist < m_interferenceThreshold) {
                    Vec3 midPoint = (pathA[i] + pathB[j]) * 0.5;
                    result.interferencePoints.emplace_back(
                        midPoint, indexA, indexB, i, j, dist
                    );
                    hasInterference = true;
                }
            }
        }

        for (size_t i = 0; i < pathA.size() - 1; i += m_checkDensity) {
            for (size_t j = 0; j < pathB.size() - 1; j += m_checkDensity) {
                double segDist = segmentSegmentDistance(
                    pathA[i], pathA[i + 1], pathB[j], pathB[j + 1]
                );

                if (segDist < result.minDistanceBetweenPaths) {
                    result.minDistanceBetweenPaths = segDist;
                }

                if (segDist < m_interferenceThreshold) {
                    Vec3 p1, p2;
                    closestPointsOnSegments(pathA[i], pathA[i + 1], pathB[j], pathB[j + 1], p1, p2);
                    Vec3 midPoint = (p1 + p2) * 0.5;

                    bool duplicate = false;
                    for (const auto& ip : result.interferencePoints) {
                        if (Vec3::distance(ip.position, midPoint) < m_interferenceThreshold * 0.5) {
                            duplicate = true;
                            break;
                        }
                    }

                    if (!duplicate) {
                        result.interferencePoints.emplace_back(
                            midPoint, indexA, indexB, i, j, segDist
                        );
                        hasInterference = true;
                    }
                }
            }
        }

        return hasInterference;
    }

    double segmentSegmentDistance(const Vec3& p1, const Vec3& p2,
                                   const Vec3& p3, const Vec3& p4) const {
        Vec3 u = p2 - p1;
        Vec3 v = p4 - p3;
        Vec3 w = p1 - p3;

        double a = u.dot(u);
        double b = u.dot(v);
        double c = v.dot(v);
        double d = u.dot(w);
        double e = v.dot(w);
        double denom = a * c - b * b;

        double s, t;

        if (denom < 1e-10) {
            s = 0.0;
            t = (b > c ? d / b : e / c);
        } else {
            s = (b * e - c * d) / denom;
            t = (a * e - b * d) / denom;
        }

        s = std::clamp(s, 0.0, 1.0);
        t = std::clamp(t, 0.0, 1.0);

        Vec3 dP = w + u * s - v * t;
        return dP.length();
    }

    void closestPointsOnSegments(const Vec3& p1, const Vec3& p2,
                                 const Vec3& p3, const Vec3& p4,
                                 Vec3& c1, Vec3& c2) const {
        Vec3 u = p2 - p1;
        Vec3 v = p4 - p3;
        Vec3 w = p1 - p3;

        double a = u.dot(u);
        double b = u.dot(v);
        double c = v.dot(v);
        double d = u.dot(w);
        double e = v.dot(w);
        double denom = a * c - b * b;

        double s, t;

        if (denom < 1e-10) {
            s = 0.0;
            t = (b > c ? d / b : e / c);
        } else {
            s = (b * e - c * d) / denom;
            t = (a * e - b * d) / denom;
        }

        s = std::clamp(s, 0.0, 1.0);
        t = std::clamp(t, 0.0, 1.0);

        c1 = p1 + u * s;
        c2 = p3 + v * t;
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

    static std::string getCurrentTime() {
        time_t now = time(nullptr);
        char buf[80];
        strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", localtime(&now));
        return std::string(buf);
    }
};
