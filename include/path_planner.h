#pragma once

#include "math3d.h"
#include "collision.h"
#include <vector>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <cmath>
#include <functional>
#include <algorithm>

struct PathNode {
    Vec3 position;
    double g;
    double h;
    double f;
    int parentIdx;

    PathNode() : g(0), h(0), f(0), parentIdx(-1) {}
    PathNode(const Vec3& pos, double g, double h, int parent = -1)
        : position(pos), g(g), h(h), f(g + h), parentIdx(parent) {}
};

struct CompareNode {
    bool operator()(const PathNode& a, const PathNode& b) {
        return a.f > b.f;
    }
};

struct Vec3Hash {
    size_t operator()(const Vec3& v) const {
        size_t h1 = std::hash<double>()(std::round(v.x * 1000) / 1000);
        size_t h2 = std::hash<double>()(std::round(v.y * 1000) / 1000);
        size_t h3 = std::hash<double>()(std::round(v.z * 1000) / 1000);
        return h1 ^ (h2 << 1) ^ (h3 << 2);
    }
};

struct Vec3Equal {
    bool operator()(const Vec3& a, const Vec3& b) const {
        const double EPS = 1e-3;
        return std::abs(a.x - b.x) < EPS &&
               std::abs(a.y - b.y) < EPS &&
               std::abs(a.z - b.z) < EPS;
    }
};

class PathPlanner {
public:
    PathPlanner(const CollisionDetector& cd) : m_collision(cd), m_gridResolution(0.5) {}

    void setGridResolution(double res) { m_gridResolution = res; }

    std::vector<Vec3> findPath(const Vec3& start, const Vec3& goal, int maxIterations = 50000) {
        if (!isValidPoint(start) || !isValidPoint(goal)) {
            std::cerr << "Start or goal point is in collision!" << std::endl;
            return {};
        }

        if (!m_collision.checkSegmentCollision(start, goal)) {
            std::cout << "Direct path found!" << std::endl;
            return {start, goal};
        }

        return aStarSearch(start, goal, maxIterations);
    }

private:
    const CollisionDetector& m_collision;
    double m_gridResolution;

    bool isValidPoint(const Vec3& p) const {
        return !m_collision.checkPointCollision(p);
    }

    Vec3 snapToGrid(const Vec3& p) const {
        return Vec3(
            std::round(p.x / m_gridResolution) * m_gridResolution,
            std::round(p.y / m_gridResolution) * m_gridResolution,
            std::round(p.z / m_gridResolution) * m_gridResolution
        );
    }

    std::vector<Vec3> getNeighbors(const Vec3& p) const {
        std::vector<Vec3> neighbors;
        double r = m_gridResolution;

        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dz = -1; dz <= 1; ++dz) {
                    if (dx == 0 && dy == 0 && dz == 0) continue;
                    Vec3 np = p + Vec3(dx * r, dy * r, dz * r);
                    if (isValidPoint(np)) {
                        neighbors.push_back(np);
                    }
                }
            }
        }

        return neighbors;
    }

    double heuristic(const Vec3& a, const Vec3& b) const {
        double dx = std::abs(a.x - b.x);
        double dy = std::abs(a.y - b.y);
        double dz = std::abs(a.z - b.z);
        double diag = std::min({dx, dy, dz});
        double remaining = dx + dy + dz - 3 * diag;
        return diag * std::sqrt(3.0) + (remaining - std::abs(dx - dy) - std::abs(dy - dz) - std::abs(dz - dx)) / 2.0 * std::sqrt(2.0) + std::abs(dx - dy) + std::abs(dy - dz) + std::abs(dz - dx);
    }

    std::vector<Vec3> aStarSearch(const Vec3& start, const Vec3& goal, int maxIterations) {
        std::priority_queue<PathNode, std::vector<PathNode>, CompareNode> openSet;
        std::unordered_map<Vec3, int, Vec3Hash, Vec3Equal> nodeMap;
        std::vector<PathNode> allNodes;
        std::unordered_set<Vec3, Vec3Hash, Vec3Equal> closedSet;

        Vec3 gridStart = snapToGrid(start);
        Vec3 gridGoal = snapToGrid(goal);

        if (!isValidPoint(gridStart)) gridStart = start;
        if (!isValidPoint(gridGoal)) gridGoal = goal;

        PathNode startNode(gridStart, 0, heuristic(gridStart, gridGoal));
        allNodes.push_back(startNode);
        openSet.push(startNode);
        nodeMap[gridStart] = 0;

        int iterations = 0;
        while (!openSet.empty() && iterations < maxIterations) {
            iterations++;
            PathNode current = openSet.top();
            openSet.pop();

            if (closedSet.count(current.position)) continue;
            closedSet.insert(current.position);

            double distToGoal = Vec3::distance(current.position, goal);
            if (distToGoal < m_gridResolution * 1.5 ||
                !m_collision.checkSegmentCollision(current.position, goal)) {
                std::vector<Vec3> path;
                int idx = nodeMap[current.position];
                while (idx != -1) {
                    path.push_back(allNodes[idx].position);
                    idx = allNodes[idx].parentIdx;
                }
                std::reverse(path.begin(), path.end());
                if (Vec3::distance(path.back(), goal) > 1e-3) {
                    path.push_back(goal);
                }
                if (Vec3::distance(path.front(), start) > 1e-3) {
                    path.insert(path.begin(), start);
                }
                std::cout << "Path found in " << iterations << " iterations, "
                          << path.size() << " waypoints" << std::endl;
                return path;
            }

            std::vector<Vec3> neighbors = getNeighbors(current.position);
            for (const auto& neighbor : neighbors) {
                if (closedSet.count(neighbor)) continue;

                double moveCost = Vec3::distance(current.position, neighbor);
                double tentativeG = current.g + moveCost;

                double potentialPenalty = 0.0;
                double minDist = m_collision.getMinimumDistance(neighbor);
                if (minDist < m_collision.getMargin() * 2) {
                    potentialPenalty = (m_collision.getMargin() * 2 - minDist) * 5.0;
                }
                tentativeG += potentialPenalty;

                if (!nodeMap.count(neighbor) || tentativeG < allNodes[nodeMap[neighbor]].g) {
                    PathNode newNode(neighbor, tentativeG, heuristic(neighbor, gridGoal), nodeMap[current.position]);
                    allNodes.push_back(newNode);
                    nodeMap[neighbor] = (int)allNodes.size() - 1;
                    openSet.push(newNode);
                }
            }
        }

        std::cerr << "Path not found after " << iterations << " iterations!" << std::endl;
        return {};
    }
};
