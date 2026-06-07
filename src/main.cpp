#include "math3d.h"
#include "obj_io.h"
#include "collision.h"
#include "path_planner.h"
#include "bezier_smooth.h"
#include "cylinder_gen.h"
#include "potential_field.h"
#include "path_interference.h"
#include <iostream>
#include <string>
#include <vector>
#include <sstream>

void printUsage(const char* programName) {
    std::cout << "3D Wiring Path Tool - 几何代数路径规划器 (支持多路径+干涉检测)\n";
    std::cout << "用法: " << programName << " [选项] <输入OBJ> <输出OBJ> <起点1,终点1> [起点2,终点2 ...]\n";
    std::cout << "\n选项:\n";
    std::cout << "  -m <margin>     碰撞检测边距 (默认: 0.1)\n";
    std::cout << "  -r <radius>     路径圆柱体半径 (默认: 0.05)\n";
    std::cout << "  -g <resolution> 路径规划网格分辨率 (默认: 0.5)\n";
    std::cout << "  -s <factor>     贝塞尔平滑因子 (默认: 0.3, 范围 0-0.5)\n";
    std::cout << "  --samples <n>   每段曲线采样点数 (默认: 20)\n";
    std::cout << "  --segments <n>  圆柱体圆周分段数 (默认: 16)\n";
    std::cout << "  --iterations <n> 最大迭代次数 (默认: 50000)\n";
    std::cout << "  --nosmooth      禁用贝塞尔平滑\n";
    std::cout << "  --noavoid       禁用势场法动态避障\n";
    std::cout << "  --safe-dist <d> 动态避障安全距离 (默认: 0.1)\n";
    std::cout << "  --rep-gain <g>  斥力场增益系数 (默认: 2.0)\n";
    std::cout << "  --attr-gain <g> 引力场增益系数 (默认: 0.5)\n";
    std::cout << "  --no-interfere  禁用路径干涉检测\n";
    std::cout << "  --interfere-thresh <d> 干涉检测阈值 (默认: 0.05)\n";
    std::cout << "  --report <file> 干涉报告输出文件 (默认: interference_report.txt)\n";
    std::cout << "  --help          显示帮助信息\n";
    std::cout << "\n示例:\n";
    std::cout << "  " << programName << " input.obj output.obj 0,0,0,10,0,0\n";
    std::cout << "  " << programName << " model.obj result.obj -5,1,0,5,1,0 -5,2,0,5,2,0\n";
    std::cout << "  " << programName << " -m 0.2 --report report.txt test.obj out.obj 0,0,0,5,0,0 0,3,0,5,3,0 0,1.5,2,5,1.5,2\n";
}

Vec3 parseVec3(const std::string& str) {
    std::istringstream iss(str);
    std::string token;
    std::vector<double> coords;

    while (std::getline(iss, token, ',')) {
        try {
            coords.push_back(std::stod(token));
        } catch (...) {
            std::cerr << "错误: 无法解析坐标 '" << token << "'\n";
            exit(1);
        }
    }

    if (coords.size() != 3) {
        std::cerr << "错误: 坐标需要3个值 (x,y,z)，得到 " << coords.size() << " 个\n";
        std::cerr << "  输入: '" << str << "'\n";
        exit(1);
    }

    return Vec3(coords[0], coords[1], coords[2]);
}

std::pair<Vec3, Vec3> parsePathPair(const std::string& str) {
    std::istringstream iss(str);
    std::string token;
    std::vector<std::string> parts;

    while (std::getline(iss, token, ',')) {
        parts.push_back(token);
    }

    if (parts.size() != 6) {
        std::cerr << "错误: 路径点需要6个值 (x1,y1,z1,x2,y2,z2)，得到 " << parts.size() << " 个\n";
        std::cerr << "  输入: '" << str << "'\n";
        std::cerr << "  格式: 起点x,y,z,终点x,y,z\n";
        exit(1);
    }

    Vec3 start = Vec3(
        std::stod(parts[0]),
        std::stod(parts[1]),
        std::stod(parts[2])
    );
    Vec3 end = Vec3(
        std::stod(parts[3]),
        std::stod(parts[4]),
        std::stod(parts[5])
    );

    return {start, end};
}

std::vector<Vec3> computeSinglePath(
    const Vec3& start, const Vec3& end,
    const CollisionDetector& collisionDetector,
    double gridResolution, int maxIterations,
    bool useSmoothing, double smoothFactor, int samplesPerSegment,
    bool useDynamicAvoidance, double safeDistance,
    double repulsiveGain, double attractiveGain
) {
    PathPlanner planner(collisionDetector);
    planner.setGridResolution(gridResolution);

    std::vector<Vec3> rawPath = planner.findPath(start, end, maxIterations);

    if (rawPath.empty()) {
        std::cerr << "  警告: 无法找到路径，返回直线\n";
        return {start, end};
    }

    std::vector<Vec3> smoothedPath;
    if (useSmoothing && rawPath.size() >= 3) {
        BezierSmoother smoother;
        smoother.setSmoothFactor(smoothFactor);
        smoother.setSamplesPerSegment(samplesPerSegment);
        smoothedPath = smoother.smoothPathCatmullRom(rawPath, &collisionDetector);
    } else {
        smoothedPath = rawPath;
    }

    std::vector<Vec3> finalPath;
    if (useDynamicAvoidance) {
        PotentialField pf(collisionDetector);
        pf.setSafeDistance(safeDistance);
        pf.setRepulsiveGain(repulsiveGain);
        pf.setAttractiveGain(attractiveGain);
        pf.setRepulsiveThreshold(safeDistance * 5.0);
        finalPath = pf.fullDynamicAvoidance(smoothedPath);
    } else {
        finalPath = smoothedPath;
    }

    return finalPath;
}

int main(int argc, char* argv[]) {
    if (argc < 2) {
        printUsage(argv[0]);
        return 1;
    }

    std::string inputFile, outputFile;
    double margin = 0.1;
    double radius = 0.05;
    double gridResolution = 0.5;
    double smoothFactor = 0.3;
    int samplesPerSegment = 20;
    int cylinderSegments = 16;
    int maxIterations = 50000;
    bool useSmoothing = true;
    bool useDynamicAvoidance = true;
    double safeDistance = 0.1;
    double repulsiveGain = 2.0;
    double attractiveGain = 0.5;
    bool useInterferenceCheck = true;
    double interferenceThreshold = 0.05;
    std::string reportFile = "interference_report.txt";

    std::vector<std::string> positionalArgs;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];

        if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else if (arg == "-m" && i + 1 < argc) {
            margin = std::stod(argv[++i]);
        } else if (arg == "-r" && i + 1 < argc) {
            radius = std::stod(argv[++i]);
        } else if (arg == "-g" && i + 1 < argc) {
            gridResolution = std::stod(argv[++i]);
        } else if (arg == "-s" && i + 1 < argc) {
            smoothFactor = std::stod(argv[++i]);
        } else if (arg == "--samples" && i + 1 < argc) {
            samplesPerSegment = std::stoi(argv[++i]);
        } else if (arg == "--segments" && i + 1 < argc) {
            cylinderSegments = std::stoi(argv[++i]);
        } else if (arg == "--iterations" && i + 1 < argc) {
            maxIterations = std::stoi(argv[++i]);
        } else if (arg == "--nosmooth") {
            useSmoothing = false;
        } else if (arg == "--noavoid") {
            useDynamicAvoidance = false;
        } else if (arg == "--safe-dist" && i + 1 < argc) {
            safeDistance = std::stod(argv[++i]);
        } else if (arg == "--rep-gain" && i + 1 < argc) {
            repulsiveGain = std::stod(argv[++i]);
        } else if (arg == "--attr-gain" && i + 1 < argc) {
            attractiveGain = std::stod(argv[++i]);
        } else if (arg == "--no-interfere") {
            useInterferenceCheck = false;
        } else if (arg == "--interfere-thresh" && i + 1 < argc) {
            interferenceThreshold = std::stod(argv[++i]);
        } else if (arg == "--report" && i + 1 < argc) {
            reportFile = argv[++i];
        } else if (arg[0] == '-') {
            std::cerr << "未知选项: " << arg << "\n";
            printUsage(argv[0]);
            return 1;
        } else {
            positionalArgs.push_back(arg);
        }
    }

    if (positionalArgs.size() < 3) {
        std::cerr << "错误: 参数不足\n\n";
        printUsage(argv[0]);
        return 1;
    }

    inputFile = positionalArgs[0];
    outputFile = positionalArgs[1];

    std::vector<std::pair<Vec3, Vec3>> pathPairs;
    for (size_t i = 2; i < positionalArgs.size(); ++i) {
        pathPairs.push_back(parsePathPair(positionalArgs[i]));
    }

    if (pathPairs.empty()) {
        std::cerr << "错误: 未指定任何路径点\n";
        return 1;
    }

    std::cout << "========================================\n";
    std::cout << "3D 布线路径规划器 (多路径 + 干涉检测)\n";
    std::cout << "========================================\n";
    std::cout << "输入模型: " << inputFile << "\n";
    std::cout << "输出文件: " << outputFile << "\n";
    std::cout << "路径数量: " << pathPairs.size() << "\n";
    for (size_t i = 0; i < pathPairs.size(); ++i) {
        std::cout << "  路径 " << i << ": " << pathPairs[i].first
                  << " -> " << pathPairs[i].second << "\n";
    }
    std::cout << "碰撞边距: " << margin << "\n";
    std::cout << "路径半径: " << radius << "\n";
    std::cout << "网格分辨率: " << gridResolution << "\n";
    std::cout << "平滑因子: " << smoothFactor << (useSmoothing ? "" : " (禁用)") << "\n";
    std::cout << "动态避障: " << (useDynamicAvoidance ? "启用" : "禁用") << "\n";
    std::cout << "干涉检测: " << (useInterferenceCheck ? "启用" : "禁用") << "\n";
    if (useInterferenceCheck) {
        std::cout << "  干涉阈值: " << interferenceThreshold << "\n";
        std::cout << "  报告文件: " << reportFile << "\n";
    }
    std::cout << "========================================\n\n";

    ObjModel model;
    if (!ObjIO::load(inputFile, model)) {
        std::cerr << "错误: 无法加载输入模型\n";
        return 1;
    }

    CollisionDetector collisionDetector(margin);
    auto triangles = model.getTriangles();
    std::cout << "提取了 " << triangles.size() << " 个三角形\n";

    for (const auto& tri : triangles) {
        collisionDetector.addTriangle(tri);
    }

    BBox sceneBBox = collisionDetector.getBBox();
    std::cout << "场景边界: " << sceneBBox.min << " -> " << sceneBBox.max << "\n";

    std::cout << "\n========== 开始计算多条路径 ==========\n";
    std::vector<std::vector<Vec3>> allPaths;

    for (size_t i = 0; i < pathPairs.size(); ++i) {
        std::cout << "\n--- 计算路径 " << i << " ---\n";
        std::cout << "  起点: " << pathPairs[i].first << "\n";
        std::cout << "  终点: " << pathPairs[i].second << "\n";

        if (collisionDetector.checkPointCollision(pathPairs[i].first)) {
            std::cerr << "  警告: 路径 " << i << " 起点可能在碰撞区域内\n";
        }
        if (collisionDetector.checkPointCollision(pathPairs[i].second)) {
            std::cerr << "  警告: 路径 " << i << " 终点可能在碰撞区域内\n";
        }

        std::vector<Vec3> path = computeSinglePath(
            pathPairs[i].first, pathPairs[i].second,
            collisionDetector,
            gridResolution, maxIterations,
            useSmoothing, smoothFactor, samplesPerSegment,
            useDynamicAvoidance, safeDistance,
            repulsiveGain, attractiveGain
        );

        allPaths.push_back(path);

        double len = 0.0;
        for (size_t j = 0; j < path.size() - 1; ++j) {
            len += Vec3::distance(path[j], path[j + 1]);
        }
        std::cout << "  路径长度: " << len << " 单位, "
                  << path.size() << " 个点\n";
    }

    PathInterferenceResult interferenceResult;
    if (useInterferenceCheck && allPaths.size() >= 2) {
        PathInterferenceDetector detector;
        detector.setInterferenceThreshold(interferenceThreshold);
        interferenceResult = detector.detect(allPaths);

        std::cout << "\n生成干涉报告...\n";
        detector.generateReport(interferenceResult, allPaths, reportFile);
    }

    std::cout << "\n========== 生成输出模型 ==========\n";
    std::vector<ObjModel> outputModels;
    outputModels.push_back(model);

    CylinderGenerator cylinderGen(radius, cylinderSegments);
    for (size_t i = 0; i < allPaths.size(); ++i) {
        std::cout << "  生成路径 " << i << " 的圆柱体模型...\n";
        ObjModel pathModel = cylinderGen.createPathCylinders(allPaths[i]);
        outputModels.push_back(pathModel);
    }

    if (useInterferenceCheck && !interferenceResult.interferencePoints.empty()) {
        std::cout << "  生成干涉点标记球体...\n";
        PathInterferenceDetector detector;
        ObjModel markers = detector.createInterferenceMarkers(interferenceResult, 0.08);
        outputModels.push_back(markers);
    }

    std::cout << "\n保存输出文件: " << outputFile << "\n";
    if (!ObjIO::save(outputFile, outputModels)) {
        std::cerr << "错误: 无法保存输出文件\n";
        return 1;
    }

    std::cout << "\n========================================\n";
    std::cout << "完成！\n";
    std::cout << "  输出 OBJ: " << outputFile << "\n";
    if (useInterferenceCheck && allPaths.size() >= 2) {
        std::cout << "  干涉报告: " << reportFile << "\n";
        if (interferenceResult.interferencePoints.empty()) {
            std::cout << "  ✓ 所有路径之间无干涉\n";
        } else {
            std::cout << "  ⚠ 发现 " << interferenceResult.interferencePoints.size()
                      << " 个干涉点，已用红色球体标记\n";
        }
    }
    std::cout << "========================================\n";

    return 0;
}
