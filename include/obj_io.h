#pragma once

#include "math3d.h"
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <iostream>
#include <map>

struct ObjModel {
    std::vector<Vec3> vertices;
    std::vector<Vec3> normals;
    std::vector<std::tuple<int, int, int>> faces;

    void clear() {
        vertices.clear();
        normals.clear();
        faces.clear();
    }

    std::vector<Triangle> getTriangles() const {
        std::vector<Triangle> tris;
        for (const auto& face : faces) {
            int i0 = std::get<0>(face) - 1;
            int i1 = std::get<1>(face) - 1;
            int i2 = std::get<2>(face) - 1;
            if (i0 >= 0 && i0 < (int)vertices.size() &&
                i1 >= 0 && i1 < (int)vertices.size() &&
                i2 >= 0 && i2 < (int)vertices.size()) {
                tris.emplace_back(vertices[i0], vertices[i1], vertices[i2]);
            }
        }
        return tris;
    }
};

class ObjIO {
public:
    static bool load(const std::string& filename, ObjModel& model) {
        std::ifstream file(filename);
        if (!file.is_open()) {
            std::cerr << "Error: Cannot open file " << filename << std::endl;
            return false;
        }

        model.clear();
        std::string line;

        while (std::getline(file, line)) {
            std::istringstream iss(line);
            std::string type;
            iss >> type;

            if (type == "v") {
                double x, y, z;
                iss >> x >> y >> z;
                model.vertices.emplace_back(x, y, z);
            } else if (type == "vn") {
                double x, y, z;
                iss >> x >> y >> z;
                model.normals.emplace_back(x, y, z);
            } else if (type == "f") {
                std::vector<int> vIndices;
                std::string token;
                while (iss >> token) {
                    std::replace(token.begin(), token.end(), '/', ' ');
                    std::istringstream tiss(token);
                    int vi, ti = 0, ni = 0;
                    tiss >> vi;
                    if (tiss.peek() == ' ') tiss.ignore();
                    if (!(tiss >> ti)) ti = 0;
                    if (tiss.peek() == ' ') tiss.ignore();
                    if (!(tiss >> ni)) ni = 0;
                    vIndices.push_back(vi);
                }
                for (size_t i = 1; i + 1 < vIndices.size(); ++i) {
                    model.faces.emplace_back(vIndices[0], vIndices[i], vIndices[i + 1]);
                }
            }
        }

        file.close();
        std::cout << "Loaded OBJ: " << model.vertices.size() << " vertices, "
                  << model.faces.size() << " faces" << std::endl;
        return true;
    }

    static bool save(const std::string& filename, const std::vector<ObjModel>& models) {
        std::ofstream file(filename);
        if (!file.is_open()) {
            std::cerr << "Error: Cannot write to file " << filename << std::endl;
            return false;
        }

        file << "# Wiring Path Tool Output\n";
        file << "mtllib default.mtl\n";

        int vertexOffset = 0;
        int normalOffset = 0;

        for (size_t mIdx = 0; mIdx < models.size(); ++mIdx) {
            const auto& model = models[mIdx];
            file << "o object_" << mIdx << "\n";

            if (mIdx > 0) {
                file << "usemtl wire_red\n";
            }

            for (const auto& v : model.vertices) {
                file << "v " << v.x << " " << v.y << " " << v.z << "\n";
            }
            for (const auto& n : model.normals) {
                file << "vn " << n.x << " " << n.y << " " << n.z << "\n";
            }
            for (const auto& face : model.faces) {
                int i0 = std::get<0>(face) + vertexOffset;
                int i1 = std::get<1>(face) + vertexOffset;
                int i2 = std::get<2>(face) + vertexOffset;
                file << "f " << i0 << "//" << (i0 > 0 ? i0 : 1) << " "
                     << i1 << "//" << (i1 > 0 ? i1 : 1) << " "
                     << i2 << "//" << (i2 > 0 ? i2 : 1) << "\n";
            }

            vertexOffset += (int)model.vertices.size();
            normalOffset += (int)model.normals.size();
        }

        file.close();
        std::cout << "Saved OBJ to " << filename << std::endl;
        return true;
    }
};
