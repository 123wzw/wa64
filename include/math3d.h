#pragma once

#include <cmath>
#include <array>
#include <vector>
#include <algorithm>
#include <iostream>

struct Vec3 {
    double x, y, z;

    Vec3() : x(0), y(0), z(0) {}
    Vec3(double x, double y, double z) : x(x), y(y), z(z) {}

    Vec3 operator+(const Vec3& v) const { return Vec3(x + v.x, y + v.y, z + v.z); }
    Vec3 operator-(const Vec3& v) const { return Vec3(x - v.x, y - v.y, z - v.z); }
    Vec3 operator*(double s) const { return Vec3(x * s, y * s, z * s); }
    Vec3 operator/(double s) const { return Vec3(x / s, y / s, z / s); }
    Vec3& operator+=(const Vec3& v) { x += v.x; y += v.y; z += v.z; return *this; }
    Vec3& operator-=(const Vec3& v) { x -= v.x; y -= v.y; z -= v.z; return *this; }
    Vec3& operator*=(double s) { x *= s; y *= s; z *= s; return *this; }
    Vec3 operator-() const { return Vec3(-x, -y, -z); }

    double dot(const Vec3& v) const { return x * v.x + y * v.y + z * v.z; }
    Vec3 cross(const Vec3& v) const {
        return Vec3(
            y * v.z - z * v.y,
            z * v.x - x * v.z,
            x * v.y - y * v.x
        );
    }
    double lengthSq() const { return dot(*this); }
    double length() const { return std::sqrt(lengthSq()); }
    Vec3 normalized() const {
        double len = length();
        return len > 1e-10 ? *this / len : Vec3();
    }

    static double distance(const Vec3& a, const Vec3& b) { return (a - b).length(); }
    static double distanceSq(const Vec3& a, const Vec3& b) { return (a - b).lengthSq(); }
};

inline Vec3 operator*(double s, const Vec3& v) { return v * s; }

struct Triangle {
    Vec3 a, b, c;
    Vec3 normal;

    Triangle() {}
    Triangle(const Vec3& a, const Vec3& b, const Vec3& c) : a(a), b(b), c(c) {
        normal = (b - a).cross(c - a).normalized();
    }

    Vec3 centroid() const { return (a + b + c) / 3.0; }
};

struct BBox {
    Vec3 min, max;

    BBox() : min(1e20, 1e20, 1e20), max(-1e20, -1e20, -1e20) {}
    BBox(const Vec3& min, const Vec3& max) : min(min), max(max) {}

    void expand(const Vec3& p) {
        min.x = std::min(min.x, p.x);
        min.y = std::min(min.y, p.y);
        min.z = std::min(min.z, p.z);
        max.x = std::max(max.x, p.x);
        max.y = std::max(max.y, p.y);
        max.z = std::max(max.z, p.z);
    }
    void expand(const BBox& b) {
        expand(b.min);
        expand(b.max);
    }
    Vec3 size() const { return max - min; }
    Vec3 center() const { return (min + max) / 2.0; }
    bool contains(const Vec3& p) const {
        return p.x >= min.x && p.x <= max.x &&
               p.y >= min.y && p.y <= max.y &&
               p.z >= min.z && p.z <= max.z;
    }
};

struct Ray {
    Vec3 origin;
    Vec3 direction;

    Ray() {}
    Ray(const Vec3& o, const Vec3& d) : origin(o), direction(d.normalized()) {}
};

class GeometricAlgebra {
public:
    struct Motor {
        std::array<double, 8> data;
        Motor() { data.fill(0); data[0] = 1.0; }
    };

    static Motor translator(const Vec3& v) {
        Motor m;
        m.data[4] = -v.x * 0.5;
        m.data[5] = -v.y * 0.5;
        m.data[6] = -v.z * 0.5;
        return m;
    }

    static Vec3 applyMotor(const Motor& m, const Vec3& p) {
        Vec3 t(-2.0 * m.data[4], -2.0 * m.data[5], -2.0 * m.data[6]);
        return p + t;
    }

    static double shortestDistance(const Vec3& p, const Triangle& tri) {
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

        Vec3 closest = tri.a + s * edge0 + t * edge1;
        return (closest - p).length();
    }
};

inline std::ostream& operator<<(std::ostream& os, const Vec3& v) {
    os << "(" << v.x << ", " << v.y << ", " << v.z << ")";
    return os;
}
