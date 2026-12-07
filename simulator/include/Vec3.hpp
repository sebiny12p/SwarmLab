#pragma once

#include <cmath>
#include <iostream>
#include "raylib.h"

namespace swarm {

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    constexpr Vec3() = default;
    constexpr Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    // Raylib Vector3 conversion
    Vec3(const Vector3& v) : x(v.x), y(v.y), z(v.z) {}
    operator Vector3() const { return Vector3{x, y, z}; }

    // Arithmetic operators
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(float s) const { return (s != 0.0f) ? Vec3{x / s, y / s, z / s} : Vec3{}; }
    Vec3 operator-() const { return {-x, -y, -z}; }

    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
    Vec3& operator/=(float s) { if (s != 0.0f) { x /= s; y /= s; z /= s; } return *this; }

    bool operator==(const Vec3& o) const { return x == o.x && y == o.y && z == o.z; }

    // Vector operations
    [[nodiscard]] float length_sq() const { return x * x + y * y + z * z; }
    [[nodiscard]] float length() const { return std::sqrt(length_sq()); }

    [[nodiscard]] Vec3 normalized() const {
        float len = length();
        return (len > 1e-6f) ? (*this / len) : Vec3{0.0f, 0.0f, 0.0f};
    }

    [[nodiscard]] float distance_to(const Vec3& o) const {
        return (*this - o).length();
    }

    [[nodiscard]] float distance_sq_to(const Vec3& o) const {
        return (*this - o).length_sq();
    }

    [[nodiscard]] float dot(const Vec3& o) const {
        return x * o.x + y * o.y + z * o.z;
    }

    [[nodiscard]] Vec3 cross(const Vec3& o) const {
        return {
            y * o.z - z * o.y,
            z * o.x - x * o.z,
            x * o.y - y * o.x
        };
    }

    [[nodiscard]] Vec3 clamped(float max_len) const {
        float len_sq = length_sq();
        if (len_sq > max_len * max_len && len_sq > 1e-6f) {
            return normalized() * max_len;
        }
        return *this;
    }

    // Horizontal (XZ plane) distance (useful for cylindrical/conical wake queries)
    [[nodiscard]] float horizontal_dist_to(const Vec3& o) const {
        float dx = x - o.x;
        float dz = z - o.z;
        return std::sqrt(dx * dx + dz * dz);
    }
};

inline Vec3 operator*(float s, const Vec3& v) {
    return v * s;
}

// Unit Quaternion (qw, qx, qy, qz) for 6-DOF rigid-body attitude representation
struct Quat {
    float w = 1.0f;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    constexpr Quat() = default;
    constexpr Quat(float w_, float x_, float y_, float z_) : w(w_), x(x_), y(y_), z(z_) {}

    [[nodiscard]] Quat normalized() const {
        float n = std::sqrt(w * w + x * x + y * y + z * z);
        if (n < 1e-6f) return Quat{1.0f, 0.0f, 0.0f, 0.0f};
        return Quat{w / n, x / n, y / n, z / n};
    }

    // Hamilton product
    [[nodiscard]] Quat operator*(const Quat& o) const {
        return Quat{
            w * o.w - x * o.x - y * o.y - z * o.z,
            w * o.x + x * o.w + y * o.z - z * o.y,
            w * o.y - x * o.z + y * o.w + z * o.x,
            w * o.z + x * o.y - y * o.x + z * o.w
        };
    }

    // Rotate 3D vector by quaternion: q * v * q^-1
    [[nodiscard]] Vec3 rotate(const Vec3& v) const {
        Vec3 u{x, y, z};
        float s = w;
        return u * (2.0f * u.dot(v)) + v * (s * s - u.length_sq()) + u.cross(v) * (2.0f * s);
    }

    // Construct from Roll (X), Pitch (Z), Yaw (Y-up) in radians
    static Quat from_euler(float roll_rad, float pitch_rad, float yaw_rad) {
        float cr = std::cos(roll_rad * 0.5f);
        float sr = std::sin(roll_rad * 0.5f);
        float cp = std::cos(pitch_rad * 0.5f);
        float sp = std::sin(pitch_rad * 0.5f);
        float cy = std::cos(yaw_rad * 0.5f);
        float sy = std::sin(yaw_rad * 0.5f);

        return Quat{
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy
        }.normalized();
    }

    // Convert quaternion to Euler angles (roll, pitch, yaw in degrees)
    [[nodiscard]] Vec3 to_euler_deg() const {
        constexpr float kRadToDeg = 57.2957795f;
        // Roll (x-axis)
        float sinr_cosp = 2.0f * (w * x + y * z);
        float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
        float roll = std::atan2(sinr_cosp, cosr_cosp);

        // Pitch (y-axis)
        float sinp = 2.0f * (w * y - z * x);
        float pitch = (std::abs(sinp) >= 1.0f) ? std::copysign(1.5707963f, sinp) : std::asin(sinp);

        // Yaw (z-axis)
        float siny_cosp = 2.0f * (w * z + x * y);
        float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
        float yaw = std::atan2(siny_cosp, cosy_cosp);

        return Vec3{roll * kRadToDeg, pitch * kRadToDeg, yaw * kRadToDeg};
    }
};

} // namespace swarm
