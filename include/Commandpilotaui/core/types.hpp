#pragma once

#include <vector>
#include <array>
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <memory>

namespace Commandpilotaui::core {

using Scalar = double;
using Dimension = size_t;

/**
 * N-dimensional vector with full arithmetic support
 */
class Vector {
public:
    explicit Vector(Dimension dims = 3) : data(dims, 0.0) {}
    Vector(const std::vector<Scalar>& values) : data(values) {}
    Vector(std::initializer_list<Scalar> init) : data(init) {}
    
    Dimension dims() const { return data.size(); }
    Scalar& operator[](Dimension i) { return data[i]; }
    const Scalar& operator[](Dimension i) const { return data[i]; }
    
    Vector operator+(const Vector& other) const;
    Vector operator-(const Vector& other) const;
    Vector operator*(Scalar scalar) const;
    Vector operator/(Scalar scalar) const;
    Vector& operator+=(const Vector& other);
    Vector& operator-=(const Vector& other);
    Vector& operator*=(Scalar scalar);
    Vector& operator/=(Scalar scalar);
    
    Scalar dot(const Vector& other) const;
    Vector cross(const Vector& other) const;  // 3D only
    Scalar magnitude() const;
    Vector normalized() const;
    void normalize();
    Scalar distance(const Vector& other) const;
    
    bool operator==(const Vector& other) const;
    bool operator!=(const Vector& other) const;
    
    std::vector<Scalar>& raw() { return data; }
    const std::vector<Scalar>& raw() const { return data; }
    
private:
    std::vector<Scalar> data;
};

/**
 * Sphere collision primitive in N-dimensional space
 */
class Sphere {
public:
    Sphere() = default;
    Sphere(const Vector& center, Scalar radius) 
        : center(center), radius(radius) {}
    
    Vector center;
    Scalar radius = 0.0;
    
    bool contains(const Vector& point) const;
    Scalar distance_to(const Vector& point) const;
};

/**
 * Axis-Aligned Bounding Box for N-dimensional space
 */
class AABB {
public:
    AABB() = default;
    AABB(const Vector& min_corner, const Vector& max_corner) 
        : min_corner(min_corner), max_corner(max_corner) {}
    
    Vector min_corner;
    Vector max_corner;
    
    Vector center() const;
    Vector extents() const;
    bool contains(const Vector& point) const;
    bool intersects(const AABB& other) const;
    Scalar distance_to(const Vector& point) const;
};

/**
 * Dynamic obstacle representation
 */
class Obstacle {
public:
    explicit Obstacle(size_t id) : id(id) {}
    
    size_t id;
    Vector position;
    Vector velocity;
    Sphere bounds;
    Scalar safety_margin = 0.1;
    
    Vector predict_position(Scalar time_delta) const;
};

/**
 * Configuration for pilot system
 */
struct PilotConfig {
    Dimension dimension = 3;
    Scalar max_velocity = 10.0;
    Scalar max_acceleration = 5.0;
    Scalar collision_safety_margin = 0.5;
    size_t num_threads = 0;  // 0 = auto-detect
    Scalar planning_horizon = 5.0;  // seconds
    bool use_parallel_detection = true;
    bool use_broad_phase = true;
};

}  // namespace Commandpilotaui::core
