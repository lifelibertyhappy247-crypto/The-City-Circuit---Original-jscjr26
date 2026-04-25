#include "Commandpilotaui/core/types.hpp"
#include <cmath>
#include <algorithm>

namespace Commandpilotaui::core {

// Vector operations
Vector Vector::operator+(const Vector& other) const {
    if (dims() != other.dims())
        throw std::runtime_error("Vector dimension mismatch in addition");
    Vector result = *this;
    result += other;
    return result;
}

Vector Vector::operator-(const Vector& other) const {
    if (dims() != other.dims())
        throw std::runtime_error("Vector dimension mismatch in subtraction");
    Vector result = *this;
    result -= other;
    return result;
}

Vector Vector::operator*(Scalar scalar) const {
    Vector result = *this;
    result *= scalar;
    return result;
}

Vector Vector::operator/(Scalar scalar) const {
    if (std::abs(scalar) < 1e-15)
        throw std::runtime_error("Division by zero");
    Vector result = *this;
    result /= scalar;
    return result;
}

Vector& Vector::operator+=(const Vector& other) {
    if (dims() != other.dims())
        throw std::runtime_error("Vector dimension mismatch");
    for (size_t i = 0; i < dims(); ++i)
        data[i] += other.data[i];
    return *this;
}

Vector& Vector::operator-=(const Vector& other) {
    if (dims() != other.dims())
        throw std::runtime_error("Vector dimension mismatch");
    for (size_t i = 0; i < dims(); ++i)
        data[i] -= other.data[i];
    return *this;
}

Vector& Vector::operator*=(Scalar scalar) {
    for (auto& x : data)
        x *= scalar;
    return *this;
}

Vector& Vector::operator/=(Scalar scalar) {
    if (std::abs(scalar) < 1e-15)
        throw std::runtime_error("Division by zero");
    for (auto& x : data)
        x /= scalar;
    return *this;
}

Scalar Vector::dot(const Vector& other) const {
    if (dims() != other.dims())
        throw std::runtime_error("Vector dimension mismatch in dot product");
    Scalar result = 0.0;
    for (size_t i = 0; i < dims(); ++i)
        result += data[i] * other.data[i];
    return result;
}

Vector Vector::cross(const Vector& other) const {
    if (dims() != 3 || other.dims() != 3)
        throw std::runtime_error("Cross product only defined for 3D vectors");
    Vector result(3);
    result[0] = data[1] * other.data[2] - data[2] * other.data[1];
    result[1] = data[2] * other.data[0] - data[0] * other.data[2];
    result[2] = data[0] * other.data[1] - data[1] * other.data[0];
    return result;
}

Scalar Vector::magnitude() const {
    return std::sqrt(dot(*this));
}

Vector Vector::normalized() const {
    Scalar mag = magnitude();
    if (std::abs(mag) < 1e-15)
        throw std::runtime_error("Cannot normalize zero vector");
    return *this / mag;
}

void Vector::normalize() {
    Scalar mag = magnitude();
    if (std::abs(mag) < 1e-15)
        throw std::runtime_error("Cannot normalize zero vector");
    *this /= mag;
}

Scalar Vector::distance(const Vector& other) const {
    return (*this - other).magnitude();
}

bool Vector::operator==(const Vector& other) const {
    if (dims() != other.dims()) return false;
    for (size_t i = 0; i < dims(); ++i)
        if (std::abs(data[i] - other.data[i]) > 1e-15)
            return false;
    return true;
}

bool Vector::operator!=(const Vector& other) const {
    return !(*this == other);
}

// Sphere operations
bool Sphere::contains(const Vector& point) const {
    return center.distance(point) <= radius;
}

Scalar Sphere::distance_to(const Vector& point) const {
    Scalar d = center.distance(point);
    return d - radius;
}

// AABB operations
Vector AABB::center() const {
    return (min_corner + max_corner) / 2.0;
}

Vector AABB::extents() const {
    return (max_corner - min_corner) / 2.0;
}

bool AABB::contains(const Vector& point) const {
    if (min_corner.dims() != point.dims() || max_corner.dims() != point.dims())
        return false;
    for (size_t i = 0; i < point.dims(); ++i) {
        if (point[i] < min_corner[i] || point[i] > max_corner[i])
            return false;
    }
    return true;
}

bool AABB::intersects(const AABB& other) const {
    if (min_corner.dims() != other.min_corner.dims())
        return false;
    for (size_t i = 0; i < min_corner.dims(); ++i) {
        if (max_corner[i] < other.min_corner[i] || min_corner[i] > other.max_corner[i])
            return false;
    }
    return true;
}

Scalar AABB::distance_to(const Vector& point) const {
    Scalar dist_sq = 0.0;
    for (size_t i = 0; i < point.dims(); ++i) {
        if (point[i] < min_corner[i])
            dist_sq += (point[i] - min_corner[i]) * (point[i] - min_corner[i]);
        else if (point[i] > max_corner[i])
            dist_sq += (point[i] - max_corner[i]) * (point[i] - max_corner[i]);
    }
    return std::sqrt(dist_sq);
}

// Obstacle operations
Vector Obstacle::predict_position(Scalar time_delta) const {
    return position + velocity * time_delta;
}

}  // namespace Commandpilotaui::core
