#include "Commandpilotaui/core/math.hpp"
#include "Commandpilotaui/core/types.hpp"
#include <cmath>
#include <algorithm>

namespace Commandpilotaui::core {

bool Math::approx_equal(double a, double b, double eps) {
    return std::abs(a - b) <= eps;
}

bool Math::approx_zero(double x, double eps) {
    return std::abs(x) <= eps;
}

double Math::distance_point_to_line(
    const Vector& point, const Vector& line_start, const Vector& line_end) {
    Vector line_vec = line_end - line_start;
    Vector point_vec = point - line_start;
    double line_len_sq = line_vec.dot(line_vec);
    
    if (approx_zero(line_len_sq)) {
        return point.distance(line_start);
    }
    
    double t = point_vec.dot(line_vec) / line_len_sq;
    Vector closest = line_start + line_vec * t;
    return point.distance(closest);
}

double Math::distance_point_to_segment(
    const Vector& point, const Vector& seg_start, const Vector& seg_end) {
    Vector seg_vec = seg_end - seg_start;
    Vector point_vec = point - seg_start;
    double seg_len_sq = seg_vec.dot(seg_vec);
    
    if (approx_zero(seg_len_sq)) {
        return point.distance(seg_start);
    }
    
    double t = clamp(point_vec.dot(seg_vec) / seg_len_sq, 0.0, 1.0);
    Vector closest = seg_start + seg_vec * t;
    return point.distance(closest);
}

bool Math::ray_sphere_intersect(
    const Vector& ray_origin, const Vector& ray_direction,
    const Sphere& sphere, double& t_near, double& t_far) {
    Vector oc = ray_origin - sphere.center;
    double b = 2.0 * oc.dot(ray_direction);
    double c = oc.dot(oc) - sphere.radius * sphere.radius;
    double discriminant = b * b - 4.0 * c;
    
    if (discriminant < 0.0) return false;
    
    double sqrt_disc = std::sqrt(discriminant);
    t_near = (-b - sqrt_disc) / 2.0;
    t_far = (-b + sqrt_disc) / 2.0;
    
    return true;
}

bool Math::sphere_sphere_collision(
    const Vector& c1, double r1, const Vector& c2, double r2) {
    double dist = c1.distance(c2);
    return dist <= (r1 + r2);
}

bool Math::aabb_aabb_collision(const AABB& a, const AABB& b) {
    return a.intersects(b);
}

bool Math::point_in_aabb(const Vector& point, const AABB& aabb) {
    return aabb.contains(point);
}

Vector Math::closest_point_on_aabb(const Vector& point, const AABB& aabb) {
    Vector result = point;
    for (size_t i = 0; i < point.dims(); ++i) {
        result[i] = clamp(point[i], aabb.min_corner[i], aabb.max_corner[i]);
    }
    return result;
}

}  // namespace Commandpilotaui::core
