#pragma once

#include <cmath>
#include <algorithm>
#include <limits>

namespace Commandpilotaui::core {

class Math {
public:
    static constexpr double EPSILON = 1e-10;
    static constexpr double PI = 3.14159265358979323846;
    
    // Comparison with epsilon
    static bool approx_equal(double a, double b, double eps = EPSILON);
    static bool approx_zero(double x, double eps = EPSILON);
    
    // Clamping and rounding
    template<typename T>
    static T clamp(T value, T min_val, T max_val) {
        return std::max(min_val, std::min(value, max_val));
    }
    
    template<typename T>
    static T lerp(T a, T b, T t) {
        return a + (b - a) * t;
    }
    
    // Geometric calculations
    static double distance_point_to_line(
        const Vector& point, const Vector& line_start, const Vector& line_end);
    
    static double distance_point_to_segment(
        const Vector& point, const Vector& seg_start, const Vector& seg_end);
    
    // Ray-sphere intersection
    static bool ray_sphere_intersect(
        const Vector& ray_origin, const Vector& ray_direction,
        const Sphere& sphere, double& t_near, double& t_far);
    
    // Sphere-sphere collision
    static bool sphere_sphere_collision(
        const Vector& c1, double r1, const Vector& c2, double r2);
    
    // AABB-AABB collision
    static bool aabb_aabb_collision(const AABB& a, const AABB& b);
    
    // Point in AABB
    static bool point_in_aabb(const Vector& point, const AABB& aabb);
    
    // Closest point on AABB to point
    static Vector closest_point_on_aabb(const Vector& point, const AABB& aabb);
};

}  // namespace Commandpilotaui::core
