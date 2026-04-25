#pragma once

#include "Commandpilotaui/core/types.hpp"
#include <vector>
#include <utility>

namespace Commandpilotaui::collision {

using namespace Commandpilotaui::core;

/**
 * Collision pair with contact information
 */
struct CollisionPair {
    size_t id1, id2;
    Scalar penetration_depth;
    Vector contact_point;
    Vector normal;
    Scalar separation_velocity;
};

/**
 * Low-level collision detection for N-dimensional space
 */
class CollisionDetector {
public:
    // Sphere-sphere collision
    static bool sphere_sphere(
        const Sphere& s1, const Sphere& s2,
        Scalar safety_margin = 0.0);
    
    // Sphere-AABB collision
    static bool sphere_aabb(
        const Sphere& sphere, const AABB& aabb,
        Scalar safety_margin = 0.0);
    
    // Point-sphere collision
    static bool point_sphere(
        const Vector& point, const Sphere& sphere,
        Scalar safety_margin = 0.0);
    
    // Ray-sphere intersection
    static bool ray_sphere(
        const Vector& ray_origin, const Vector& ray_direction,
        const Sphere& sphere, Scalar& t_hit);
    
    // Detailed sphere-sphere contact info
    static CollisionPair sphere_sphere_contact(
        size_t id1, const Sphere& s1, const Vector& vel1,
        size_t id2, const Sphere& s2, const Vector& vel2);
};

/**
 * Broad-phase collision detection using spatial partitioning
 */
class BroadPhaseDetector {
public:
    explicit BroadPhaseDetector(const Vector& grid_min, const Vector& grid_max, 
                                const Vector& cell_size);
    
    void insert(size_t obstacle_id, const Sphere& bounds);
    void remove(size_t obstacle_id);
    void update(size_t obstacle_id, const Sphere& new_bounds);
    void clear();
    
    // Get potential collisions (broad phase)
    std::vector<std::pair<size_t, size_t>> get_potential_pairs() const;
    
    // Get obstacles in region
    std::vector<size_t> get_obstacles_in_region(const AABB& region) const;
    
private:
    Vector grid_min_, grid_max_, cell_size_;
    std::map<std::tuple<int, int, int>, std::vector<size_t>> grid_;
    std::map<size_t, AABB> obstacle_bounds_;
    
    std::vector<std::tuple<int, int, int>> get_cells(const AABB& bounds) const;
};

}  // namespace Commandpilotaui::collision
