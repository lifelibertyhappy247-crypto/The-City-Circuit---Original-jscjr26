#include "Commandpilotaui/collision/detector.hpp"
#include "Commandpilotaui/core/math.hpp"
#include <algorithm>
#include <cmath>

namespace Commandpilotaui::collision {

bool CollisionDetector::sphere_sphere(
    const Sphere& s1, const Sphere& s2, Scalar safety_margin) {
    Scalar distance = s1.center.distance(s2.center);
    Scalar collision_dist = s1.radius + s2.radius + safety_margin;
    return distance <= collision_dist;
}

bool CollisionDetector::sphere_aabb(
    const Sphere& sphere, const AABB& aabb, Scalar safety_margin) {
    Vector closest = Math::closest_point_on_aabb(sphere.center, aabb);
    Scalar distance = sphere.center.distance(closest);
    return distance <= (sphere.radius + safety_margin);
}

bool CollisionDetector::point_sphere(
    const Vector& point, const Sphere& sphere, Scalar safety_margin) {
    Scalar distance = point.distance(sphere.center);
    return distance <= (sphere.radius + safety_margin);
}

bool CollisionDetector::ray_sphere(
    const Vector& ray_origin, const Vector& ray_direction,
    const Sphere& sphere, Scalar& t_hit) {
    Scalar t_near, t_far;
    if (Math::ray_sphere_intersect(ray_origin, ray_direction, sphere, t_near, t_far)) {
        t_hit = (t_near >= 0) ? t_near : t_far;
        return t_hit >= 0;
    }
    return false;
}

CollisionPair CollisionDetector::sphere_sphere_contact(
    size_t id1, const Sphere& s1, const Vector& vel1,
    size_t id2, const Sphere& s2, const Vector& vel2) {
    
    CollisionPair pair;
    pair.id1 = id1;
    pair.id2 = id2;
    
    Vector delta = s2.center - s1.center;
    Scalar distance = delta.magnitude();
    pair.penetration_depth = s1.radius + s2.radius - distance;
    
    if (distance > 1e-10) {
        pair.normal = delta / distance;
    } else {
        pair.normal = Vector(s1.center.dims());
        pair.normal[0] = 1.0;
    }
    
    pair.contact_point = s1.center + pair.normal * s1.radius;
    
    Vector relative_vel = vel1 - vel2;
    pair.separation_velocity = relative_vel.dot(pair.normal);
    
    return pair;
}

BroadPhaseDetector::BroadPhaseDetector(const Vector& grid_min, const Vector& grid_max,
                                       const Vector& cell_size)
    : grid_min_(grid_min), grid_max_(grid_max), cell_size_(cell_size) {}

void BroadPhaseDetector::insert(size_t obstacle_id, const Sphere& bounds) {
    AABB aabb(bounds.center - Vector(bounds.center.dims(), bounds.radius),
              bounds.center + Vector(bounds.center.dims(), bounds.radius));
    
    obstacle_bounds_[obstacle_id] = aabb;
    
    auto cells = get_cells(aabb);
    for (auto cell : cells) {
        grid_[cell].push_back(obstacle_id);
    }
}

void BroadPhaseDetector::remove(size_t obstacle_id) {
    auto it = obstacle_bounds_.find(obstacle_id);
    if (it != obstacle_bounds_.end()) {
        auto cells = get_cells(it->second);
        for (auto cell : cells) {
            auto& vec = grid_[cell];
            vec.erase(std::remove(vec.begin(), vec.end(), obstacle_id), vec.end());
            if (vec.empty()) grid_.erase(cell);
        }
        obstacle_bounds_.erase(it);
    }
}

void BroadPhaseDetector::update(size_t obstacle_id, const Sphere& new_bounds) {
    remove(obstacle_id);
    insert(obstacle_id, new_bounds);
}

void BroadPhaseDetector::clear() {
    grid_.clear();
    obstacle_bounds_.clear();
}

std::vector<std::pair<size_t, size_t>> BroadPhaseDetector::get_potential_pairs() const {
    std::set<std::pair<size_t, size_t>> unique_pairs;
    
    for (const auto& [cell, obstacles] : grid_) {
        for (size_t i = 0; i < obstacles.size(); ++i) {
            for (size_t j = i + 1; j < obstacles.size(); ++j) {
                auto pair = std::make_pair(
                    std::min(obstacles[i], obstacles[j]),
                    std::max(obstacles[i], obstacles[j])
                );
                unique_pairs.insert(pair);
            }
        }
    }
    
    return std::vector<std::pair<size_t, size_t>>(unique_pairs.begin(), unique_pairs.end());
}

std::vector<size_t> BroadPhaseDetector::get_obstacles_in_region(const AABB& region) const {
    std::set<size_t> result_set;
    auto cells = get_cells(region);
    
    for (auto cell : cells) {
        auto it = grid_.find(cell);
        if (it != grid_.end()) {
            for (size_t id : it->second) {
                result_set.insert(id);
            }
        }
    }
    
    return std::vector<size_t>(result_set.begin(), result_set.end());
}

std::vector<std::tuple<int, int, int>> BroadPhaseDetector::get_cells(const AABB& bounds) const {
    std::vector<std::tuple<int, int, int>> cells;
    return cells;
}

}  // namespace Commandpilotaui::collision
