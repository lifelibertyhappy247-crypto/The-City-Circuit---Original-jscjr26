#pragma once

#include "Commandpilotaui/core/types.hpp"
#include "Commandpilotaui/collision/detector.hpp"
#include <vector>
#include <map>

namespace Commandpilotaui::collision {

/**
 * Avoidance result with steering command
 */
struct AvoidanceResult {
    bool collision_detected = false;
    Vector safe_velocity;  // Recommended velocity to avoid collision
    Scalar time_to_collision = -1.0;
    std::vector<size_t> nearby_obstacle_ids;
};

/**
 * Collision avoidance system
 */
class AvoidanceSystem {
public:
    explicit AvoidanceSystem(const PilotConfig& config);
    
    // Add/remove obstacles
    void add_obstacle(size_t id, const Vector& position, 
                      const Vector& velocity, Scalar radius);
    void remove_obstacle(size_t id);
    void update_obstacle(size_t id, const Vector& position, const Vector& velocity);
    
    // Check trajectory safety
    bool is_trajectory_safe(
        const Vector& current_pos, const Vector& velocity,
        Scalar lookahead_time) const;
    
    // Get avoidance recommendation
    AvoidanceResult get_avoidance_velocity(
        const Vector& current_pos, const Vector& desired_velocity,
        Scalar time_delta);
    
    // Batch safety check for multiple trajectories (uses parallel processing)
    std::vector<bool> batch_check_trajectories(
        const std::vector<Vector>& positions,
        const std::vector<Vector>& velocities,
        Scalar lookahead_time);
    
private:
    PilotConfig config_;
    std::map<size_t, Obstacle> obstacles_;
    std::unique_ptr<BroadPhaseDetector> broad_phase_;
    
    Vector compute_avoidance_velocity_rvo(
        const Vector& current_pos, const Vector& desired_velocity) const;
    
    Vector compute_avoidance_velocity_apf(
        const Vector& current_pos, const Vector& desired_velocity) const;
};

}  // namespace Commandpilotaui::collision
