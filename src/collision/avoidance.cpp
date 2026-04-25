#include "Commandpilotaui/collision/avoidance.hpp"

namespace Commandpilotaui::collision {

AvoidanceSystem::AvoidanceSystem(const PilotConfig& config)
    : config_(config) {
    Vector grid_min(config.dimension, -1000.0);
    Vector grid_max(config.dimension, 1000.0);
    Vector cell_size(config.dimension, 10.0);
    broad_phase_ = std::make_unique<BroadPhaseDetector>(grid_min, grid_max, cell_size);
}

void AvoidanceSystem::add_obstacle(size_t id, const Vector& position,
                                   const Vector& velocity, Scalar radius) {
    Obstacle obs(id);
    obs.position = position;
    obs.velocity = velocity;
    obs.bounds = Sphere(position, radius);
    obstacles_[id] = obs;
    
    if (config_.use_broad_phase) {
        broad_phase_->insert(id, obs.bounds);
    }
}

void AvoidanceSystem::remove_obstacle(size_t id) {
    obstacles_.erase(id);
    if (config_.use_broad_phase) {
        broad_phase_->remove(id);
    }
}

void AvoidanceSystem::update_obstacle(size_t id, const Vector& position,
                                      const Vector& velocity) {
    auto it = obstacles_.find(id);
    if (it != obstacles_.end()) {
        it->second.position = position;
        it->second.velocity = velocity;
        it->second.bounds.center = position;
        
        if (config_.use_broad_phase) {
            broad_phase_->update(id, it->second.bounds);
        }
    }
}

bool AvoidanceSystem::is_trajectory_safe(
    const Vector& current_pos, const Vector& velocity, Scalar lookahead_time) const {
    
    Vector predicted_pos = current_pos + velocity * lookahead_time;
    Sphere safety_zone(predicted_pos, config_.collision_safety_margin);
    
    for (const auto& [id, obs] : obstacles_) {
        Vector obs_future_pos = obs.predict_position(lookahead_time);
        Sphere obs_sphere(obs_future_pos, obs.bounds.radius);
        
        if (CollisionDetector::sphere_sphere(safety_zone, obs_sphere)) {
            return false;
        }
    }
    
    return true;
}

AvoidanceResult AvoidanceSystem::get_avoidance_velocity(
    const Vector& current_pos, const Vector& desired_velocity, Scalar time_delta) {
    
    AvoidanceResult result;
    result.safe_velocity = desired_velocity;
    result.collision_detected = false;
    result.time_to_collision = -1.0;
    
    Sphere search_region(current_pos, config_.planning_horizon * 
                        desired_velocity.magnitude());
    
    for (const auto& [id, obs] : obstacles_) {
        if (CollisionDetector::point_sphere(obs.position, search_region)) {
            result.nearby_obstacle_ids.push_back(id);
            
            Vector obs_future = obs.predict_position(time_delta);
            Vector agent_future = current_pos + desired_velocity * time_delta;
            
            Scalar dist_to_obs = agent_future.distance(obs_future);
            Scalar min_dist = config_.collision_safety_margin + obs.bounds.radius;
            
            if (dist_to_obs < min_dist) {
                result.collision_detected = true;
            }
        }
    }
    
    if (result.collision_detected) {
        result.safe_velocity = compute_avoidance_velocity_rvo(current_pos, desired_velocity);
    }
    
    return result;
}

std::vector<bool> AvoidanceSystem::batch_check_trajectories(
    const std::vector<Vector>& positions,
    const std::vector<Vector>& velocities,
    Scalar lookahead_time) {
    
    std::vector<bool> results(positions.size(), true);
    
    for (size_t i = 0; i < positions.size(); ++i) {
        results[i] = is_trajectory_safe(positions[i], velocities[i], lookahead_time);
    }
    
    return results;
}

Vector AvoidanceSystem::compute_avoidance_velocity_rvo(
    const Vector& current_pos, const Vector& desired_velocity) const {
    Vector safe_vel = desired_velocity;
    
    for (const auto& [id, obs] : obstacles_) {
        Vector rel_pos = obs.position - current_pos;
        Vector rel_vel = desired_velocity - obs.velocity;
        
        Scalar dist = rel_pos.magnitude();
        Scalar min_dist = obs.bounds.radius + config_.collision_safety_margin;
        
        if (dist < min_dist && dist > 1e-10) {
            Vector avoidance = rel_pos / dist * (min_dist - dist);
            safe_vel = safe_vel + avoidance * 0.1;
        }
    }
    
    Scalar vel_mag = safe_vel.magnitude();
    if (vel_mag > config_.max_velocity) {
        safe_vel = safe_vel / vel_mag * config_.max_velocity;
    }
    
    return safe_vel;
}

Vector AvoidanceSystem::compute_avoidance_velocity_apf(
    const Vector& current_pos, const Vector& desired_velocity) const {
    Vector repulsive_force(current_pos.dims());
    
    for (const auto& [id, obs] : obstacles_) {
        Vector to_obs = obs.position - current_pos;
        Scalar dist = to_obs.magnitude();
        Scalar min_dist = obs.bounds.radius + config_.collision_safety_margin;
        
        if (dist < min_dist * 2.0 && dist > 1e-10) {
            Scalar influence = (min_dist * 2.0 - dist) / (min_dist * 2.0);
            Vector repulsion = -to_obs / dist * influence * config_.max_acceleration;
            repulsive_force = repulsive_force + repulsion;
        }
    }
    
    Vector safe_vel = desired_velocity + repulsive_force * 0.1;
    
    Scalar vel_mag = safe_vel.magnitude();
    if (vel_mag > config_.max_velocity) {
        safe_vel = safe_vel / vel_mag * config_.max_velocity;
    }
    
    return safe_vel;
}

}  // namespace Commandpilotaui::collision
