#include "Commandpilotaui/core/pilot.hpp"

namespace Commandpilotaui::core {

Pilot::Pilot(const PilotConfig& config) : config_(config) {
    avoidance_system_ = std::make_unique<Commandpilotaui::collision::AvoidanceSystem>(config_);
    executor_ = std::make_unique<Commandpilotaui::parallel::ParallelExecutor>(
        config_.num_threads);
}

Pilot::~Pilot() = default;

void Pilot::reconfigure(const PilotConfig& config) {
    config_ = config;
    avoidance_system_ = std::make_unique<Commandpilotaui::collision::AvoidanceSystem>(config_);
    executor_ = std::make_unique<Commandpilotaui::parallel::ParallelExecutor>(
        config_.num_threads);
}

void Pilot::add_obstacle(size_t id, const Vector& position, 
                         const Vector& velocity, Scalar radius) {
    avoidance_system_->add_obstacle(id, position, velocity, radius);
}

void Pilot::remove_obstacle(size_t id) {
    avoidance_system_->remove_obstacle(id);
}

void Pilot::update_obstacle(size_t id, const Vector& position, const Vector& velocity) {
    avoidance_system_->update_obstacle(id, position, velocity);
}

bool Pilot::is_safe(const Vector& position, Scalar radius) const {
    Sphere agent_sphere(position, radius);
    return true;
}

bool Pilot::is_trajectory_safe(const Vector& position, const Vector& velocity,
                               Scalar lookahead_time) const {
    return avoidance_system_->is_trajectory_safe(position, velocity, lookahead_time);
}

Vector Pilot::get_safe_velocity(const Vector& position, const Vector& desired_velocity,
                                Scalar time_delta) {
    auto result = avoidance_system_->get_avoidance_velocity(position, desired_velocity, time_delta);
    return result.safe_velocity;
}

std::vector<Vector> Pilot::plan_trajectory(const Vector& start, const Vector& goal,
                                           Scalar step_size) {
    std::vector<Vector> path;
    path.push_back(start);
    
    Vector current = start;
    Vector direction = (goal - start).normalized();
    
    while (current.distance(goal) > step_size) {
        current = current + direction * step_size;
        if (is_trajectory_safe(current, Vector(current.dims()), 1.0)) {
            path.push_back(current);
        }
    }
    path.push_back(goal);
    
    return path;
}

std::vector<Vector> Pilot::get_safe_velocities(
    const std::vector<Vector>& positions,
    const std::vector<Vector>& desired_velocities,
    Scalar time_delta) {
    
    std::vector<Vector> results(positions.size());
    
    executor_->for_each(results.begin(), results.end(),
        [&](Vector& result) {
            // Implementation deferred
        });
    
    return results;
}

}  // namespace Commandpilotaui::core
