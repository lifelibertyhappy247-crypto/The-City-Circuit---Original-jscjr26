#pragma once

#include "Commandpilotaui/core/types.hpp"
#include "Commandpilotaui/collision/avoidance.hpp"
#include "Commandpilotaui/parallel/executor.hpp"
#include <memory>
#include <vector>

namespace Commandpilotaui::core {

/**
 * Main pilot interface - unified API for the entire system
 */
class Pilot {
public:
    explicit Pilot(const PilotConfig& config = PilotConfig());
    ~Pilot();
    
    // Configuration
    const PilotConfig& config() const { return config_; }
    void reconfigure(const PilotConfig& config);
    
    // Obstacle management
    void add_obstacle(size_t id, const Vector& position, 
                      const Vector& velocity, Scalar radius);
    void remove_obstacle(size_t id);
    void update_obstacle(size_t id, const Vector& position, const Vector& velocity);
    
    // Safety checks
    bool is_safe(const Vector& position, Scalar radius) const;
    bool is_trajectory_safe(const Vector& position, const Vector& velocity,
                            Scalar lookahead_time) const;
    
    // Get recommended velocity to avoid collisions
    Vector get_safe_velocity(const Vector& position, const Vector& desired_velocity,
                             Scalar time_delta);
    
    // Trajectory planning
    std::vector<Vector> plan_trajectory(const Vector& start, const Vector& goal,
                                        Scalar step_size = 0.1);
    
    // Batch operations (parallel)
    std::vector<Vector> get_safe_velocities(
        const std::vector<Vector>& positions,
        const std::vector<Vector>& desired_velocities,
        Scalar time_delta);
    
private:
    PilotConfig config_;
    std::unique_ptr<Commandpilotaui::collision::AvoidanceSystem> avoidance_system_;
    std::unique_ptr<Commandpilotaui::parallel::ParallelExecutor> executor_;
};

}  // namespace Commandpilotaui::core
