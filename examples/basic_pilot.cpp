#include "Commandpilotaui/core/pilot.hpp"
#include <iostream>

using namespace Commandpilotaui::core;

int main() {
    PilotConfig config;
    config.dimension = 3;
    config.max_velocity = 15.0;
    config.max_acceleration = 10.0;
    config.collision_safety_margin = 1.0;
    config.planning_horizon = 5.0;
    
    Pilot pilot(config);
    
    Vector agent_pos = {0.0, 0.0, 0.0};
    Vector desired_vel = {5.0, 0.0, 0.0};
    
    Vector obstacle_pos = {10.0, 0.0, 0.0};
    Vector obstacle_vel = {0.0, 0.0, 0.0};
    pilot.add_obstacle(1, obstacle_pos, obstacle_vel, 2.0);
    
    Vector safe_vel = pilot.get_safe_velocity(agent_pos, desired_vel, 0.1);
    
    std::cout << "Agent position: (" 
              << agent_pos[0] << ", " << agent_pos[1] << ", " << agent_pos[2] << ")" << std::endl;
    std::cout << "Desired velocity: (" 
              << desired_vel[0] << ", " << desired_vel[1] << ", " << desired_vel[2] << ")" << std::endl;
    std::cout << "Safe velocity: (" 
              << safe_vel[0] << ", " << safe_vel[1] << ", " << safe_vel[2] << ")" << std::endl;
    
    return 0;
}
