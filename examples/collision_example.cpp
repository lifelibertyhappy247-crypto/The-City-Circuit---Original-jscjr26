#include "Commandpilotaui/collision/detector.hpp"
#include <iostream>

using namespace Commandpilotaui::collision;
using namespace Commandpilotaui::core;

int main() {
    Vector center1 = {0.0, 0.0, 0.0};
    Sphere sphere1(center1, 1.0);
    
    Vector center2 = {1.5, 0.0, 0.0};
    Sphere sphere2(center2, 1.0);
    
    bool collision = CollisionDetector::sphere_sphere(sphere1, sphere2);
    std::cout << "Sphere-Sphere Collision: " << (collision ? "YES" : "NO") << std::endl;
    
    bool safe_collision = CollisionDetector::sphere_sphere(sphere1, sphere2, 0.5);
    std::cout << "Sphere-Sphere Collision (with margin): " << (safe_collision ? "YES" : "NO") << std::endl;
    
    Vector aabb_min = {2.0, -1.0, -1.0};
    Vector aabb_max = {4.0, 1.0, 1.0};
    AABB box(aabb_min, aabb_max);
    
    bool sphere_aabb_collision = CollisionDetector::sphere_aabb(sphere1, box);
    std::cout << "Sphere-AABB Collision: " << (sphere_aabb_collision ? "YES" : "NO") << std::endl;
    
    return 0;
}
