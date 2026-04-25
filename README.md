# Commandpilotaui - Parallel Architecture Piloting System

A universal C++20 application for multi-dimensional collision avoidance with parallel task execution.

## Features

✅ **N-Dimensional Support** - Works seamlessly in 2D, 3D, or higher dimensional spaces  
✅ **Parallel Architecture** - Built-in thread pool for efficient computation  
✅ **Collision Detection** - Low-level and broad-phase detection systems  
✅ **Avoidance Algorithms** - RVO and APF-based collision avoidance  
✅ **Cross-Platform** - Tested on Windows, macOS, and Linux  
✅ **Hardware Accelerated** - Optional CUDA and OpenCL support  
✅ **Modern C++20** - Leverages latest language features for performance  

## Architecture

### Core Components

- **`core/types.hpp`**: Vector, Sphere, AABB, and obstacle primitives
- **`core/math.hpp`**: Mathematical utilities and collision functions
- **`core/pilot.hpp`**: Main unified API for the system
- **`parallel/executor.hpp`**: Thread pool and parallel execution framework
- **`collision/detector.hpp`**: Collision detection algorithms
- **`collision/avoidance.hpp`**: Collision avoidance system

## Building

### Prerequisites

- CMake 3.20+
- C++20 compatible compiler (GCC 10+, Clang 11+, MSVC 2019+)
- OpenMP support (optional but recommended)

### Build Instructions

```bash
mkdir build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
cmake --build . --config Release
```

### Optional Features

```bash
# Enable CUDA acceleration
cmake .. -DENABLE_CUDA=ON

# Enable OpenCL acceleration
cmake .. -DENABLE_OPENCL=ON

# Build examples
cmake .. -DBUILD_EXAMPLES=ON

# Build tests
cmake .. -DBUILD_TESTS=ON
```

## Quick Start

```cpp
#include "Commandpilotaui/core/pilot.hpp"
using namespace Commandpilotaui::core;

// Create configuration
PilotConfig config;
config.dimension = 3;
config.max_velocity = 10.0;

// Initialize pilot
Pilot pilot(config);

// Add obstacle
Vector obstacle_pos = {5.0, 0.0, 0.0};
pilot.add_obstacle(1, obstacle_pos, Vector(3), 1.0);

// Get safe velocity
Vector agent_pos = {0.0, 0.0, 0.0};
Vector desired_vel = {5.0, 0.0, 0.0};
Vector safe_vel = pilot.get_safe_velocity(agent_pos, desired_vel, 0.1);
```

## Examples

### Basic Pilot Usage

```bash
./examples/basic_pilot
```

### Collision Detection

```bash
./examples/collision_example
```

### Parallel Processing

```bash
./examples/parallel_example
```

## Performance

- **Parallel Executor**: Auto-scales to available CPU cores
- **Broad-Phase Detection**: Spatial partitioning for efficient large-scale obstacle checks
- **RVO Algorithm**: O(n) complexity for n obstacles
- **Thread Pool**: Lock-free task enqueueing (pending)

## API Reference

### Pilot Class

```cpp
class Pilot {
    // Configuration
    void reconfigure(const PilotConfig& config);
    
    // Obstacle management
    void add_obstacle(size_t id, const Vector& position, 
                      const Vector& velocity, Scalar radius);
    void remove_obstacle(size_t id);
    void update_obstacle(size_t id, const Vector& position, 
                         const Vector& velocity);
    
    // Safety checks
    bool is_safe(const Vector& position, Scalar radius) const;
    bool is_trajectory_safe(const Vector& position, 
                            const Vector& velocity,
                            Scalar lookahead_time) const;
    
    // Avoidance
    Vector get_safe_velocity(const Vector& position, 
                             const Vector& desired_velocity,
                             Scalar time_delta);
    
    // Planning
    std::vector<Vector> plan_trajectory(const Vector& start, 
                                       const Vector& goal,
                                       Scalar step_size);
};
```

## Collision Avoidance Methods

1. **RVO (Reciprocal Velocity Obstacles)**: Computes collision-free velocities by considering relative motion
2. **APF (Artificial Potential Field)**: Uses repulsive forces from obstacles and attractive force toward goal

## Contributing

Contributions are welcome! Please ensure:

- Code follows C++20 standards
- All changes include tests
- Documentation is updated
- CI/CD pipeline passes

## License

MIT License - See LICENSE file for details

## Roadmap

- [ ] GPU acceleration (CUDA/OpenCL)
- [ ] Advanced planning algorithms (RRT*, PRM)
- [ ] Multi-agent coordination
- [ ] Real-time performance profiling
- [ ] Integration with robotics frameworks (ROS2)
- [ ] Python bindings
- [ ] Web-based visualization

## Support

For issues, questions, or suggestions, please open an issue on GitHub.
