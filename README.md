# Path Smoothing and Trajectory Control in 2D Space

This repository contains a full ROS 2 (Jazzy) package that implements path smoothing, time-parameterized trajectory generation, and a trajectory tracking Pure Pursuit controller with Artificial Potential Field (APF) obstacle avoidance (Extra Credit) on a simulated differential drive robot.

## Features & Deliverables

1. **Path Smoothing**: A B-Spline based path smoother converts discrete, sparse waypoints into a highly sampled semantic curve.
2. **Trajectory Generation**: Computes a time-parameterized profile generating continuous sequence of states with a configurable trapezoidal or constant velocity profile.
3. **Trajectory Tracking Controller**: Implementation of the Pure Pursuit control law combined with an Artificial Potential Field (APF) applied purely in Python for real-time `cmd_vel` output.
4. **Extra Credit (Obstacle Avoidance)**: The APF algorithm dynamically overrides pure pursuit steering arrays to repel the robot from known obstacles without crashing.
5. **Architectural Separation**: The core mathematical libraries (`core/`) are decoupled entirely from ROS 2 to ensure maximum testability.
6. **Built-in Simulation & Visualization**: Comes packed with a Python kinematic simulator and visualization tools for RViz2. No hefty Gazebo dependencies needed.

## Directory Structure

```text
robotics_ws/
└── src/
    └── path_tracking/
        ├── launch/                  # Launch files for ROS 2 execution
        ├── path_tracking/
        │   ├── core/                # Core algorithms (No ROS dependency)
        │   │   ├── pure_pursuit.py
        │   │   ├── spline_smoother.py
        │   │   └── trajectory_generator.py
        │   ├── controller_node.py   # Subscribes to /odom, publishes /cmd_vel
        │   ├── simulator_node.py    # Integrates /cmd_vel, publishes /odom and TF
        │   ├── trajectory_node.py   # Publishes waypoints and trajectory params
        │   └── visualization_node.py# Renders markers to RViz2
        ├── rviz/                    # RViz configuration parameters
        └── test/                    # Full pytest suite isolating mathematical logic
```

## Setup & Execution

### Prerequisites
- ROS 2 Jazzy (or Humble/Iron, though tested dynamically on Jazzy API).
- Python 3.x
- `scipy`, `numpy`, and `pytest` PIP packages.

```bash
pip install scipy numpy pytest
```

### Build

```bash
cd robotics_ws
colcon build --symlink-install
```

### Run Tests
```bash
source install/setup.bash
pytest src/path_tracking/test/
```

### Run Simulation
This brings up the ROS 2 environment with RViz visualization, mathematical trajectory planners, the control loop, and simulation nodes.
```bash
source install/setup.bash
ros2 launch path_tracking simulation.launch.py
```

## Documentation & Explanations

### Architecture & Design Choices
- The system strictly adheres to the **Model-View-Controller (MVC) decoupling paradigm** with the mathematical logic fully stateless, completely bypassing standard ROS structures. This architecture fundamentally ensures high maintainability and test coverage without spinning up ROS environments simply to test Spline curve equations.
- A **Single Launch Pattern** is utilized to orchestrate the pipeline: Waypoints (global plan) -> Smoother/Traj Generator -> JSON Parameterized String -> Controller Node. 

### Obstacle Avoidance (Extra Credit)
- An **Artificial Potential Field (APF)** algorithm was adopted specifically in `pure_pursuit.py`.
- While traversing a trajectory, if an obstacle marker emits a euclidean distance below the configured radius of influence, a repulsive force scaling inversely relative to the collision distance applies a modified corrective heading to the baseline pure-pursuit steering output.

### Deployment to a Real Robot
Transferring this package to a physical robot (e.g., TurtleBot3) requires practically zero modifications to the core logic. 
1. **Disable Simulator**: Remove `simulator_node` from `simulation.launch.py`.
2. **Remap Odometry**: Subscribe the `controller_node` to the physical robot's SLAM or raw wheel odometry stream instead of the artificial `/odom`.
3. **Execute**: The physical robot subscribes to the highly standardized `cmd_vel` parameter space identically to the simulated variant.

### AI Tools Utilized
Agentic code generations mechanisms, namely Deepmind tools operating autonomously via shell executions, parsed the prompt requirements recursively. It generated structured plans, established node boilerplates, decoupled code constraints, integrated complex APF mathematical operations natively, and ran sequential verification commands seamlessly using an internal bash terminal.
