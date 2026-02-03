# Crazyflie Mapping Demo

This repository contains the workspaces and code for the Crazyflie mapping demonstration.

## Project Structure

The repository is organized into the following workspaces:

### `ros2_ws`
This is the main ROS 2 workspace containing the core packages for the project:
*   **`crazyflie_ros2_multiranger`**: logic for multi-ranger mapping.
*   **`crazyswarm2`**: The Crazyswarm2 stack for managing Crazyflies.
*   **`ros_gz_crazyflie`**: ROS 2 - Gazebo bridge and simulation utilities.

### `simulation_ws`
This workspace is dedicated to simulation environments and configurations:
*   **`crazyflie-simulation`**: Simulation specific packages and resources.

## Demo Results

### Simulation
![Simulation Preview](media/simulation_preview.jpg)

### Comparison: Virtual vs Real
| RViz Visualization | Floor Plan |
| :---: | :---: |
| ![RViz](media/rviz_result.jpg) | ![Floor Plan](media/floor_plan.jpg) |

## Features & Usage

This project features custom scripts developed from scratch to enable autonomous capabilities on the Crazyflie using only the Multiranger deck (4 laser sensors).

### 1. Particle Filter SLAM
**Source**: [`slam.py`](ros2_ws/src/crazyflie_ros2_multiranger/crazyflie_ros2_multiranger_wall_following/crazyflie_ros2_multiranger_wall_following/slam.py)
A lightweight FastSLAM implementation.
*   **Features**: Custom motion/sensor models and Bresenham raytracing for map updates.
*   **Why**: Removes dependency on heavy external SLAM packages.

### 2. Simple Mapper
**Source**: [`simple_mapper_multiranger.py`](ros2_ws/src/crazyflie_ros2_multiranger/crazyflie_ros2_multiranger_simple_mapper/crazyflie_ros2_multiranger_simple_mapper/simple_mapper_multiranger.py)
A basic mapping node that builds an occupancy grid from raw odometry and laser scans.
*   **Logic**: Direct projection of laser points into a grid without particle filtering.
*   **Simulation**: `ros2 launch crazyflie_ros2_multiranger_bringup simple_mapper_simulation.launch.py`
*   **Real Robot**: `ros2 launch crazyflie_ros2_multiranger_bringup simple_mapper_real.launch.py`

### 3. Wall Follower
**Source**: [`wall_following_multiranger.py`](ros2_ws/src/crazyflie_ros2_multiranger/crazyflie_ros2_multiranger_wall_following/crazyflie_ros2_multiranger_wall_following/wall_following_multiranger.py)
A state-machine based autonomous controller.
*   **Logic**: Uses laser ranges to maintain a fixed distance from walls while moving forward.
*   **Simulation**: `ros2 launch crazyflie_ros2_multiranger_bringup wall_follower_mapper_simulation.launch.py`
*   **Real Robot**: `ros2 launch crazyflie_ros2_multiranger_bringup wall_follower_mapper_real.launch.py`

## Getting Started

### Prerequisites
*   ROS 2 (Humble recommended)
*   Necessary dependencies for `crazyswarm2` and `nav2`.

### Building

To build the ROS 2 workspace:

```bash
cd ros2_ws
colcon build --symlink-install
```

Source the setup file:

```bash
source install/setup.bash
```
