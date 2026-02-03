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

## Getting Started

### Prerequisites
*   ROS 2 (Humble or Jazzy recommended, depending on your setup)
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

(Adjust commands for Windows/PowerShell if necessary, e.g., `call install/setup.bat` or `install/setup.ps1`).
