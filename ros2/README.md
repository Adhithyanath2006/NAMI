# ROS 2 Packages

This directory contains two independently named ROS 2 packages. Both can be copied into one colcon workspace and built together:

| Package | Purpose | Entry point |
| --- | --- | --- |
| `nami_robot_description/` | RViz2 visualization with a joint-state GUI. | `ros2 launch nami_robot_description display.launch.py` |
| `nami_robot_simulation/` | Gazebo Classic simulation, ros2_control, and RViz2. | `ros2 launch nami_robot_simulation simulation.launch.py` |

The simulation package targets ROS 2 Humble and Gazebo Classic. Each package has its own README for its launch behavior.
