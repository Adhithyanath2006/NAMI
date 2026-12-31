# NAMI Robot Simulation

ROS 2 Humble package for Gazebo Classic simulation with `gazebo_ros2_control`, a joint-state broadcaster, a position trajectory controller, and RViz2.

```bash
ros2 launch nami_robot_simulation simulation.launch.py
```

All 51 movable joints are exposed to the trajectory controller. Mass and inertia values in the source URDF are simulation estimates and need physical measurement for validated dynamics.
