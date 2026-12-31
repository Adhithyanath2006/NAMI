# NAMI

NAMI is a companion-robot project containing a ROS 2 robot description, 3D model assets, STL parts, Blender source files, reference images, and a browser-based robot simulator.

![NAMI project reference board](IMAGES/00_complete_reference_board.png)

## Repository architecture

The repository is arranged by project artifact and runtime. The two ROS description folders are alternative packages, not nested dependencies.

```mermaid
flowchart TD
    NAMI["NAMI repository"]

    NAMI --> ART["Artifact/"]
    ART --> SIMHTML["Browser robot simulator"]
    ART --> DOC["Project reference"]

    NAMI --> IMAGES["IMAGES/<br/>Reference and assembly views"]
    NAMI --> FILES["files/<br/>Blender source and GLB models"]
    NAMI --> STL["robot_stl_parts/<br/>Printable part meshes"]

    NAMI --> ROS["ROS 2 descriptions"]
    ROS --> CLASSIC["companion_robot_description/<br/>Humble + Gazebo Classic + RViz2"]
    CLASSIC --> URDF["urdf/<br/>Robot model + Gazebo ros2_control"]
    CLASSIC --> ASSETS["meshes/<br/>Visual meshes + simplified collisions"]
    CLASSIC --> LAUNCH["launch/<br/>RViz and simulation entry points"]
    CLASSIC --> CONTROL["config/<br/>Joint controllers"]
    CLASSIC --> WORLD["worlds/<br/>Gazebo Classic world"]

    ROS --> ORIGINAL["companion_robot_description_urdf/<br/>Original RViz-focused variant"]
```

### Directory map

| Path | Responsibility |
| --- | --- |
| `Artifact/` | Browser simulator and project reference document. |
| `IMAGES/` | Robot views, assemblies, mechanisms, electronics, and material references. |
| `files/` | Blender scripts and source, robot modules, and assembled/exploded GLB models. |
| `robot_stl_parts/` | Printable/component STL files and parts list. |
| `companion_robot_description/` | ROS 2 Humble package for RViz2 and Gazebo Classic simulation. |
| `companion_robot_description_urdf/` | Original ROS 2 RViz-focused description package. |

### Simulation launch flow

```mermaid
flowchart LR
    LAUNCH["simulation.launch.py"] --> XACRO["Xacro: URDF + ros2_control"]
    XACRO --> RSP["robot_state_publisher"]
    XACRO --> SPAWN["Gazebo Classic spawn"]
    SPAWN --> GZCONTROL["gazebo_ros2_control"]
    GZCONTROL --> CONTROLLERS["Joint state broadcaster<br/>Joint trajectory controller"]
    RSP --> RVIZ["RViz2"]
    GZCONTROL --> RVIZ
```

## Browser simulator

Open [Artifact/Companion robot simulator.html](Artifact/Companion%20robot%20simulator.html) in a modern browser. The simulator provides a visual joint inspector and manual joint controls. Its displayed stream data is simulated.

## ROS 2 visualization and simulation

The repository includes two description variants. Both currently declare the ROS package name `companion_robot_description`, so put only one of these folders in a given colcon workspace's `src` directory:

- `companion_robot_description/` supports RViz2 and Gazebo Classic on ROS 2 Humble. It uses simplified box collisions, the URDF's existing per-link mass and inertia values, and a position trajectory controller.
- `companion_robot_description_urdf/` is the original RViz-focused package.

For the newer package, install ROS 2 Humble, Gazebo Classic, and the `gazebo_ros2_control` packages. Copy `companion_robot_description/` into a ROS 2 workspace's `src` directory, then build and launch:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select companion_robot_description
source install/setup.bash
ros2 launch companion_robot_description simulation.launch.py
```

`simulation.launch.py` starts Gazebo Classic and RViz2 together. The `joint_trajectory_controller` accepts trajectory actions for all movable joints; use `display.launch.py` for RViz2-only viewing with the joint-state GUI. The existing mass and inertia values are retained as simulation estimates and should be replaced with measured values for physically accurate simulation.

## Licensing

The ROS 2 package manifest currently identifies the package license as `Proprietary`. Public availability of this repository does not by itself grant permission to reuse or redistribute its contents.
