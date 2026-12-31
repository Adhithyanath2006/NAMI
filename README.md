# NAMI

NAMI is a companion-robot project containing a ROS 2 robot description, 3D model assets, STL parts, Blender source files, reference images, and a browser-based robot simulator.

![NAMI project reference board](IMAGES/00_complete_reference_board.png)

## Project contents

- `Artifact/` — companion robot simulator and project reference document.
- `IMAGES/` — robot views, assemblies, mechanisms, internal structure, electronics, and material references.
- `companion_robot_description/` — additional ROS 2 description variant with its own RViz configuration and mesh assets.
- `companion_robot_description_urdf/` — ROS 2 package with the URDF model, visual and collision meshes, and RViz launch file.
- `files/` — assembled and exploded GLB models, robot modules, Blender scripts, and source code.
- `robot_stl_parts/` — printable/component STL files and parts list.

## Browser simulator

Open [Artifact/Companion robot simulator.html](Artifact/Companion%20robot%20simulator.html) in a modern browser. The simulator provides a visual joint inspector and manual joint controls. Its displayed stream data is simulated.

## ROS 2 visualization

The ROS 2 package is in `companion_robot_description_urdf/`. From a ROS 2 environment with `colcon` installed, add the package to a workspace's `src` directory, then build and launch it:

```bash
cd ~/ros2_ws
source /opt/ros/<ros2-distro>/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select companion_robot_description
source install/setup.bash
ros2 launch companion_robot_description display.launch.py
```

Replace `<ros2-distro>` with the installed ROS 2 distribution. The launch file starts `robot_state_publisher`, the joint-state GUI, and RViz.

Both description directories declare the ROS 2 package name `companion_robot_description`; use only one of them in a given colcon workspace.

## Licensing

The ROS 2 package manifest currently identifies the package license as `Proprietary`. Public availability of this repository does not by itself grant permission to reuse or redistribute its contents.
