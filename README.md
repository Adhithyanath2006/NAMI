# NAMI | Companion Robot

NAMI combines an interactive browser joint tester, ROS 2 visualization and simulation, procedural 3D model generation, exported robot models, printable parts, and design references.

![NAMI project reference board](assets/reference-images/00_complete_reference_board.png)

## Architecture

The repository is grouped by user-facing feature and asset purpose. The arrows below show how source models and descriptions feed the runnable applications.

```mermaid
flowchart TD
    NAMI["NAMI repository"]

    NAMI --> APPS["apps/"]
    APPS --> WEB["browser-simulator/<br/>Interactive joint inspector and manual testing"]

    NAMI --> ROS["ros2/"]
    ROS --> DESC["nami_robot_description/<br/>RViz2 model viewer"]
    ROS --> SIM["nami_robot_simulation/<br/>Gazebo Classic + ros2_control + RViz2"]
    SIM --> URDF["URDF + Gazebo Xacro"]
    SIM --> CTRL["Position trajectory and joint-state controllers"]
    SIM --> MESH["Visual meshes + simplified collision boxes"]
    SIM --> WORLD["Gazebo world"]

    NAMI --> MODELS["models/"]
    MODELS --> SOURCE["blender/source/<br/>Procedural geometry and export pipeline"]
    SOURCE --> GLB["exports/glb/<br/>Assembled, exploded, and module models"]
    MODELS --> LIMITS["blender/joint_limits.csv"]

    NAMI --> ASSETS["assets/"]
    ASSETS --> REF["reference-images/"]
    ASSETS --> PRINT["printable-parts/<br/>STL parts + parts list"]
    ASSETS --> DEMO["demos/<br/>Project and simulator recordings"]

    NAMI --> DOCS["docs/design/<br/>Design reference PDF"]
```

### Feature map

| Feature | Location | What it provides |
| --- | --- | --- |
| Browser joint testing | [`apps/browser-simulator/`](apps/browser-simulator/) | Select robot components, inspect and manually adjust joints. Stream data shown in the browser is simulated. |
| RViz2 visualization | [`ros2/nami_robot_description/`](ros2/nami_robot_description/) | Standalone ROS 2 description package with a joint-state GUI and RViz display. |
| Gazebo simulation and control | [`ros2/nami_robot_simulation/`](ros2/nami_robot_simulation/) | Gazebo Classic world, robot spawning, `gazebo_ros2_control`, and controllers for all movable joints; RViz2 runs alongside it. |
| Procedural model source | [`models/blender/source/`](models/blender/source/) | Python geometry, robot assembly, reference-texture handling, and GLB/preview export scripts. |
| 3D model exports | [`models/exports/glb/`](models/exports/glb/) | Assembled and exploded GLB models plus individual robot modules. |
| Printable components | [`assets/printable-parts/`](assets/printable-parts/) | STL parts grouped by robot component and a parts list. |
| Design and demos | [`assets/reference-images/`](assets/reference-images/) · [`assets/demos/`](assets/demos/) · [`docs/design/`](docs/design/) | Reference boards, recordings, and the design PDF. |

### Runtime flow

```mermaid
flowchart LR
    DISPLAY["display.launch.py"] --> GUI["Joint state publisher GUI"]
    DISPLAY --> RSP["robot_state_publisher"]
    GUI --> RSP
    RSP --> RVIZ["RViz2"]

    SIMLAUNCH["simulation.launch.py"] --> XACRO["Xacro: URDF + ros2_control"]
    XACRO --> RSP
    SIMLAUNCH --> GAZEBO["Gazebo Classic"]
    GAZEBO --> SPAWN["Spawn robot"]
    SPAWN --> CONTROL["gazebo_ros2_control"]
    CONTROL --> BROADCAST["joint_state_broadcaster"]
    CONTROL --> TRAJECTORY["joint_trajectory_controller"]
    BROADCAST --> RSP
    RSP --> RVIZ
```

## ROS 2: RViz2 and Gazebo Classic

Both ROS packages have unique names and can be built in the same ROS 2 Humble workspace. Gazebo Classic and `gazebo_ros2_control` are required for simulation.

From the repository root in a ROS 2 Humble environment:

```bash
mkdir -p ~/ros2_ws/src
cp -r ros2/nami_robot_description ros2/nami_robot_simulation ~/ros2_ws/src/
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select nami_robot_description nami_robot_simulation
source install/setup.bash
```

Launch either workflow in a terminal. To run both at once, use a second terminal:

```bash
ros2 launch nami_robot_description display.launch.py
ros2 launch nami_robot_simulation simulation.launch.py
```

The simulation exposes a `joint_trajectory_controller` action for joint testing. The existing per-link masses and inertias are simulation estimates, not verified physical measurements.

## Browser joint tester

Open [`apps/browser-simulator/index.html`](apps/browser-simulator/index.html) in a modern browser. It runs locally as a standalone page and provides a visual joint inspector and manual controls. It does not connect to ROS or live robot telemetry; its displayed stream data is simulated. See [`joint-controls.md`](apps/browser-simulator/joint-controls.md) for the controls documented for the simulator.

## Rebuild the procedural models

The generator uses Python with NumPy and Pillow. From the repository root:

```bash
python models/blender/source/export.py assets/reference-images/00_complete_reference_board.png models/exports/glb
```

The export script writes assembled and exploded GLB files, joint limits, module bundle, and previews into the chosen output directory. The checked-in individual module GLBs are in [`models/exports/glb/modules/`](models/exports/glb/modules/). To apply the joint rotation limits in Blender, open [`blender_setup.py`](models/exports/glb/blender_setup.py) beside `robot_assembled.glb` and run it from Blender's Scripting workspace.

## Repository map

```text
apps/       User-facing browser application
assets/     Reference images, demo recordings, and printable components
docs/       Design documentation
models/     Procedural model source, limits, and GLB exports
ros2/       Independently buildable ROS 2 packages
```

## Licensing

The ROS package manifests identify the packages as `Proprietary`. Public availability of this repository does not grant permission to reuse or redistribute its contents.
