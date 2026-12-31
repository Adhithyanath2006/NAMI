# Assets

- `reference-images/` contains the reference board, robot assemblies, views, and material/electronics references. The procedural model exporter uses the complete reference board as its texture source.
- `printable-parts/` contains STL files grouped by robot component and `parts_list.csv`.
- `demos/` contains the robot and browser-simulator recordings.

The ROS packages keep their own visual and simplified collision meshes under `ros2/`; those are runtime assets rather than print exports.
