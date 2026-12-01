# ply_publisher_pkg

Helper launch files and nodes for bringing up the IK solver, MoveIt collision-checking service, and optional point-cloud-to-OctoMap scene builder.

## Launch Files

1. **Task-Redundant IK Solver** (`ur_ik_solver`):
   ```bash
   ros2 launch ply_publisher_pkg ik_solver.launch.py
   ```
   Configure `config/ik_params.yaml` to match your robot's `type`, `base_frame`, `flange_frame`, `tool_frame`, and `joint_names`.

2. **MoveIt Collision Checker Server** (`collision_checker_server`):
   ```bash
   ros2 launch ply_publisher_pkg collision_checker.launch.py \
     robot_name:=apple_picking_cell \
     moveit_config_package:=apple_picking_cell_moveit_config \
     group_name:=arm
   ```
   Pass your own `robot_name` and `moveit_config_package` to target a different MoveIt 2 cell.

3. **Canopy Point Cloud to MoveIt OctoMap (Optional)**:
   ```bash
   ros2 launch ply_publisher_pkg tree_to_octomap.launch.py \
     ply_file:=/path/to/canopy.ply \
     apple_csv:=/path/to/apples.csv
   ```
   Publishes a voxelized OctoMap (default `0.01` m resolution) and pushes it to MoveIt via `/apply_planning_scene`. Adjust `config/translation.yaml` to match your canopy frame offset.
