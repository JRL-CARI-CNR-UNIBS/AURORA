# AURORA — Autonomous Robotic Orchard Redundancy plAnner

**AURORA** is a ROS 2 (Jazzy) / C++20 framework for multi-goal motion planning in robotic apple harvesting. Given a set of detected fruit targets—each with multiple collision-free inverse-kinematics (IK) approach configurations and an optional per-fruit priority/quality cost—AURORA jointly selects which fruit to harvest and plans a collision-free trajectory that balances joint-space path length against fruit cost using an informed multi-goal RRT* solver (`mirrt_star`).

No robot cell launch or MoveIt configuration package is bundled in this repository so you can connect your own MoveIt 2 robot cell cleanly.

---

## 1. Repository Structure

| Path | Description |
|---|---|
| [`apple_msgs/`](apple_msgs) | ROS 2 service interface (`IkCollisionRequest.srv`) returning valid collision-free `JointState` configurations |
| [`apple_ik_collision_server/`](apple_ik_collision_server) | Node orchestrating task-redundant IK generation and MoveIt collision filtering over `/apple_ik_collision_check` |
| [`ply_publisher/`](ply_publisher) | Launch files and YAML configurations for the IK solver, MoveIt collision checker, and optional point-cloud-to-OctoMap scene builder |
| [`apple_picking_test/`](apple_picking_test) | Minimal standalone (`offline_mirrt_example`) and MoveIt 2 (`fruit_aware_harvesting_example`) C++ examples plus solver headers in [`include/fruit_aware_mirrt.hpp`](apple_picking_test/include/fruit_aware_mirrt.hpp) |
| `deps/` | Pinned git submodules for the underlying planning, IK, and collision-checking libraries (`graph_core`, `mirrt_star`, `moveit_collision_checker`, `collision_check_server`, `ik_solver_msgs`, `ik_solver`, `ur_ik_solver`) |

---

## 2. Installation Tutorial

### Prerequisites

- Ubuntu 24.04 with **ROS 2 Jazzy** installed (`/opt/ros/jazzy`)
- `git`, `colcon` (`python3-colcon-common-extensions`), and `rosdep`
- A working **MoveIt 2 configuration package** for your robot cell (only needed for the full MoveIt example; not required for the offline example)

### Clone and Build

1. Create a ROS 2 workspace and clone `AURORA` together with its submodules:
   ```bash
   mkdir -p ~/aurora_ws/src && cd ~/aurora_ws/src
   git clone --recursive https://github.com/JRL-CARI-CNR-UNIBS/AURORA.git
   ```
   *(If you already cloned without `--recursive`, run `git -C AURORA submodule update --init --recursive`.)*

2. Install system and ROS package dependencies:
   ```bash
   cd ~/aurora_ws
   source /opt/ros/jazzy/setup.bash
   rosdep update
   rosdep install --from-paths src --ignore-src -r -y
   ```

3. Build the workspace (if your MoveIt 2 robot cell lives in a separate workspace, source its `install/setup.bash` before building):
   ```bash
   colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
   source install/setup.bash
   ```

---

## 3. Running the Minimal Examples

### Option A — Offline Standalone Example (No MoveIt Cell Required)

Run a minimal synthetic 6-DOF multi-goal planning problem with an analytical spherical obstacle to verify the installation immediately:

```bash
ros2 run apple_picking_test offline_mirrt_example
```

Expected output prints the registered goals, solve time, selected target, waypoint count, and path/goal costs.

---

### Option B — Full MoveIt 2 Harvesting Example (Custom Robot Cell)

#### 1. Adapt Configuration Files to Your Cell

No C++ code edits are required. Adjust the following files to match your robot:

- **Planning group, world frame, start state, and planner parameters** — [`apple_picking_test/config/example_params.yaml`](apple_picking_test/config/example_params.yaml):
  - `group_name`: your MoveIt planning group (e.g. `"arm"`)
  - `base_frame_id`: your fixed planning frame (e.g. `"world"`)
  - `start_configuration`: fixed joint angles in radians, or `[]` to read the current MoveIt state
- **IK solver plugin and robot kinematics** — [`ply_publisher/config/ik_params.yaml`](ply_publisher/config/ik_params.yaml):
  - Update `type`, `base_frame`, `flange_frame`, `tool_frame`, `joint_names`, and `initial_conf`.
- **Target fruits CSV** — [`apple_picking_test/config/sample_apples.csv`](apple_picking_test/config/sample_apples.csv):
  - Format: `id,x,y,z,radius,quality_cost` (coordinates in `base_frame_id`).

#### 2. Launch the Pipeline (5 Terminals)

Make sure ROS 2 Jazzy (`source /opt/ros/jazzy/setup.bash`), your cell workspace (if separate), and `source ~/aurora_ws/install/setup.bash` are sourced in each terminal:

1. **Your MoveIt 2 cell** (providing `robot_description`, `/get_planning_scene`, `/apply_planning_scene`, and RViz listening on `/display_planned_path`):
   ```bash
   ros2 launch <your_moveit_config_pkg> demo.launch.py
   ```
2. **Task-redundant IK solver**:
   ```bash
   ros2 launch ply_publisher_pkg ik_solver.launch.py
   ```
3. **MoveIt collision-checker server**:
   ```bash
   ros2 launch ply_publisher_pkg collision_checker.launch.py \
     robot_name:=<your_robot_name> \
     moveit_config_package:=<your_moveit_config_pkg> \
     group_name:=<your_planning_group>
   ```
4. **Two-stage IK + collision orchestrator**:
   ```bash
   ros2 run apple_ik_collision_server apple_ik_collision
   ```
5. **Multi-goal harvesting planner example**:
   ```bash
   ros2 launch apple_picking_test harvesting_example.launch.py \
     robot_name:=<your_robot_name> \
     moveit_config_package:=<your_moveit_config_pkg> \
     apples_csv_path:=/path/to/your_apples.csv
   ```
   *(Omit `apples_csv_path` to use the bundled [`sample_apples.csv`](apple_picking_test/config/sample_apples.csv).)*

*(Optional)* To populate MoveIt's OctoMap from a `.ply` canopy point cloud before running the planner, see [`ply_publisher/README.md`](ply_publisher/README.md).
