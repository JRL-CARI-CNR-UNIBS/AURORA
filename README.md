# AURORA — Autonomous Robotic Orchard Redundancy plAnner

**AURORA** is a ROS 2 (Jazzy) / C++20 framework for multi-goal motion planning in robotic apple harvesting. Given a set of detected fruit targets—each with multiple collision-free inverse-kinematics (IK) approach configurations and an optional per-fruit priority/quality cost—AURORA jointly selects which fruit to harvest and plans a collision-free trajectory that balances joint-space path length against fruit cost using an informed multi-goal RRT* solver (`mirrt_star`).

No robot cell launch or MoveIt configuration package is bundled in this repository so you can connect your own MoveIt 2 robot cell cleanly.

---

## 1. Repository Structure

| Path | Description |
|---|---|
| [`apple_msgs/`](apple_msgs) | ROS 2 service interface (`IkCollisionRequest.srv`) returning valid collision-free `JointState` configurations |
| [`apple_ik_collision_server/`](apple_ik_collision_server) | Node orchestrating task-redundant IK generation and MoveIt collision filtering over `/apple_ik_collision_check` |
| [`ply_publisher/`](ply_publisher) | Canopy point-cloud-to-OctoMap scene loader, IK solver, and MoveIt collision-checker launch files and YAML configs |
| [`apple_picking_test/`](apple_picking_test) | Minimal standalone (`offline_mirrt_example`), MoveIt 2 (`fruit_aware_harvesting_example`), and scene target visualizer (`visualize_apples`) nodes plus solver/loader headers |
| [`PointCloud_results/`](PointCloud_results) | Bundled orchard canopy point clouds (`pointcloud_corrected.ply`, `pointcloud_corrected_half.ply`) and fruit detection tables (`results_table.csv`, `results_table_half.csv`) |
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
  - `robot_base_link`: robot base link used to orient each fruit's nominal `+Z` approach direction (e.g. `"ur10e_base_link"`)
  - `start_configuration`: fixed joint angles in radians, or `[]` to read the current MoveIt state
  - `translation_yaml_path`: path to a canopy transform YAML (`""` defaults to [`ply_publisher/config/translation.yaml`](ply_publisher/config/translation.yaml); use [`translation_half.yaml`](ply_publisher/config/translation_half.yaml) for the half-canopy dataset)
- **IK solver plugin and robot kinematics** — [`ply_publisher/config/ik_params.yaml`](ply_publisher/config/ik_params.yaml):
  - Update `type`, `base_frame`, `flange_frame`, `tool_frame`, `joint_names`, and `initial_conf`.
- **Canopy frame transform** — [`ply_publisher/config/translation.yaml`](ply_publisher/config/translation.yaml) (full canopy) / [`ply_publisher/config/translation_half.yaml`](ply_publisher/config/translation_half.yaml) (half canopy):
  - `ply_to_octomap` (`x, y, z, roll, pitch, yaw`) and `octomap_to_planning_scene` (`x, y, z`) align the raw `.ply` canopy and `results_table*.csv` detections to `base_frame_id`.
- **Target fruits CSV** (two formats auto-detected by [`apple_scene_loader.hpp`](apple_picking_test/include/apple_scene_loader.hpp)):
  - **40-column orchard table (default)** — [`PointCloud_results/results_table.csv`](PointCloud_results/results_table.csv) (or `results_table_half.csv`): applies `translation*.yaml` transforms, filters `0 < radius <= max_apple_radius` (default `0.064` m), and normalizes/inverts `MergedMetrics` into `[0, 1]` quality costs.
  - **6-column simple CSV** — [`apple_picking_test/config/sample_apples.csv`](apple_picking_test/config/sample_apples.csv): format `id,x,y,z,radius,quality_cost` with coordinates already in `base_frame_id`.
  - *(Optional)* Set `AURORA_DATA_DIR=/path/to/PointCloud_results` if you relocate `PointCloud_results/` outside the repository.

#### 2. Launch the Pipeline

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
5. **Load the canopy point cloud into MoveIt's Planning Scene (from `PointCloud_results/`)**:
   ```bash
   ros2 launch ply_publisher_pkg tree_to_octomap.launch.py
   ```
   By default this loads [`PointCloud_results/pointcloud_corrected.ply`](PointCloud_results/pointcloud_corrected.ply), strips points around apples listed in [`PointCloud_results/results_table.csv`](PointCloud_results/results_table.csv), denoises outliers/micro-clusters, voxelizes into `/octomap_full` at `0.01` m resolution, and runs the **one-shot** `octomap_to_planning_scene` node to push the OctoMap into MoveIt via `/apply_planning_scene`. Once `octomap_to_planning_scene` reports success and exits, the OctoMap remains active inside `move_group`'s live scene; verify it with:
   ```bash
   ros2 service call /get_planning_scene moveit_msgs/srv/GetPlanningScene "{components: {components: 56}}"
   # 56 = WORLD_OBJECT_NAMES (8) | WORLD_OBJECT_GEOMETRY (16) | OCTOMAP (32)
   ```
6. *(Optional)* **Preview or clear apple targets in MoveIt / RViz** before running the planner:
   ```bash
   # Load transformed green apple spheres from PointCloud_results/results_table.csv
   ros2 launch apple_picking_test visualize_apples.launch.py

   # Or remove them again
   ros2 launch apple_picking_test visualize_apples.launch.py clear_apples:=true
   ```
7. **Run the multi-goal harvesting planner**:
   ```bash
   ros2 launch apple_picking_test harvesting_example.launch.py \
     robot_name:=<your_robot_name> \
     moveit_config_package:=<your_moveit_config_pkg>
   ```
   By default this loads [`PointCloud_results/results_table.csv`](PointCloud_results/results_table.csv) using [`translation.yaml`](ply_publisher/config/translation.yaml).

   - **Switch to the half-canopy dataset (`PointCloud_results/*_half.*`)**:
     ```bash
     # Terminal 5 (canopy)
     ros2 launch ply_publisher_pkg tree_to_octomap.launch.py \
       ply_file:=/path/to/AURORA/PointCloud_results/pointcloud_corrected_half.ply \
       apple_csv:=/path/to/AURORA/PointCloud_results/results_table_half.csv \
       translation_yaml:=$(ros2 pkg prefix ply_publisher_pkg)/share/ply_publisher_pkg/config/translation_half.yaml

     # Terminal 6 (planner, or visualize_apples.launch.py with apple_csv:=... translation_yaml:=...)
     ros2 launch apple_picking_test harvesting_example.launch.py \
       robot_name:=<your_robot_name> \
       moveit_config_package:=<your_moveit_config_pkg> \
       apples_csv_path:=/path/to/AURORA/PointCloud_results/results_table_half.csv \
       translation_yaml_path:=$(ros2 pkg prefix ply_publisher_pkg)/share/ply_publisher_pkg/config/translation_half.yaml
     ```
   - **Or run with the minimal 8-apple synthetic CSV** (no canopy OctoMap required):
     ```bash
     ros2 launch apple_picking_test harvesting_example.launch.py \
       robot_name:=<your_robot_name> \
       moveit_config_package:=<your_moveit_config_pkg> \
       apples_csv_path:=$(ros2 pkg prefix apple_picking_test)/share/apple_picking_test/config/sample_apples.csv
     ```
