# 4_DOF_ARM_SIMULATION

ROS 2 Humble, Gazebo, and MoveIt simulation for a 4-DOF pipe-stabbing robotic manipulator (`waist`, `shoulder`, `elbow`, `pitch`) with a mimicked gripper.

## Baseline & Key Fixes
- **Spawn alignment (`jaw_offset = 0.055`):** `setup_scene.py` and `spawn_gazebo_scene.py` compute `pvc_pipe` and `stabbing_funnel` XY coordinates from `/compute_fk` with `jaw_offset=0.055` and `pipe_z = -0.03 + (pipe_len / 2.0)` (`pipe_len = 0.50`), keeping `PICK` collision-free (`valid: True` on `/check_state_validity`).
- **Full gripper ACM:** `set_pipe_acm()` in `run_pipe_stab.py` delegates to the repo-local `acm_helper.py` (`apply_pair_acm`) and toggles `pvc_pipe` pairs across `gripper_base_Link`, `gripper_Link_1/2/3`, `gripper_jaw_Link_1/2`, and `jaw_connect_Link_1/2` during `0b. Allow pipe contact` / `6b. Restore pipe ACM` to prevent `99999` planning rejections.
- **Control interfaces:** Uses `position` command/state interfaces via `gazebo_ros2_control/GazeboSystem` with `joint_state_broadcaster`, `arm_controller`, and `hand_controller`.

## Workspace Layout
- `src/4_dof_arm_description/` — URDF, STL meshes, launch files, and `ros2_controllers.yaml`
- `src/4_dof_arm_moveit_config/` — SRDF, kinematics/limits, and `bringup.launch.py`
- `setup_scene.py` — Publishes MoveIt planning scene objects (`rig_floor`, `pvc_pipe`, `stabbing_funnel`) and colors
- `spawn_gazebo_scene.py` — Deletes/respawns matching SDF entities in Gazebo
- `bringup_scenes.sh` — Syncs both MoveIt and Gazebo scenes
- `acm_helper.py` — Read-modify-write Allowed Collision Matrix (`is_diff=True`) helper
- `run_pipe_stab.py` — Executes the full pipe-stabbing sequence (`HOME` -> `PICK` -> attach -> lift -> swing -> stab -> detach -> lift -> `HOME`)
- `run_all_pipe_stab.sh` — Convenience runner script

## Build & Run

### 1. Build workspace
```bash
cd /root/4_DOF_ARM_SIMULATION
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
2. Bring up Gazebo + MoveIt
cd /root/4_DOF_ARM_SIMULATION
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch 4_dof_arm_moveit_config bringup.launch.py
3. Spawn MoveIt & Gazebo scene objects
cd /root/4_DOF_ARM_SIMULATION
source /opt/ros/humble/setup.bash
source install/setup.bash
./bringup_scenes.sh
4. Run the pipe-stabbing sequence
cd /root/4_DOF_ARM_SIMULATION
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 run_pipe_stab.py
Quick Verification
cd /root/4_DOF_ARM_SIMULATION
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 control list_controllers

