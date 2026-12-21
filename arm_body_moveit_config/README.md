# arm_body_moveit_config

MoveIt 2 configuration for the dual-arm **v2** robot ([`arm_body_v2_description`](../v2/README.md), Fusion
"Body + Arm v8"). ROS 2 Jazzy, MoveIt 2.12. The configuration for the v1 robot is in the git history
(commit `b179ce9`).

## Run
```bash
sudo apt install ros-jazzy-moveit   # once, if MoveIt is not installed
colcon build --symlink-install && source install/setup.bash
ros2 launch arm_body_moveit_config demo.launch.py        # move_group + RViz + mock hardware
```
In the **MotionPlanning** panel, choose **Planning Group** `left_arm`, `right_arm` or `both_arms` (or `left_gripper` / `right_gripper`),
drag the goal marker or pick a named goal state (`home`, `open`, `closed`), then click **Plan** or **Plan & Execute**.
Execution runs on `mock_components/GenericSystem`, not on Gazebo.

## Run with Gazebo
```bash
ros2 launch arm_body_moveit_config moveit_gazebo.launch.py     # Gazebo + MoveIt + RViz in one go
```
or, with Gazebo already running from `ros2 launch arm_body_v2_description gazebo.launch.py`:
```bash
ros2 launch arm_body_moveit_config move_group_gazebo.launch.py
```
Plan in RViz as above; **Plan & Execute** moves the simulated robot through the existing
`left_arm_controller`, `right_arm_controller`, `left_gripper_controller` and `right_gripper_controller`
(`<controller>/follow_joint_trajectory`). A `both_arms` plan is split across the two arm controllers.
Launch arguments: `self_collide` (must match Gazebo), `rviz`, `ground_plane`, and for
`moveit_gazebo.launch.py` also `world`.

How it fits together:
- Gazebo's launch owns `robot_state_publisher`, the `controller_manager` (gz_ros2_control) and
  `/joint_states`. The MoveIt launches add only `move_group`, RViz and the ground plane, all on sim time.
- `check_sim_controllers.py` gates start-up. It refuses if a `move_group` or the mock
  `ros2_control_node` is already running on the same `ROS_DOMAIN_ID`, or if the `controller_manager`'s
  hardware isn't Gazebo's. Otherwise it waits until all five controllers are active, because MoveIt drops
  controllers whose action servers aren't up when `move_group` starts. Don't run the mock demo and Gazebo
  on the same domain.
- `add_ground_plane.py` adds Gazebo's floor (top at z = 0) to the planning scene. At `home` the arms
  hang only ~5 cm above it.
- The v2 URDF has placeholder limits of ±π on every joint, so MoveIt may plan the arm joints further than
  the real robot can turn. **Set the real ranges before using this on hardware.**
- Joint7 (the finger) is limited to −1.57 … 0.02 rad in `config/joint_limits.yaml`: it opens towards
  *negative* angles, and a positive angle swings it through the palm. MoveIt's collision check cannot see
  that, because the finger and `link6` are adjacent links. Commands that bypass MoveIt (e.g. a trajectory
  topic) are not limited.
- Holding a joint exactly on its URDF limit jams it in Gazebo (gravity pushes it just past the limit and
  DART then ignores the position command), so `config/gazebo_execution.yaml` (Gazebo only) keeps MoveIt
  5e-3 rad inside ±π on the arm joints.

Check the whole chain (it moves the simulated robot):
```bash
ros2 run arm_body_moveit_config check_gazebo_execution.py
```
The Gazebo controllers have `goal_time: 0.0` and no goal tolerances, so they report success even when
a joint doesn't reach its goal. This check reads `/joint_states` instead. It also holds `home` for 40 s of sim time and moves away
again, and checks that goals on a joint limit are planned no closer than 5e-3 rad to it.

## Planning groups
| Group | Contents | Named states |
|---|---|---|
| `left_arm` | chain `body` → `l_link6` (`l_joint1`–`l_joint6`) | `home` (all 0: arms hanging) |
| `right_arm` | chain `body` → `r_link6` (`r_joint1`–`r_joint6`) | `home` |
| `both_arms` | `left_arm` + `right_arm` (12 joints) | `home` |
| `left_gripper` / `right_gripper` | `l_joint7` / `r_joint7` (0 = closed) | `open` (−1.2 rad), `closed` (0) |

End effectors: `left_ee` / `right_ee`, attached to `l_link6` / `r_link6`.

Left and right follow the CAD, seen from the front: the left arm is on your left when you face the robot.

## Kinematics
The joint axes alternate Y, X, Y, X, Y, X, so each arm has 6 task-space DOF: the goal marker sets the
gripper's position *and* orientation (KDL). With the arm straight, as at `home`, it is singular; small
marker moves from there may not be reachable.

## Files
| Path | What |
|---|---|
| `config/arm_body_v2.urdf.xacro` | `arm_body_v2_core.xacro` + mock ros2_control (Gazebo xacro unchanged) |
| `config/arm_body_v2.srdf` | Groups, end effectors, named states, self-collision matrix |
| `config/kinematics.yaml` | KDL, full-pose IK |
| `config/ompl_planning.yaml` | OMPL pipeline, RRTConnect default |
| `config/joint_limits.yaml` | Velocity (from URDF), placeholder acceleration limits, finger range |
| `config/moveit_controllers.yaml` | MoveIt → `left/right_arm_controller`, `left/right_gripper_controller` |
| `config/ros2_controllers.yaml` | Controllers for the mock-hardware demo |
| `launch/demo.launch.py` | Full RViz demo (mock hardware) |
| `launch/moveit_gazebo.launch.py` | Gazebo + MoveIt + RViz |
| `launch/move_group_gazebo.launch.py` | MoveIt + RViz attached to a running Gazebo |
| `config/gazebo_execution.yaml` | Gazebo-only execution settings and limit margins |
| `scripts/check_sim_controllers.py` | Start-up guard: single Gazebo controller_manager, controllers active |
| `scripts/add_ground_plane.py` | Adds Gazebo's floor to the planning scene |
| `scripts/check_gazebo_execution.py` | End-to-end execution check against Gazebo |
| `launch/setup_assistant.launch.py` | Reopen this package in MoveIt Setup Assistant |
