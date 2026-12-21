# Arm + Body: ROS 2 Jazzy packages

Dual-arm robot (two 6-DOF arms + grippers on an aluminium-extrusion body), generated from the Fusion design **Body + Arm v8**. Runs in RViz and in Gazebo Harmonic with ros2_control and MoveIt 2 on **Ubuntu 24.04 / ROS 2 Jazzy**.

## Robot versions
| Version | Fusion design | Package | Status |
|---|---|---|---|
| **v2** | Body + Arm v8 | `arm_body_v2_description` ([README](v2/README.md)) | **Latest.** Used by the MoveIt config, motion demos and player |
| v1 | Arm + Body v15 | `arm_body_description` ([run guide](docs/RUN_GUIDE.md)) | Older version: robot description only (RViz and Gazebo) |

Everything below is for v2.

## Demos
Recorded in Gazebo Harmonic (real speed; the chicken dance and robot freeze at 1.5x, baby shark at 2x). Play them yourself
with `arm_motion_player/run.sh`, menu **M**.

| Wave | 67 dance |
|:---:|:---:|
| ![Wave](docs/media/wave.gif) | ![67 dance](docs/media/dance67.gif) |
| **YMCA** | **Chicken dance** (last round, 1.5x) |
| ![YMCA](docs/media/ymca.gif) | ![Chicken dance](docs/media/chicken_dance.gif) |
| **Baby shark** (2x) | **Robot freeze** (1.5x) |
| ![Baby shark](docs/media/babyshark.gif) | ![Robot freeze](docs/media/robot_freeze.gif) |

## Quick start
```bash
mkdir -p ~/arm_body_ws/src && cd ~/arm_body_ws/src
git clone -b feat/arm-motion-demos https://github.com/eileentyz/arm-body-ros2.git
cd ~/arm_body_ws
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash

# Menu with Gazebo + MoveIt (motions, single joints, live keyboard control)
src/arm-body-ros2/arm_motion_player/run.sh

# The parts on their own
ros2 launch arm_body_v2_description display.launch.py          # RViz + joint sliders
ros2 launch arm_body_v2_description gazebo.launch.py           # Gazebo + ros2_control
ros2 launch arm_body_moveit_config moveit_gazebo.launch.py     # Gazebo + MoveIt + RViz
```
The MoveIt config, motion demos and player are on the `feat/arm-motion-demos` branch.
The [original repo](https://github.com/Aqid2108/arm-body-ros2) has the robot descriptions.

Installing ROS 2 Jazzy, Gazebo and ros2_control: **[docs/RUN_GUIDE.md](docs/RUN_GUIDE.md)**, section 1.
Robot details and joint reference: **[v2/README.md](v2/README.md)**.

## Contents
| Path | What |
|---|---|
| `v2/` | Robot description package `arm_body_v2_description`: URDF/xacro, meshes, controllers, launch files ([README](v2/README.md)) |
| `arm_body_description/` | The older v1 robot description package ([README](arm_body_description/README.md)) |
| `docs/RUN_GUIDE.md` | ROS 2 and Gazebo installation (section 1); the rest is the v1 guide |
| `arm_body_moveit_config/` | MoveIt 2 configuration: mock demo and MoveIt on Gazebo ([README](arm_body_moveit_config/README.md)) |
| `arm_motion_demos/` | Gesture demos (wave, 67 dance, YMCA, chicken dance, baby shark, robot freeze) as YAML motion files, sequences, tests, video recording ([README](arm_motion_demos/README.md)) |
| `arm_motion_player/` | One-command menu (`./run.sh`): starts Gazebo + MoveIt, single-joint demos, live keyboard control, the motion library ([README](arm_motion_player/README.md)) |

## Key facts
- 16 links, 14 controllable joints (6 per arm + 1 gripper per arm), 3.04 kg total
- Servos (12 V): Feetech STS3250 on joints 1-2 of each arm, STS3215 on joints 3-7
- The two arms mirror each other: send the same joint values for mirror-image motion
- Self-collision is optional: `gazebo.launch.py self_collide:=true`
- The joint limits are still placeholders (±180°): set the real ranges before using it on hardware
- The grippers (`l_joint7`, `r_joint7`) open towards **negative** angles; positive ones go through the palm
