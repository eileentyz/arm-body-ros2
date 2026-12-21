# arm_motion_demos

Gesture demonstrations for the dual-arm **v2** robot ([`arm_body_v2_description`](../v2/README.md)), in simulation (MoveIt mock demo or Gazebo):

| Gesture | What it does |
|---|---|
| `wave` | One arm swings out to the side, forearm up, gripper open; the hand sways ~20 cm side to side |
| `dance67` | "6-7": forearms forward, palms (grippers) open, hands bobbing up and down in turn; the wrists counter-rotate so the palms stay level |
| `ymca` | Both arms spell Y, M, C, A overhead (read from the front), each letter held for 2 beats |
| `chicken_dance` | Beak (grippers snap), wings (elbows flap), tail wiggle (low arms sway together), optional clap (`clap: true`, off by default; hands stop ~14 cm apart); faster every round |
| `babyshark` | The whole song, each part 4 times: baby (small gripper snaps), mommy/daddy (forearms as jaws, one above the other), hunt (arms swim in turn), run away (arms pump at the sides), safe at last (both arms up in a Y) |
| `robot_freeze` | The "Robot": right-angle poses, one joint turning 90° at a time with a freeze after each, the right arm often copying the left; ends by powering down, wrists first, then the forearms drop |

| Wave | 67 dance |
|:---:|:---:|
| ![Wave](../docs/media/wave.gif) | ![67 dance](../docs/media/dance67.gif) |
| **YMCA** | **Chicken dance** (last round, 1.5x) |
| ![YMCA](../docs/media/ymca.gif) | ![Chicken dance](../docs/media/chicken_dance.gif) |
| **Baby shark** (2x) | **Robot freeze** (1.5x) |
| ![Baby shark](../docs/media/babyshark.gif) | ![Robot freeze](../docs/media/robot_freeze.gif) |

Every gesture starts and ends at the SRDF `home` pose, so gestures can be chained in any order.
The gestures are YAML files in [`motions/`](motions) (the motion library, see
[Adding a motion](#adding-a-motion)); `motion_demo` and the arm motion player both read them.
The original `arm_motion_node` (home → raised → home over the trajectory topics) is still there.

## Run
Start a simulation first, in a terminal with the same `ROS_DOMAIN_ID` as below:
```bash
source /opt/ros/jazzy/setup.bash
source ~/arm_body_ws/install/setup.bash
export ROS_DOMAIN_ID=215 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
export GZ_PARTITION=moretea_215

ros2 launch arm_body_moveit_config moveit_gazebo.launch.py   # Gazebo + MoveIt + RViz
# or, without physics:
ros2 launch arm_body_moveit_config demo.launch.py            # mock hardware + MoveIt + RViz
```
Then, in a second terminal with the same exports:
```bash
ros2 run arm_motion_demos motion_demo                                        # wave, dance67
ros2 run arm_motion_demos motion_demo --ros-args -p "sequence:=[wave]"
ros2 run arm_motion_demos motion_demo --ros-args -p "sequence:=[wave]" -p wave_arm:=right
ros2 run arm_motion_demos motion_demo --ros-args -p "sequence:=[dance67]" -p dance_tempo:=40.0 -p dance_amplitude:=0.3
ros2 run arm_motion_demos motion_demo --ros-args -p "sequence:=[home, wave, dance67, home]"
ros2 run arm_motion_demos motion_demo --ros-args -p "sequence:=[ymca, chicken_dance, babyshark, robot_freeze]"
ros2 run arm_motion_demos motion_demo --ros-args -p "sequence:=[chicken_dance]" -p chicken_clap:=true
ros2 run arm_motion_demos motion_demo --ros-args -p dry_run:=true            # check only, no motion
```
Don't press **Plan & Execute** in RViz while a demo runs: both would command the same
controllers. motion_demo notices (the arms leave its plan) and stops, but avoid it.

## Tests
```bash
colcon test --packages-select arm_motion_demos && colcon test-result --verbose  # offline, no robot
ros2 run arm_motion_demos check_motion_demos     # live, against a running mock or Gazebo
```

## Adding a motion
Each `*.yaml` file in `motions/` (or in a `motion_folders` folder) is one motion; its `name`
is what goes in `sequence`. The format is documented at the top of
[`motion_library.py`](arm_motion_demos/motion_library.py); `motions/wave.yaml` is the
simplest example:
```yaml
name: wave
title: Wave
description: One arm out to the side, forearm up, hand swaying side to side.
parameters:
  repetitions: {type: int, default: 3, min: 1, max: 20, help: number of waves}
  arm: {type: choice, default: left, choices: [left, right], help: which arm waves}
poses:                      # home plus these joints (rad); joint1..joint6 per arm
  hand_up:
    "{arm}_arm": [0.0, -1.4, 0.0, -1.6, 1.57, 0.0]
    "{arm}_gripper": -0.6         # grippers open towards negative angles
steps:
  - move: hand_up
    label: "{arm}: raise hand"
  - oscillate:
      amplitude: {"{arm}_arm": [0.0, 0.0, 0.0, 0.3, 0.0, 0.0]}
      cycles: repetitions
    label: "{arm}: wave x{repetitions}"
  - move: home
    label: back to home
```
Steps are `move` (to a pose), `oscillate` (sway around the current pose), `hold` and
`repeat`; `when: <true/false parameter>` makes a step optional. Numbers can be expressions of the parameters (`2 * 60 / tempo`). A motion must end
at home and pass every check above; a file that does not is skipped with the reason (and
`motion_demo` says so). Run `colcon build` after editing the files in `motions/`.

Joint directions on v2 (same values on both arms = mirror image): joint1 − raises the arm forward,
joint2 − lifts it out to the side, joint3 − bends the elbow forward, joint4 − bends the forearm
outward/up, joint5 +1.57 lines the hand up with the forearm, joint7 − opens the gripper.
