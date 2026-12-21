# v2 arm calculations: STS3250 + STS3215

Each arm uses **STS3250 on joints 1 and 2** (the first two servos from the body) and **STS3215 on joints 3 to 7** (elbow, wrist and gripper). Both servos are the 12 V versions with the same 45.2 × 24.7 × 35 mm case, so the CAD brackets fit either one. This page covers every number that depends on the servos; rerun it with `python3 v2/tools/arm_torque_check.py`.

## 1. Servo data (12 V)
| | STS3250 (joints 1-2) | STS3215 (joints 3-7) |
|---|---|---|
| Stall torque | 50 kgf·cm = **4.90 N·m** | 30 kgf·cm = **2.94 N·m** |
| Rated (continuous) torque | 16 kgf·cm = 1.57 N·m | 10 kgf·cm = 0.98 N·m |
| No-load speed | 0.133 s/60° = **7.87 rad/s** | 0.222 s/60° = **4.72 rad/s** |
| Stall current | 4.2 A | 2.7 A |
| No-load current | 0.28 A | 0.20 A |
| Mass | 74.5 g | 55 g |
| Gear ratio | 1:345 | 1:345 |

Sources: [STS3250-C001 listing](https://openelab.io/products/feetech-sts3250-c001-ttl-servo), [Waveshare ST3215 12 V wiki](https://docs.waveshare.com/ST3215_Servo). The 55 g STS3215 mass is the commonly listed value; weigh one to confirm.

## 2. Which link carries which servo
Each link is the bracket driven by the servo above it plus the servo bolted to that bracket. So the servo for joint *n* sits in the link before it:

| Servo of | Sits in | Model |
|---|---|---|
| joint1 | `body` (one per arm) | STS3250 |
| joint2 | `link1` | STS3250 |
| joint3 | `link2` | STS3215 |
| joint4 | `link3` | STS3215 |
| joint5 | `link4` | STS3215 |
| joint6 | `link5` | STS3215 |
| joint7 (gripper) | `link6` | STS3215 |

`body` and `link1` are unchanged. `link2` to `link6` each lose 19.5 g.

## 3. Masses and inertias
Method: the servo in each link mesh is the 35.6 cm³ solid (found by splitting the STL into its separate bodies). Swapping a 74.5 g servo for a 55 g one is the same as removing a 19.5 g uniform solid of that shape at that place, so the new centre of mass and inertia are the old ones minus that solid (parallel-axis theorem). Recomputing the old values from the meshes this way matches the Fusion numbers to within 0.5 %, which checks the method.

| Link (left and right) | Old mass (kg) | New mass (kg) | New CoM z (m), was |
|---|---|---|---|
| link1 | 0.0967 | 0.0967 (no change) | -0.0459 |
| link2 | 0.1177 | **0.0982** | -0.0990, was -0.1039 |
| link3 | 0.0967 | **0.0772** | -0.0443, was -0.0459 |
| link4 | 0.1177 | **0.0982** | -0.0990, was -0.1038 |
| link5 | 0.0986 | **0.0791** | x 0.0470, was 0.0482 |
| link6 | 0.0934 | **0.0739** | x 0.0275, was 0.0269 |
| finger | 0.0104 | 0.0104 (no change) | |
| **One arm** | **0.631** | **0.534** | |
| **Whole robot** | **3.232** | **3.037** | |

Full inertia tensors are in `urdf/arm_body_v2_core.xacro`.

## 4. Holding torque (gravity), per joint
Worst case over all poses of the arm (joints at ±π, gravity straight down in the body frame), no payload. 400,000 random poses, checked against an optimiser (within 1 %). Left and right arms give the same numbers.

| Joint | Servo | Worst hold, all-STS3250 (old) | Worst hold, mixed (new) | % of rated | % of stall | Hold current |
|---|---|---|---|---|---|---|
| 1 | STS3250 | 1.865 N·m | **1.53 N·m** | 97 % | 31 % | 1.49 A |
| 2 | STS3250 | 1.484 N·m | **1.21 N·m** | 76 % | 24 % | 1.24 A |
| 3 | STS3215 | 0.797 N·m | **0.64 N·m** | 66 % | 22 % | 0.75 A |
| 4 | STS3215 | 0.550 N·m | **0.44 N·m** | 45 % | 15 % | 0.58 A |
| 5 | STS3215 | 0.150 N·m | **0.12 N·m** | 12 % | 4 % | 0.30 A |
| 6 | STS3215 | 0.002 N·m | 0.002 N·m | 0 % | 0 % | 0.20 A |
| 7 | STS3215 | 0.003 N·m | 0.003 N·m | 0 % | 0 % | 0.20 A |

The worst pose for joints 1 to 4 is the arm held straight out horizontally. With the arms hanging (rest pose) gravity torque is close to zero on every joint.

Hold current uses a straight line between no-load and stall current: I = I₀ + (I_stall − I₀) · τ / τ_stall. It is an estimate; measure it on the bus.

**Verdict:** every joint can hold the bare arm in any pose. Joint 1 is the tight one: holding the arm straight out uses 97 % of the STS3250's rated torque, which is fine for seconds but will heat the servo if held for minutes. Joint 3 (first STS3215) sits at 66 % of rated in its worst pose, so the STS3215s have room.

## 5. Payload at the gripper tip
Extra mass the gripper tip (0.11 m past the gripper joint, 0.62 m from joint 1 at full reach) can hold with the arm straight out before a joint hits its limit:

| Joint | Payload at rated torque | Payload at 50 % of stall |
|---|---|---|
| 1 (STS3250) | 9 g | **154 g** |
| 2 (STS3250) | 68 g | 230 g |
| 3 (STS3215) | 83 g | 204 g |
| 4 (STS3215) | 158 g | 301 g |
| 5 (STS3215) | 424 g | 666 g |

So **joint 1 limits the payload to about 150 g** at full horizontal reach (keeping 2× margin on stall). With the elbow bent the reach shrinks and the payload grows. Holding 100 g straight out needs 2.12 N·m at joint 1 (43 % of stall, 135 % of rated): fine briefly, not for long holds.

Gripper (joint 7, STS3215): force at the finger tip is about 0.98 / 0.112 = **8.8 N** continuous and 26 N at stall.

## 6. Moving the arm (inertia)
Largest inertia about each axis (arm straight out), and the extra torque needed to accelerate at 20 rad/s²:

| Joint | Inertia (kg·m²) | Torque for 20 rad/s² | Hold + accel worst case | % of stall |
|---|---|---|---|---|
| 1 | 0.060 | 1.20 N·m | 2.73 N·m | 56 % |
| 2 | 0.043 | 0.85 N·m | 2.06 N·m | 42 % |
| 3 | 0.016 | 0.32 N·m | 0.96 N·m | 33 % |
| 4 | 0.009 | 0.18 N·m | 0.62 N·m | 21 % |
| 5 | 0.0011 | 0.02 N·m | 0.14 N·m | 5 % |

Joints 3 to 7 now top out at 4.72 rad/s (270 °/s) instead of 7.87 rad/s: plan trajectories with that limit. The URDF `velocity` limits are set per joint, so MoveIt and the controllers will see it.

## 7. Current budget at 12 V (both arms, 14 servos)
| Case | Per arm | Both arms | Was (all STS3250) |
|---|---|---|---|
| Idle / arms hanging | 2 × 0.28 + 5 × 0.20 = 1.56 A | **3.1 A** | 3.9 A |
| Worst static hold (sum of each joint's worst, an upper bound) | 4.8 A | **9.5 A** | about 11.7 A |
| Everything stalled at once (fuse sizing) | 2 × 4.2 + 5 × 2.7 = 21.9 A | **43.8 A** | 58.8 A |

The external 12 V 15 A step-down covers idle and the worst static hold of both arms, but not all servos stalling together. Set the servo torque limit / overload protection in firmware rather than relying on a fuse for that case.

## 8. What changed in the URDF
- `link2` to `link6` (both arms): mass, centre of mass and inertia as in section 3.
- `effort` / `velocity`: joints 1-2 use `sts3250_effort` 4.9 N·m and `sts3250_velocity` 7.87 rad/s; joints 3-7 use `sts3215_effort` 2.94 N·m and `sts3215_velocity` 4.72 rad/s (properties at the top of `arm_body_v2_core.xacro`).
- `arm_body_v2.urdf` regenerated from the xacro.

## Not checked on hardware
All numbers come from the CAD and datasheets. Not yet measured: real servo masses, real holding current, joint limits (still the ±π placeholders, so the worst poses above may be outside the real range), and printed-part masses (15 % infill assumption).
