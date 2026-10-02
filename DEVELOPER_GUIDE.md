# DEVELOPER GUIDE — the bimanual Kobuki manipulator, from the first build to the last

**Who this is for.** A developer who has never seen the project, sitting down to learn it from the
start. It explains every node, module, function and world the project has had, in the order they
were written. For each one it says what it does, how it does it, and *why it exists*: which fault in
an earlier version it answers.

**How it relates to the other documents.**
- `STORY.md` is the narrative: what broke and what it taught. This guide is the same history
  written against the code.
- `MASS_BUDGET_7DOF.md` (and the superseded 6-DOF `MASS_BUDGET.md`) hold the hardware numbers:
  mass, torque, tipping, power and the error budget.
- `ERROR_CATALOGUE.txt` numbers the individual faults; this guide cites them as E1, E2, ….

Where this guide and the code disagree, **the code is right**. Its docstrings are long on purpose
and record the reasons at the point of use.

**How to read it.**
- **To learn the project:** Part 1 to Part 8 in order. They follow the project's own history:
  a single 4-DOF workspace, then 6-DOF sections, then the 7-DOF robot shared by four sections.
- **To work on the current robot:** Parts 4–8 and Part 9. Parts 1–3 are background for why the
  code is shaped the way it is.
- **To find one function:** Appendix A lists every function in every folder, with the part that
  explains it.

---

## 0.1 The map: every folder, by generation

| generation | folder | what it is | dated | state |
|---|---|---|---|---|
| **1 — 4 DOF** | `~/Desktop/DEV/bimanual_ws` | one workspace doing the whole job: scan, drive, grasp, flip, shelve | to 16 Sep | superseded; kept for `FIX_LOG_ROUND2.txt` |
| **2 — 6 DOF** | `project/reorient` | section B, the collaborative flip, fixed base | 18 Sep | superseded |
| | `project/faster-pick-place` | section A, pick two-handed and place on a shelf — a copy of the original `pick-place` (no longer in the tree) with faster timings | 18 Sep | superseded |
| | `project/pick-place-new` | section A — the original `pick-place` as of 21 Sep, fingers raised to 6 N; not derived from faster-pick-place | 21 Sep | superseded |
| | `project/reorient-new` | section B, revised: suction, two-phalanx fingers, handover at 70° | 22 Sep | superseded |
| | `project/perceive-new` | section C, sense each object's pose and decide | 21 Sep | superseded |
| | `project/navigate-new` | section D, drive and park; the arms never move | 21 Sep | superseded |
| **3 — 7 DOF** | `project/reorient-7dof` | B: stand objects up where they lie; **source of truth for the shared code** | 23–28 Sep | current |
| | `project/pick-place-7dof` | A: pick up and place on a 0.10 m shelf | 28 Sep | current |
| | `project/perceive-7dof` | C: the camera finds each object and decides; standing ones are left alone | 28 Sep | current |
| | `project/navigate-7dof` | D: the whole job — scan a room, drive to each lying object, stand it up, rescan | 28 Sep | current; the final section |

Each project folder is a standalone colcon workspace with three packages:
- `<name>_description`: the robot, URDF/xacro and controller config;
- `<name>_gazebo`: the world, the models and the launch file;
- `<name>_behavior`: the Python nodes, config and tests.

The sections exist separately so that a failure has only one home: each isolates one capability.

## 0.2 The robot on one page (generation 3)

**Base.**
- A Kobuki-class differential base: radius 0.1775 m, deck at 0.14 m.
- Two drive wheels on the axle and two casters, at ±0.15 m.
- An IMU, and a LiDAR at 0.68 m on a twin-rod mast, above everything else on the robot.

**Arms.** Two 7-DOF arms, shoulders at (0.08, ±0.12, 0.24):
- j1 yaw, j2 pitch, **j2b shoulder roll** (the seventh axis), j3 elbow, and a spherical wrist j4–j6;
- links 0.180 m and 0.180 m, 0.070 m from the wrist to the grasp point;
- the forearm is 20 mm thick.

**Hands.**
- Two prismatic fingers per hand, each with a 30 mm distal phalanx that curls in step with the
  closure on round objects.
- Contact sensors on every finger, a force–torque sensor at each wrist.
- Suction cups on the left palm (84.8 N hold). In simulation the suction is a Gazebo
  DetachableJoint.
- The holding hand grips at 6 N, the supporting hand at 1.5 N.

**Cameras.**
- A forward **mast camera**: 0.42 m high, 15° down.
- A **workspace camera** on a boom: 0.62 m high, 71° down over the reach. Only perceive and
  navigate carry it.

**Control.**
- `gz_ros2_control`, with joint-trajectory controllers for each arm and a position group for the
  fingers.
- Every joint behaves as a first-order lag, about 0.53 s at gain 1.9 (STORY §3).

## 0.3 The software on one page (generation 3)

```
                    Gazebo  <--ros_gz_bridge-->  ROS 2
 /clock /scan /odom /imu /ft/* /contact/* /camera /workspace_cam /model/<x>/pose  (in)
 /cmd_vel  /left_arm_controller/joint_trajectory  /right_arm_controller/...  /gripper_controller/commands
 /grasp/<obj>/attach|detach  (out)            /grasp/<obj>/state  (in)

 perception_node  (perceive, navigate)  images -> /targets (workspace) and /targets_far (mast)
 task_node        the section's whole behaviour, one thread running TaskBase.run()
 verify_node      scores the end state against Gazebo's ground truth when told /verify/run
```

The task node is built in layers, every layer but the last shared byte for byte (Parts 4–6):

```
TaskBase (node_base.py)       every primitive: time, grippers, grasp, checks, face, relocalise, move, run
  |-- pick-place TaskNode      its own pick, carry and place
  `-- FlipTask (flip_task.py)  the two-handed stand-up: plan_cycle + stand_up
        |-- reorient TaskNode  objects from the config
        `-- SenseTask (sense_task.py)   the cameras, the look pose, the world as seen
              |-- perceive TaskNode     survey from a fixed base, decide
              `-- navigate TaskNode     scan a room, drive, park, rescan
```

Underneath all of them: `ik.py` (analytic 7-DOF IK), `collision.py` (the world model and the
whole-cycle path planner), `arm_commander.py` (trajectories), `motion.py` (the parked pose and grip
geometry) and `wall_ref.py` (LiDAR localisation). Navigate adds `room_ref.py` and `navigation.py`.

## 0.4 The history in one table

Each row is a change, and the fault that forced it. Parts 1–8 tell each one in full.

| when | change | because |
|---|---|---|
| to 16 Sep | one 4-DOF workspace does everything (Part 1) | — the first build |
| 16 Sep | fix round 2: clipped camera readings, split LiDAR clusters | the bottle was parked 0.19 m short, since the camera's range saturated at 0.387 m; the shelf was not found, since clusters were never split (Part 1) |
| 16–18 Sep | split into sections A–E, one capability each | a failure in the single workspace could have any of five causes |
| 16–18 Sep | 4 → 5 → **6 DOF** | 4 DOF cannot orient the gripper or rotate an object; 5 DOF fixes grasping but not the flip (a test proves 40/40 solved at 6 DOF, 4/40 at 5, 0/40 at 4; STORY §1) |
| 18–22 Sep | the headless harness | four bugs reached Gazebo that only running the node could show (STORY §3) |
| 18–22 Sep | travel-pose spawn, measured slip frame, asymmetric grip, two-phalanx finger, suction | the startup windmill, false slip at 35°, the closed-chain fight, a flat pad that could not reach below the equator (STORY §3, §5) |
| 23 Sep | **both objects upright in Gazebo** at 6 DOF, with a 70° handover | — the first success |
| 23 Sep | fine capsule model; the 7-DOF study | the collision model was wrong three times; 6 DOF self-collides by −19.6 mm and cannot keep both hands on at 90° (STORY §8) |
| 24 Sep | **7 DOF**: j2b swivel + 20 mm forearm, a fully bimanual 90° flip | the handover existed only because two arms met at the coaxial pose (STORY §9) |
| 27 Sep | wall constants from the faces; two-handed set-down | 10 mm localisation bias; the right hand parked early (STORY §10) |
| 27 Sep | sim-time waits, joint wrap fix, second shoulder solution, planned trip home, summed-penalty planner | the bottle knocked over on the way out (STORY §11) |
| 28 Sep | **one robot**: the shared files and manifest; heights from the surface; exact solids | pick-place-7dof was a stale copy and closed on the top of the box (STORY §12) |
| 28 Sep | perceive rebuilt on the shared code | its perception node crashed on the first object; its vision misread a standing bottle (STORY §13) |
| 28 Sep | **navigate-7dof**: the whole job | — the final section (STORY §14) |

## 0.5 Conventions used throughout the code

These are the conventions a newcomer most often trips on, stated once.

**Frames and heights.**
- `base_link` sits on the floor under the base centre, so every z is a height above the floor.
- Every object height is measured **from the surface it lies on** (`surface_z`, 0 for the floor).
  `cz` is its centre height lying, `upright_cz` standing.

**Angles.**
- An object's `axis` is a **line**, so it is folded to [0, π).
- Headings are odometry-style, the world angle of the base's +x.
- The stand-up needs the object's axis **across** the reach (base-frame 90°, `LATERAL`).

**Time.** Every wait is on **simulation time** (`_now()`, `_sleep()`), because the laptop simulates
slower than real time (STORY §11).

**Suction.** The DetachableJoint attaches the object to the **left** palm only. While attached,
Gazebo filters finger contacts, and the checks say so rather than report a false failure.

**Log lines.**
- `***` marks every abnormal line. The `DIGEST` at the end of a cycle lists them in order.
- Every check prints what it measured, against what, and a verdict.
- In Gazebo the log is the instrument; the video is not.

---

## Contents

- Part 1. Generation 1 — the original 4-DOF single workspace
- Part 2. Generation 2 — the 6-DOF sections: pick-place and reorient
- Part 3. Generation 2 — the 6-DOF sensing sections: perceive-new and navigate-new
- Part 4. Generation 3 — the shared core: kinematics, the world model and the planner, trajectories, localisation, motion
- Part 5. Generation 3 — the shared task layer: node_base, the stand-up and the verification
- Part 6. Generation 3 — seeing and driving: the sense group, perceive-7dof and navigate-7dof
- Part 7. Generation 3 — the robot, the fixed-base sections, and every world
- Part 8. Generation 3 — how the project is verified: the offline suites and the headless harnesses
- Part 9. Working on the project (and the glossary)
- Appendix A — every function, class and method, folder by folder


---

## Part 1 — Generation 1 — the original 4-DOF single workspace

`~/Desktop/DEV/bimanual_ws` is the first build of the project. It is one colcon workspace
with three packages, and a single mission node that tries to do the whole task in one run:
survey the room, drive to each fallen object, grasp it with two 4-DOF arms, flip it upright
in mid-air, carry it to a shelf and place it. It is superseded (PROJECT_STATUS §1; project
`README.md`, "Related folders"). Nothing in the later section folders imports from it, but
many rules the later code follows were learned here. The folder holds only `README.md`
and `src/`. There is no `build/`, `install/` or `log/` tree. One fault record survives:
`~/Desktop/DEV/FIX_LOG_ROUND2.txt`, which analyses the terminal output and video
(`final_error.mp4`) of the run on 2026-09-16 at 01:20. The code's own comments record many
other faults, and this part quotes them where they sit.

| package | build type | contents |
|---|---|---|
| `kobuki_bimanual_description` | ament_cmake | URDF/xacro of the base, the mast and its sensors, two 4-DOF arms with grippers, the ros2_control block, the Gazebo plugins, and `config/controllers.yaml` |
| `kobuki_bimanual_gazebo` | ament_cmake | `launch/sim.launch.py`, four worlds (`main`, `bottle`, `bowl`, `box`), four models (`bottle`, `bowl`, `cracker_box`, `shelf`) |
| `kobuki_bimanual_behavior` | ament_python | `ik.py`, `arm_commander.py`, `choreography.py`, `board_detect.py`, `perception_node.py`, `mission_node.py`, `config/mission_params.yaml`, two offline tests |

One convention runs through every file. `base_link` sits **at ground level under the base
centre**, x forward, y left, z up. Every z in the xacro, the IK, the choreography and the
parameters is therefore a height above the floor.

### The workspace README and the pipeline

`README.md` describes a dual 4-DOF arm robot on a Kobuki-class base. The robot "scans the
room, finds fallen color-coded objects, drives to them, grasps them with both grippers,
rotates them upright mid-air, and places them on a shelf". Its sections:

- **Requirements** - Pop!_OS 24.04 (Ubuntu Noble, needed for the ROS 2 Jazzy debs), ROS 2
  Jazzy and Gazebo Harmonic. The apt list: `ros-jazzy-desktop`, `ros-jazzy-ros-gz`,
  `ros-jazzy-gz-ros2-control`, `ros-jazzy-ros2-controllers`, `ros-jazzy-xacro`,
  `python3-opencv`, `python3-numpy`, colcon and rosdep.
- **Build** - `colcon build --symlink-install`, then source `install/setup.bash`.
- **Run** - `ros2 launch kobuki_bimanual_gazebo sim.launch.py` loads the three-object
  world. `world:=bottle|bowl|box` loads a single-object world. `autostart:=false` starts the
  simulation with the mission idle, for driving by hand.
- **What you should see** - Gazebo opens with the robot at the origin, the shelf behind it
  and the objects ahead. The mission releases the startup grasp joints, opens the grippers,
  tucks both arms and does one survey rotation. Then, for each object in the order bottle,
  bowl, box: rotate to reacquire, centre, drive in, blind creep on odometry, descend, close,
  attach, two-phase lift and 90° flip, drive to the shelf, lower, release, retract, back
  away, tuck. The run ends with `MISSION COMPLETE`.
- **Tuning** - a table of symptom to parameter: `hsv_lo/hsv_hi` and `min_area` for
  detection, `grasp_forward` and `approach_stop_range` for stand-off, `lying_z`/`s`/`close`
  for finger contact, `z_place` for release height, `shelf_approach` for shelf parking,
  `v_lin`/`w_rot`/`scan_w` for speed. (In the code `w_rot` is read but no motion uses it;
  see `mission_params.yaml` below.) The arm geometry in `ik.py` and `robot.urdf.xacro` must
  be kept in sync by hand: shoulder at x 0.095, y ±0.08875, z 0.18; L1 = L2 = 0.16 m; grasp
  point 0.07 m beyond the wrist.
- **Design assumptions** - these are deliberate and each shapes the code:
  1. The LiDAR at 0.46 m cannot see 5-10 cm objects on the floor. The camera therefore does
     both detection and ranging, by back-projecting onto the ground plane. The LiDAR gives
     the forward safety guard and the room structure.
  2. Objects spawn with their long axis pointing at the robot's start area. Arriving
     head-on then leaves the axis where the choreography expects it. Repositioning around
     an arbitrarily oriented object is listed as future work.
  3. The grasp is a `DetachableJoint`, a rigid weld, not friction. The fingers close to a
     light-touch fit. The joints attach at world load and the mission detaches them at
     startup.
  4. The shelf pose is a parameter in the odom frame, since odom equals world at spawn. The
     tall back-board is there so the LiDAR can see the shelf.
  5. The bowl skips the upright check. Bottle and box are classed as lying or upright by
     apparent height.
  6. Masses, inertias and limits are placeholders consistent with Dynamixel XM-class
     servos: ±150° yaw, ±115° pitch, 4-6 N·m.
- **Troubleshooting** - no camera images (check the gz topic names against the bridge).
  `DetachableJoint` errors in single-object worlds are expected, because the plugins for
  absent objects stay inert. Controllers not spawning (`ros2 control list_controllers`
  should show 4 active). Black window on VMs (`LIBGL_ALWAYS_SOFTWARE=1`). Grasped objects
  twitching (raise `close` slightly).
- **Verifying the math without Gazebo** - `python3 test/test_ik.py`. The README predates
  `test_board_detect.py`, which was added in round 2 and is not mentioned there.

**The pipeline.** The README's pipeline "matches the design sheet":
`Perception -> Approach -> Align -> IK Grasp -> Co-manipulate -> Reorient -> Place`.
`mission_node.py` implements it as seven phases per object, after a one-off survey:

| stage | code | what actually happens |
|---|---|---|
| Perception | `perception_node.on_image`, read through `MissionNode.fresh` | One HSV blob per object colour, turned into bearing, ground-plane range and apparent height. Published as JSON on `/detections` at the camera rate (15 Hz). |
| (survey) | `MissionNode.run` | One rotation of 2π + 0.3 rad at the start, noting which objects appear. Objects never seen are skipped. |
| Search | `rotate_until_found` | Rotate at the scan hub until 4 consecutive fresh detections of this object. |
| Approach | `approach` | Visual servo on bearing until the range reads 0.55 m. Then a stepped odometry creep that re-measures after each step. Then an open-loop dead-reckon through the camera's blind zone. |
| Align | `center_on`, plus the bearing term inside `approach` | Bearing only. The object's axis is never measured. It is aligned only because the world puts every axis pointing at the scan hub (assumption 2). |
| IK Grasp | first block of `pick_flip_place` | Open, staging pose, hover (left arm, then right), descend, weld, close to a clearance. |
| Co-manipulate | `move_arms` -> `arm_commander.pair_trajs` | Both arms get trajectories with identical timing, solved from the same object pose. The weld joins the object to the **left** palm only. |
| Reorient | `choreography.flip_waypoints` | Two phases: lift with a 0.35 rad pre-rotation, then rotate to 90° about a fixed centre. |
| Place | rest of `pick_flip_place` | `goto` the shelf pose, `dock_to_shelf` on the LiDAR board, lower, detach, open, lift clear, reverse 0.6 m, tuck. |

The data flow:

```
Gazebo: camera, gpu_lidar, DiffDrive, 3x DetachableJoint, gz_ros2_control
  /camera, /camera_info ----------------> perception_node --> /detections (JSON String)
  /scan, /odom, /joint_states, /grasp/<obj>/state -------------------+
                                                                      v
  /cmd_vel, /left_arm_controller/joint_trajectory,              mission_node
  /right_arm_controller/joint_trajectory,                             |
  /gripper_controller/commands, /grasp/<obj>/attach|detach <----------+
```

### `kobuki_bimanual_description` - the robot model

An ament_cmake package. `CMakeLists.txt` only installs `urdf/` and `config/` to
`share/kobuki_bimanual_description`. `package.xml` declares exec dependencies on xacro,
robot_state_publisher, joint_state_broadcaster, joint_trajectory_controller,
position_controllers and gz_ros2_control. The launch file expands `robot.urdf.xacro` with
`xacro` and hands the result to `robot_state_publisher` and to `ros_gz_sim create`.

#### `urdf/robot.urdf.xacro` - the assembly and its geometry constants

The top-level file. Its header comment lists the design-sheet dimensions, all
ground-referenced. It defines the shared properties, five materials (`dark_grey`,
`light_grey`, `red_accent`, `arm_blue`, `black`) and includes the five sub-files. Then it
instantiates `kobuki_base`, `mast_sensors`, `arm_4dof side="left" reflect="1"`,
`arm_4dof side="right" reflect="-1"`, `bimanual_ros2_control` and `bimanual_gazebo`. There
are no macros of its own.

Key constants (metres and radians):
- `base_radius` 0.1775 (Kobuki, 354 mm diameter). `base_body_z0` 0.020 (ground
  clearance). `base_body_top` 0.125. `deck_top_z` 0.140 (12.5 cm base plus 1.5 cm
  standoff).
- `wheel_radius` 0.038, `wheel_width` 0.030, `wheel_sep` 0.230, `caster_radius` 0.019.
- `arm_mount_x` 0.095, `arm_mount_y` 0.08875 (the two shoulders are 0.1775 m apart).
  `shoulder_z` 0.180 (deck plus a 4 cm riser). `L1` = `L2` = 0.160.
- `mast_x` -0.100, `lidar_z` 0.460. `cam_x` -0.075, `cam_z` 0.420, `cam_pitch` 0.2618
  (15° down).
- `yaw_lim` 2.618 (±150°), `pitch_lim` 2.0 (±115°), `finger_travel` 0.065.

These must match `ik.py` (`SHOULDER_X/Y/Z`, `L1`, `L2`, `YAW_LIM`, `PITCH_LIM`) and the
perception parameters (`cam_height`, `cam_pitch`, `cam_x`). Nothing checks this
automatically.

#### `urdf/base.xacro` - base, deck, wheels and casters

This file builds the Kobuki-class differential-drive base and the flat deck the arms stand
on.

- **`cyl_inertial(m, r, h, *origin)`** - inserts an `<inertial>` block for a solid
  cylinder: ixx = iyy = m(3r² + h²)/12, izz = mr²/2.
- **`box_inertial(m, x, y, z, *origin)`** - the same for a solid box:
  ixx = m(y² + z²)/12 and so on.
- **`kobuki_base()`** - the whole base:
  - `base_footprint` -> fixed joint -> `base_link`, both at the origin. `base_link` is a
    0.105 m cylinder of radius 0.1775 from z 0.020 to 0.125, mass 3.2 kg. It has a
    cosmetic red bumper ring (visual only).
  - `deck_link` on a fixed joint at z 0.140. It is a 1 cm disc of the same radius, 0.4 kg.
    The comment says it is a hex plate on the real robot.
  - **`drive_wheel(prefix, reflect)`** (nested macro) - a continuous joint about y at
    (0, ±0.115, 0.038). Wheel 0.038 m radius, 0.030 m wide, 0.12 kg, friction mu 1.0.
  - **`caster(prefix, x)`** (nested macro) - a fixed sphere of radius 0.019 at x = ±0.15,
    0.02 kg, friction 0. These frictionless casters stand in for Kobuki's.

#### `urdf/arm.xacro` - the 4-DOF arm and its gripper

This file defines one arm. `robot.urdf.xacro` instantiates it twice, mirrored by `reflect`.
The chain is J1 yaw, a 4 cm riser, J2 pitch, L1, J3 pitch, L2, J4 pitch, then a palm with
two prismatic fingers. The header states the conventions `ik.py` depends on:
- The zero pose is the arm stretched horizontally along its yawed +x.
- Positive pitch rotates the arm **down** (right-hand rule about +y).
- A positive finger value means **open**: each finger moves outward by q.
- The grasp point is 0.07 m from J4 along the end-effector +x axis.

| joint | type | axis | parent -> child | origin | limit | effort |
|---|---|---|---|---|---|---|
| `<side>_j1` | revolute | z | `base_link` -> `<side>_shoulder_link` | (0.095, ±0.08875, 0.140) | ±2.618 rad (±150°) | 6.0 N·m |
| `<side>_j2` | revolute | y | shoulder -> `<side>_upper_arm_link` | +0.04 in z (0.18 above ground) | ±2.0 rad (±115°) | 6.0 N·m |
| `<side>_j3` | revolute | y | upper arm -> `<side>_forearm_link` | L1 = 0.16 along x | ±2.0 rad | 6.0 N·m |
| `<side>_j4` | revolute | y | forearm -> `<side>_palm_link` | L2 = 0.16 along x | ±2.0 rad | 4.0 N·m |
| `<side>_finger_l_joint` / `_r_joint` | prismatic | +y / -y | palm -> finger | 0.03 along x | 0.008-0.065 m | 30 N |

Every revolute joint has velocity 3.0 rad/s, damping 0.7 and friction 0.05. The fingers
have velocity 0.2 m/s, damping 0.5 and friction 0.1. Link masses: shoulder riser 0.12 kg,
upper arm 0.16 kg (a 0.16 × 0.045 × 0.032 m box), forearm 0.15 kg (0.16 × 0.04 × 0.028 m),
palm 0.10 kg (a 0.025 × 0.145 × 0.045 m plate from 5 to 30 mm past J4), fingers 0.02 kg
each. Each finger is a 0.075 × 0.012 × 0.03 m pad with friction 1.8. It spans 0.03-0.105 m
past J4, so the fingertips reach 0.035 m beyond the grasp point.

- **`arm_4dof(side, reflect)`** - the arm macro above. `reflect` mirrors only the mount
  y-offset. The joint axes and limits are the same on both sides.
  - **`finger(side, fprefix, faxis)`** (nested macro) - one prismatic finger. `faxis` is
    +1 for `l` and -1 for `r`, so a positive command opens both.

Three of the four joints are pitch joints about parallel y axes, and the J1 yaw axis passes
through J2. So this arm can orient its hand only within the one vertical plane that J1
selects. J1 is fixed by where the hand must be (`ik.solve` sets `q1 = atan2(dy, dx)`). The
fingers close along the palm's local y, which is perpendicular to that plane, so the grip
direction is decided by the hand position and not by the object. STORY §1 traces the
failures of this generation to that missing axis.

The finger effort of 30 N here is the first value in a series. E4 records the later sections
going 30 N -> 8 N -> 3 N, because too much force 0.30 m ahead of the wheel axle tips the
base. The 6.0 N·m limits on J1-J3 were later raised to 12.0 N·m, because the shoulder needs
3.74 N·m with a payload (E26 correction).

#### `urdf/mast_sensors.xacro` - mast, LiDAR and camera

- **`mast_sensors()`** - the sensor mast and both sensors:
  - `mast_link`, on a fixed joint at (-0.100, 0, 0.140). Two rods of radius 0.012 at
    y ±0.099, each 0.305 m long, joined by a 0.03 × 0.24 × 0.02 m crossbar, with a
    cylinder bracket reaching forward to the camera. 0.45 kg. The rods sit on the rear
    half, opposite the arm mounts. The comment puts them 0.14 m from the base centre.
  - `lidar_link`, on a fixed joint at (-0.100, 0, 0.460). A `gpu_lidar` on gz topic `scan`,
    10 Hz, 360 samples from -π to +π, range 0.12-8.0 m at 0.01 m resolution. Because the
    angles run -π to +π, **index 0 is directly behind the robot**. That detail caused the
    dead forward guard (see `_on_scan`).
  - `camera_link`, on a fixed joint at (-0.075, 0, 0.420), pitched 0.2618 rad down. A
    `camera` on gz topic `camera` with `camera_info`, 15 Hz, 640 × 480 R8G8B8, horizontal
    FOV 1.204 rad (69°), clip 0.05-15 m.

The camera sits on the rear mast and looks forward over the deck. FIX_LOG_ROUND2 works out
its near limit. The vertical FOV is 0.949 rad, so the lower FOV edge is 0.736 rad below
horizontal. That meets the ground 0.462 m from the camera, which is **0.387 m from the base
centre**. Nothing nearer can be seen. The deck also blocks sight lines to ground nearer than
about 0.30 m. The log rejects lowering the camera: at 0.28 m height the deck would block
everything inside about 0.6 m. The sensor fix it offered, a low LiDAR on the front bumper,
was never added to this build. The later sections answered close range with a downward
workspace camera (PROJECT_STATUS §7).

The same 0.46 m LiDAR height carried into section A. There the wrists at 0.44 m fell inside
the scan band and corrupted the wall fits, until the LiDAR was raised to 0.68 m (STORY §2).

#### `urdf/ros2_control.xacro` - the hardware interface

- **`ctrl_joint(name)`** - one joint entry: a `position` command interface, and
  `position` (initial 0.0) plus `velocity` state interfaces.
- **`bimanual_ros2_control()`** - the `<ros2_control name="GazeboSimSystem">` block with
  plugin `gz_ros2_control/GazeboSimSystem` and hardware parameter
  `position_proportional_gain` 1.9. It declares the eight arm joints through `ctrl_joint`
  (all starting at 0.0, so the arms spawn stretched straight forward). It declares the four
  finger joints inline, starting at 0.060 m (open).

The gain is declared twice on purpose. The comment says this hardware `<param>` is the
documented location, while the `<position_proportional_gain>` element in
`gazebo_plugins.xacro` is the form verified to take effect on the target machine. The two
must stay identical.

#### `urdf/gazebo_plugins.xacro` - drive, grasp welds and ros2_control in Gazebo

- **`bimanual_gazebo()`** - three kinds of plugin:
  - `gz::sim::systems::DiffDrive`: `left_wheel_joint`/`right_wheel_joint`, separation
    0.230 m, radius 0.038 m. It reads `/cmd_vel`, publishes `/odom` at 30 Hz and TF on
    `/tf_gz` (`odom` -> `base_footprint`). Acceleration limits 1.0 m/s² and 2.0 rad/s².
  - **`grasp_joint(obj)`** (nested macro), instantiated for `bottle`, `bowl` and
    `cracker_box`. A `gz::sim::systems::DetachableJoint` whose parent is
    `left_palm_link` and whose child is the object model's `link`. It listens on
    `/grasp/<obj>/attach` and `/grasp/<obj>/detach` and reports on `/grasp/<obj>/state`.
    Every weld is on the **left** palm. The right hand never carries load through a joint.
  - `gz_ros2_control::GazeboSimROS2ControlPlugin`, loading `config/controllers.yaml` with
    `position_proportional_gain` 1.9.

The comment on the gain gives the tuning ladder, validated in simulation. At 0.1, the
default, the arms lag about 10 s, sag and drag. At 1.0 the time constant is about 1 s and
the flip does not converge. At 1.9 all three objects converge cleanly with no jitter. At
4.0 and above the commanded velocity exceeds what the joint can deliver and the arm rings.
It works together with joint damping 0.7, the 200 Hz controller rate and the 2.5 s flip
waypoints. The comment says to change all four together. PROJECT_STATUS §2 lists the same
set, "validated in the old build's simulation", as the control values of the later robot.

The welds have no `<suppress_initial_attach>`, so **every object is welded to the left palm
from the moment the world loads**. This build works around that: `MissionNode.run` detaches
all three at startup. The catalogue records the effect ("every object was welded to the
palm from startup, hanging in mid-air") and the later fix, loading the weld detached (E1).

#### `config/controllers.yaml` - the four controllers

- `controller_manager`: `update_rate` 200 Hz, `use_sim_time` true.
- `joint_state_broadcaster` publishes `/joint_states` for all twelve joints.
- `left_arm_controller` and `right_arm_controller` are `JointTrajectoryController`s over
  `<side>_j1..j4`. Each has a position command interface and position and velocity state
  interfaces, `allow_partial_joints_goal: false`,
  `allow_nonzero_velocity_at_trajectory_end: true`, `stopped_velocity_tolerance` 0.5 and
  `goal_time` 0.0. The mission does its own convergence check in `send_pair` and does not
  rely on the controller's goal checking.
- `gripper_controller` is a `position_controllers/JointGroupPositionController` over the
  four finger joints in the order `left_finger_l`, `left_finger_r`, `right_finger_l`,
  `right_finger_r`. One `Float64MultiArray` sets all four fingers, which is why
  `MissionNode.grippers` always sends both hands. The controller applies each command as a
  single step. The catalogue records that a single step on this controller type jerked the
  fingers, and that the fingers were later ramped over 0.8 s (E5).

### `kobuki_bimanual_gazebo` - launch, worlds and models

An ament_cmake package. `CMakeLists.txt` installs `worlds/`, `models/` and `launch/`.
`package.xml` declares exec dependencies on the other two packages, ros_gz_sim,
ros_gz_bridge, robot_state_publisher, controller_manager and xacro. Gazebo loads worlds and
models from `install/`, not `src/`, so stale geometry can run silently (E30). The project
README calls `--symlink-install` "not optional", because "a stale install cost two wasted
debug rounds".

#### `launch/sim.launch.py` - bring-up of the whole simulation

Launch arguments: `world` (default `main`; `bottle`, `bowl` or `box`) and `autostart`
(default `true`).

- **`generate_launch_description()`** - builds the launch description:
  1. Appends `share/kobuki_bimanual_gazebo/models` to `GZ_SIM_RESOURCE_PATH`, so
     `model://bottle` and the rest resolve.
  2. Includes `ros_gz_sim/launch/gz_sim.launch.py` with `gz_args` `-r -v3
     <share>/worlds/<world>.sdf`. The path is joined with a `PythonExpression`. `-r` starts
     the simulation running.
  3. Starts `robot_state_publisher` with the xacro-expanded `robot_description` and
     `use_sim_time`.
  4. Starts `ros_gz_sim create -topic robot_description -name kobuki_bimanual` at
     (0, 0, 0.005).
  5. Starts `ros_gz_bridge parameter_bridge`. Gazebo to ROS: `/clock`, `/scan`, `/camera`,
     `/camera_info`, `/odom`, `/tf_gz` (remapped to `/tf`), and `/grasp/<obj>/state` for
     the three objects. ROS to Gazebo: `/cmd_vel` and `/grasp/<obj>/attach|detach`.
  6. A **strictly serial** controller chain, each step fired by `OnProcessExit` of the one
     before: robot spawn exits -> `joint_state_broadcaster` -> `left_arm_controller` ->
     `right_arm_controller` -> `gripper_controller`.
  7. When the gripper spawner exits, a 3.0 s `TimerAction` starts `perception_node` and
     `mission_node`. Both load `config/mission_params.yaml` with `use_sim_time`. The
     mission's `autostart` is overridden from the launch argument.
  - **`spawner(name)`** (nested) - returns a `controller_manager spawner` node for one
    controller.

  The serial order has a recorded reason in the comment. Parallel spawners contend for the
  controller_manager lock: "seen in testing: left arm failed 3 load attempts, right arm hit
  lock timeouts". The mission must also not start until every controller is active.
  `MissionNode.run` adds a second guard by waiting until all twelve joints report.

#### `worlds/main.sdf` - the three-object room

World `bimanual_main`, the full demo.
- Physics: 1 ms step, real-time factor 1.0. Plugins: Physics, UserCommands,
  SceneBroadcaster, and Sensors with `ogre2` (needed for the camera and the gpu_lidar).
- A directional `sun` casting shadows, direction (-0.4, 0.2, -0.9). A 20 × 20 m ground
  plane with friction 1.0.
- A **6 × 6 m room**: four static walls, each 0.1 m thick, 0.5 m tall and 6.2 m long, at
  x = ±3.05 and y = ±3.05.
- `shelf` at (-1.2, 0, 0), front face toward +x, **behind** the spawn point.
- Three fallen objects, each pitched 1.5708 rad so that it lies with its long axis
  horizontal. Each is yawed so that the axis points straight back at the origin:
  - `bottle` at (1.6, 0, 0.031), yaw 0.
  - `bowl` at (1.3, -1.0, 0.041), yaw -0.6557 rad (-37.6°, which is its bearing from the
    origin).
  - `cracker_box` at (1.2, 1.1, 0.031), yaw 0.7419 rad (+42.5°, likewise).

The world is built so the choreography works unchanged. Every object axis is radial to the
scan hub at the origin, so a robot arriving from the hub meets each object end-on, with the
axis along its own +x (README assumption 2). STORY §1 records that objects "lying at −37°
and +42° were gripped diagonally". Those are the yaws of the bowl and the box here.

#### `worlds/bottle.sdf`, `worlds/bowl.sdf`, `worlds/box.sdf` - single-object worlds

Each is `main.sdf` with a different world name (`bimanual_bottle`, `bimanual_bowl`,
`bimanual_cracker_box`) and only one object. `diff` shows no other change. The object is
placed dead ahead at (1.6, 0, z), yaw 0: z = 0.031 for the bottle and the box, 0.041 for
the bowl. The three files are not byte-identical to one another (md5 differs), because the
world name and the object lines differ. They test one pick-flip-place cycle in the easiest
geometry, straight ahead of the spawn point. The survey sees one object and the mission logs
the others as "not present, skipping". The plugins for the absent objects log errors and
stay inert (README, Troubleshooting).

#### `models/bottle` - orange bottle

`model.config` describes an orange bottle, 6 cm diameter × 20 cm, 150 g. `model.sdf` has
one link `link`: a cylinder of radius 0.03 m and length 0.20 m, mass 0.15 kg,
ixx = iyy = 5.34e-4 and izz = 6.75e-5 kg·m², friction 1.2. The colour is RGB (0.9, 0.35,
0.05), which the perception HSV range 5-22 matches. A visual-only cap (radius 0.012 m,
0.02 m long) sits at +0.11 m. The link name `link` is what the `DetachableJoint` welds to.

#### `models/bowl` - blue cup-bowl

`model.config` describes a blue cup-bowl, 8 cm diameter × 10 cm, 200 g. `model.sdf` is a
solid cylinder of radius 0.04 m and length 0.10 m, mass 0.20 kg, ixx = iyy = 2.47e-4 and
izz = 1.6e-4 kg·m², friction 1.2, colour (0.1, 0.25, 0.85). A darker visual rim disc sits
at +0.051 m. The collision is a plain cylinder. This is why the README says a cylinder
bowl's silhouette is ambiguous, and why `check_upright` is false for it.

#### `models/cracker_box` - green box

`model.config` describes a green cracker box, 6 × 10 × 18 cm, 250 g. `model.sdf` is a box
of 0.06 × 0.08 × 0.18 m, mass 0.25 kg, ixx 8.08e-4, iyy 7.50e-4, izz 2.08e-4 kg·m²,
friction 1.2, colour (0.1, 0.65, 0.15). The description says 10 cm, but the geometry is
8 cm in y. The mission's `close` of 0.047 m is sized to the 0.08 m width
(0.04 + 0.006 + 0.001).

#### `models/shelf` - the placement shelf and LiDAR landmark

A static model. The slab is 0.25 m deep (x) × 0.40 m wide (y) × 0.02 m, with its top at
z 0.12 m and friction 1.0. Four legs, 0.03 × 0.03 × 0.10 m, stand at (±0.105, ±0.18). The
back board is 0.02 × 0.40 × 0.60 m, centred at x -0.135 and z 0.30. In `main.sdf` it spans
world x -1.345 to -1.325. The `model.config` says the board is 0.60 m tall "so the mast
LiDAR (0.46 m) can see it". `board_detect.find_board` finds it by its 0.40 m width (accepted
band 0.15-0.70 m) and by standing clear of the wall behind it. `shelf_stop_range` 0.594 m is
derived from its front face at x -1.325.

### `kobuki_bimanual_behavior` - perception, kinematics and the mission

An ament_python package. It holds three ROS-free modules (`ik.py`, `choreography.py`,
`board_detect.py`), one message-builder module (`arm_commander.py`), two nodes and two
offline tests. The ROS-free split is deliberate: it lets the geometry be checked without
Gazebo. FIX_LOG_ROUND2 says moving the board detector out of the node made the docking logic
verifiable offline for the first time.

#### `ik.py` - analytic FK/IK for the 4-DOF arm

Pure Python plus `math`, with no ROS import, so it can be unit-tested anywhere. It is used
by `arm_commander.pair_trajs`, by `mission_node` (directly, for the staggered hover) and by
`test_ik.py`. Its header states the frame conventions it shares with `arm.xacro`:
- Poses are in `base_link`.
- The J1 yaw axis passes vertically through the J2 centre, which is why the yaw/planar split
  is exact.
- Positive pitch moves the arm down.
- A target's `pitch` is the elevation of the end-effector +x axis: 0 is horizontal pointing
  away from the shoulder, -π/2 is straight down.
- The target point is the **grasp point**, LG beyond J4, between the finger pads.

Key constants: `SHOULDER_X` 0.095, `SHOULDER_Y` 0.08875, `SHOULDER_Z` 0.180, `L1` =
`L2` = 0.160, `LG` 0.070 (all metres; "single source of truth for the behavior side").
`YAW_LIM` 2.618 rad and `PITCH_LIM` 2.0 rad ("keep in sync with arm.xacro").
`D_MIN_SOFT` 0.174 m: below this wrist-to-shoulder distance the elbow would pass its ±115°
limit. It is documented but **not used** by `solve`, which enforces the limit through the
joint-limit check instead. The later sections raised the elbow limit to 145° to shrink this
dead zone to 0.096 m (PROJECT_STATUS §2).

- **`IKError`** - exception raised for unreachable or out-of-limit targets.
- **`shoulder(side)`** - J2 centre (0.095, side × 0.08875, 0.180). `side` is +1 for the
  left arm and -1 for the right.
- **`fk(q, side)`** - forward kinematics of the grasp point. It converts the joint pitches
  to link elevations e2 = -q2, e3 = -(q2 + q3), e4 = -(q2 + q3 + q4). It sums the planar
  radius r = L1 cos e2 + L2 cos e3 + LG cos e4 and the height dz the same way with sines,
  then rotates r by q1 about the shoulder. Returns `(x, y, z, pitch)` with pitch = e4.
- **`solve(x, y, z, pitch, side)`** - closed-form IK. q1 = atan2(dy, dx) from the shoulder
  (rejects |q1| > 2.618). It subtracts LG along the requested pitch to get the wrist in the
  arm plane (rw, zw), with d = |(rw, zw)|, and rejects d > L1 + L2 or d ≈ 0. The cosine rule
  gives the shoulder angle α and the elbow interior angle β. It tries elbow-up first
  (e2 = γ + α), then elbow-down. It sets q4 = -pitch - q2 - q3 so that the hand pitch is
  met exactly, and returns the first solution with every joint inside its limit. Otherwise
  it raises `IKError` with the wrist distance. With only one orientation freedom, the pitch
  within the arm's plane, this function cannot be asked for a finger direction at all.
- **`reachable(x, y, z, pitch, side)`** - `True` if `solve` does not raise. Used by the
  tests.

#### `arm_commander.py` - JointTrajectory builders

This module turns joint vectors or Cartesian waypoint pairs into
`trajectory_msgs/JointTrajectory` messages. Only `mission_node` uses it.

Key constants: `LEFT_JOINTS` = `left_j1..left_j4` and `RIGHT_JOINTS` = `right_j1..right_j4`,
in the order the controllers expect.

- **`_duration(t)`** - float seconds to `builtin_interfaces/Duration` (sec, nanosec).
- **`_point(q, t)`** - one `JointTrajectoryPoint` with positions `q` at `time_from_start`
  t. No velocities are set, so the controller interpolates positions only.
- **`joint_traj(names, q_list, dt, t0=1.0)`** - a trajectory through `q_list`, with the
  first point at t0 and the rest dt apart. `header.stamp` is left at zero, so each
  controller starts the trajectory when it arrives.
- **`pair_trajs(waypoint_pairs, dt, t0=1.0)`** - IK-solves every `(left_wp, right_wp)`
  pair (left with side +1, right with -1) into two trajectories with **identical timing**.
  This is all the "co-manipulation" there is: the two arms are kept in step by sharing
  timestamps, with no feedback between them. Raises `ik.IKError` if any waypoint is
  unreachable.
- **`final_positions(traj)`** - `{joint: position}` of the last point. `send_pair` uses it
  as the convergence target.
- **`total_time(traj)`** - `time_from_start` of the last point, in seconds.

The catalogue's E7 records that in the later sections, phases of only two waypoints made
the controller "interpolate linearly and stop dead", and that `arm_commander` was changed
to emit velocities. This version emits positions only.

#### `choreography.py` - the bimanual waypoint generators

Pure Python with no ROS import. It generates every Cartesian hand target of one object
cycle. Used by `mission_node` and `test_ik.py`. The topology comes from the docstring:
- Both arms work **on the robot's centreline, y = 0**.
- The lying object has its long axis along +x.
- The **left** hand always takes the **far** station, which becomes the **top** hand once
  the object is upright. The **right** hand takes the **near** station, the bottom.
- The flip has two phases, to "keep the bottom wrist outside the elbow-limit exclusion zone
  near the shoulder".

Key constants:
- `GRASP_FORWARD` 0.30 m: object centre ahead of the base centre at the grasp.
- `FLIP_X` 0.35 m and `FLIP_Z` 0.20 m: object centre while flipping and placing.
- `HOVER_DZ` 0.12 m: pregrasp hover above the grasp height.
- `PHI_LIFT` 0.35 rad (20°): pre-rotation during the lift.
- `CLEAR_DZ` 0.08 m: vertical move after release.
- `TUCK_LEFT` [0.8, -1.5, 1.85, 1.2] and `TUCK_RIGHT` [-0.8, -1.5, 1.85, 1.2]: the
  travel pose, "hands high at the sides, out of the camera's forward view". By `ik.fk` the
  hands sit at (0.209, ±0.206, 0.215) m, 0.29 m from the base centre and so outside the
  0.1775 m base. The pick-place README says its `test_travel_pose_is_compact_and_high`
  (folded inside the base radius so turning in place cannot clip an object) encodes a
  failure mode of this build.
- `STAGE_LEFT` [-0.3, -1.0, 1.5, 0.6] and `STAGE_RIGHT` [0.3, -1.0, 1.5, 0.6]: a staging
  pose, arm raised forward over the deck with the hands at (0.342, ±0.012, 0.176) m. It
  exists so that joint-space interpolation from the tuck "cannot sweep the elbow or wrist
  down through the base disc".
- `DOWN` = -π/2.

- **`_stations(cx, cz, phi, s)`** - the two grasp points for an object centred at
  (cx, 0, cz) whose axis is pitched up by `phi`. far = centre + s·(cos φ, sin φ) and
  near = centre - s·(cos φ, sin φ), both with hand pitch φ - π/2. At φ = 0 both hands point
  straight down. At φ = 90° both point horizontally forward, with the far hand on top. The
  hand pitch turns with the object, but only in each arm's own yawed plane. It ends with
  `return far, near`, a fixed assignment. The catalogue's E19 records that section A's
  version of `_stations` later re-sorted the hands by y on every call. That bug does not
  exist here.
- **`grasp_waypoints(s, lying_z, grasp_forward=GRASP_FORWARD, hover_dz=HOVER_DZ)`** - two
  waypoints. First a hover at `lying_z + hover_dz`, then a descent to `lying_z`. The far
  hand is at x = grasp_forward + s and the near hand at grasp_forward - s, both pointing
  down.
- **`flip_waypoints(s, lying_z, grasp_forward, flip_x, flip_z, n_lift=4, n_rot=8)`** -
  the reorientation arc, 12 waypoints.
  - Phase A, 4 steps: the centre moves linearly from (grasp_forward, lying_z) to
    (flip_x, flip_z) while φ goes 0 -> 0.35 rad.
  - Phase B, 8 steps: φ goes 0.35 rad -> π/2 about the fixed centre (0.35, 0.20).
  - The two phases exist because a direct rotation from the grasp spot would bring the
    near (right) wrist inside the elbow dead zone. Across the three objects' cycles, the
    right wrist still comes within 0.185 m of its shoulder, 11 mm outside `D_MIN_SOFT`, and
    the right elbow reaches 1.90 rad of its 2.0 rad limit (computed with `ik.solve` over
    the shipped parameters). STORY §1 names this arc as the approximation this generation
    kept making: it "existed only because a direct rotation was unreachable, and it never
    produced a truly upright object".
- **`place_waypoints(s, z_place, flip_x=FLIP_X, flip_z=FLIP_Z, y_off=0.0)`** - one
  waypoint: the upright stations at (flip_x, y_off, z_place). `y_off` shifts the release
  point along the slab "so successive objects land side by side instead of on top of each
  other". `flip_z` is accepted but unused. The controller interpolates the move from the
  flip hover in joint space.
- **`clear_waypoints(s, z_place, flip_x=FLIP_X, clear_dz=CLEAR_DZ, y_off=0.0)`** - one
  waypoint `clear_dz` above the release. A straight vertical retreat, so the object stays
  on the shelf.
- **`all_arm_waypoints(s, lying_z, z_place)`** - grasp + flip + place + clear with default
  constants, "for validation". Nothing calls it. `test_ik.py` builds its own sequence
  because the mission adds `grasp_z_off` to both heights and this helper does not.

#### `perception_node.py` - colour blobs to bearing, range and height

This node is the only perception in this build. It finds each colour-coded object in the
RGB image and publishes, per object, bearing, **ground-plane range** and apparent height as
one JSON string. The LiDAR cannot see floor objects (README assumption 1), so range comes
from monocular back-projection: the blob's **bottom pixel row** is treated as the object's
floor contact and projected onto the ground plane through the known camera height and pitch.
This one idea caused most of this generation's trouble (see "What broke").

- Subscribes: `/camera` (`sensor_msgs/Image`, rgb8 or bgr8) and `/camera_info`.
- Publishes: `/detections` (`std_msgs/String`). The JSON looks like
  `{"bottle": {"found": true, "bearing": 0.02, "range_base": 1.43, "est_h": 0.062,
  "area": 812, "clipped": false}, ..., "_near_limit": 0.3888}`.
- Parameters (from `mission_params.yaml`): `cam_height` 0.42, `cam_pitch` 0.2618, `cam_x`
  -0.075, `min_area` 120, `max_range` 4.0, `objects`, and `<obj>.hsv_lo` / `<obj>.hsv_hi`.

- **`PerceptionNode`** - the node class.
  - **`__init__()`** - creates node `perception_node` with
    `automatically_declare_parameters_from_overrides=True`, so the nested YAML keys
    (`bottle.hsv_lo`) can be read without declaring them. It reads the parameters. Objects
    without an HSV range are skipped with a warning. It builds a 7 × 7 elliptical kernel and
    seeds fallback intrinsics for 640 × 480 at HFOV 1.204 rad (fx = fy ≈ 465.7 px,
    cx = 320, cy = 240). Then it creates the publisher and the two subscriptions.
    - **`p(name, default)`** (nested) - reads a parameter and returns `default` if it is
      unset or raises.
  - **`on_info(msg)`** - replaces the fallback intrinsics with `K` from `/camera_info`,
    once `K[0]` is valid (> 1).
  - **`ground_range(v_bottom)`** - horizontal camera-to-floor distance for image row v.
    depression = cam_pitch + atan2(v - cy, fy), and range = cam_height / tan(depression).
    It returns `None` when depression ≤ 0.05 rad or range > `max_range`. The comment
    records why: the threshold was 0.02 rad, and a blob whose bottom edge sat near the
    horizon "produced multi-metre ranges that drove the base straight over the object". A
    bad row is now rejected, not amplified.
  - **`on_image(msg)`** - per frame:
    1. Convert to HSV.
    2. Compute the near limit, `ground_range(height - 1) + cam_x` (0.39 m fallback). This
       is the closest floor point the camera can measure, from the base centre.
    3. For each object: `inRange` on its HSV band. Then a **morphological close** with the
       7 × 7 kernel, twice. The comment says the shaded lower part of an object can drop
       below the colour threshold and split the blob, so the largest contour is only the lit
       upper part, whose bottom row sits above the real floor contact. That inflated the
       range and "makes the base drive onto the object".
    4. Take the largest external contour. If its area is at least `min_area`, take its
       bounding box and compute:
       - bearing = -atan2(u_mid - cx, fx), positive to the left.
       - `range_base` = `ground_range(bottom row)` + `cam_x`, from the base centre.
       - `est_h` = h · range / fy, the apparent physical height.
       - `clipped` = true if the bottom row is within 2 px of the image bottom.
    5. Publish all detections plus `_near_limit`.

    The `clipped` flag and `_near_limit` are the round-2 fix for FIX_LOG_ROUND2 Error A. A
    blob touching the bottom row has its real floor contact out of frame, so
    `ground_range` "saturates at that limit and stops decreasing as the robot advances".
    The reading is a bound, not a measurement. `mission_node` reads `clipped` but not
    `_near_limit`.
- **`main(args=None)`** - `rclpy.init`, spin a `PerceptionNode`, and on exit destroy it and
  call `rclpy.try_shutdown()`. It is the `perception_node` console script.

#### `board_detect.py` - finding the shelf back-board in a 2D scan

Pure Python with no ROS import, "so it can be unit tested offline against real logged
scans". It was added in round 2: the detector's geometry was moved out of
`MissionNode._board_cluster`, deleting about 60 lines of inline code, so it could be tested
without Gazebo (FIX_LOG_ROUND2, Error B). The docstring gives the two properties that
identify the 0.40 m board: its physical width, from angular span and range, and depth
contrast, since it stands proud of whatever is behind it. It adds the rule that caused Error
B: "Clusters MUST be split on range discontinuity". Splitting only on invalid beams merged
the board with the wall behind it "into one blob metres wide", which then failed the width
test. Later carried over: `navigate-new/src/navigate_behavior/board_detect.py` is
byte-identical to this file (md5 `ae3f3a90…`).

- **`norm_ang(a)`** - wraps an angle to [-π, π] by repeated ±2π. (`mission_node.py` has an
  identical copy.)
- **`find_board(ranges, angle_min, angle_increment, range_min, range_max, max_range=2.5,
  half_fov=1.0, gap=0.15, width_lo=0.15, width_hi=0.70, contrast=0.4, min_beams=3)`** -
  returns `((bearing, range), rejects)` for the nearest accepted cluster, or
  `(None, rejects)`. `rejects` is a list of readable reasons.
  1. Walk the beams. A beam is usable if it is valid, within ±`half_fov` (±57°) of forward
     and nearer than `max_range`. A run of usable beams forms a cluster. The run is broken by
     an unusable beam **or by a range jump of more than `gap` (0.15 m) between neighbours**.
     The range-jump break is the round-2 fix.
  2. Reject clusters of fewer than `min_beams` beams.
  3. Width = 2·r_min·tan(span/2). Reject outside 0.15-0.70 m.
  4. Depth contrast: the beam just before and the beam just after the cluster must each be
     invalid or farther than the cluster's edge range + 0.4 m. Otherwise reject as "no depth
     contrast". This is what keeps a bare wall from being accepted.
  5. Accepted clusters report bearing = mean beam angle and range = r_min. The nearest one
     wins.
  - **`rng(i)`** (nested) - range of beam `i`, with the index taken modulo n so that the
    neighbours of the first and last beams wrap round the 360° scan. Returns `None` for
    None, NaN, inf, non-numbers or values outside (`range_min`, `range_max`).
  - **`stands_out(nb)`** (nested, inside the cluster loop) - true if a neighbouring range
    is invalid or more than `contrast` behind the cluster edge.

#### `mission_node.py` - the mission state machine

This is the whole task in one node, and the largest file of the generation (790 lines). The
docstring lists the seven phases (Search, Approach, Align folded into Approach, IK Grasp,
Co-manip, Reorient, Place) and says the node "loops over every object seen during an
initial survey rotation, in priority order".

**How it runs.** `__init__` sets up the interfaces. If `autostart` is set, it starts
`_safe_run` on a daemon **worker thread**. The main thread only spins callbacks, which store
the latest detection, odometry, joint states, scan and weld state. The worker is ordinary
blocking code, loops with `time.sleep`, reading those stored values. All its timeouts and
freshness checks use wall-clock `time.time()`, not `/clock`, although the node runs with
`use_sim_time`.

**One object cycle, in order** (`run` -> `approach` -> `pick_flip_place`):
1. Return to the scan hub (0, 0), facing +x, if more than 0.15 m away.
2. `rotate_until_found`. If that fails, try a second vantage point at (0.45, 0, 0). If it
   fails again, skip the object.
3. `center_on`.
4. Upright check: if `check_upright` is set and `est_h` ≥ 0.7 × `upright_h`, skip the
   object as already upright.
5. `approach`: servo to the 0.55 m gate, re-centre, then stepped creep and blind creep to a
   centre estimate of 0.30 m.
6. `pick_flip_place`:
   1. Open the grippers and go to the staging pose.
   2. Hover, left arm first, then right.
   3. Descend. If blocked, retry once. If it is still blocked, log and carry on.
   4. **Weld first**, and abort this object if the weld is not confirmed.
   5. Close to `close` + 6 mm.
   6. Flip at 2.5 s per waypoint. Retry once at 3.0 s. If it is still unconverged, log and
      carry on.
   7. `goto` the shelf pose slowly, then `dock_to_shelf`.
   8. Place, with one retry. Detach, retrying if unconfirmed. Open, lift 8 cm clear,
      reverse 0.6 m, tuck.
7. Any exception inside one object's cycle: stop, detach, open, tuck, reverse 0.4 m, and go
   on to the next object.

Interfaces:
- Subscribes: `/detections` (String JSON), `/odom` (Odometry), `/joint_states`
  (JointState), `/scan` (LaserScan), `/grasp/<obj>/state` (String) for each object.
- Publishes: `/cmd_vel` (Twist), `/left_arm_controller/joint_trajectory` and
  `/right_arm_controller/joint_trajectory` (JointTrajectory),
  `/gripper_controller/commands` (Float64MultiArray), `/grasp/<obj>/attach` and
  `/grasp/<obj>/detach` (Empty).
- Parameters: `autostart`, `objects`, and per object `half_len`, `lying_z`, `s`, `close`,
  `grasp_z_off`, `z_place`, `place_y_off`, `upright_h`, `check_upright`. Also
  `grasp_forward`, `approach_stop_range`, `shelf_approach`, `shelf_stop_range`, `scan_hub`,
  `backup_dist`, `open_pos`, `v_lin`, `w_rot` (read, unused), `scan_w`, `front_guard`,
  `bumper_clear` and `base_radius` (not in the YAML; default 0.1775). The meanings are
  under `mission_params.yaml` below.

Several comments carry tags (C1.2, C1.4, C2.2, C4.1) from an earlier fix list that is not
kept in `~/Desktop/DEV`. FIX_LOG_ROUND2 refers to "the previous round" and "round 1", but
only round 2 survives.

Key constants:
- `DEFAULT_OBJECTS` holds per-object fallbacks identical to the YAML values.
- `ARM_JOINTS` lists the 8 arm joints and 4 finger joints, twelve in all. The mission
  waits for all of them.

- **`norm_ang(a)`** - wraps an angle to [-π, π]. Identical to `board_detect.norm_ang`.
- **`MissionNode`** - the node class. Its methods, in file order:
  - **`__init__()`** - creates node `mission_node` (auto-declared parameters). It builds
    `self.obj[name]` by overlaying each YAML key on `DEFAULT_OBJECTS`, reads the scalar
    parameters, creates the publishers (including one attach and one detach publisher per
    object) and the subscriptions. The weld state is stored through a per-object lambda
    that lower-cases the plugin's string. If `autostart` is true it starts the worker
    thread. Otherwise it logs "mission idle".
    - **`p(name, default)`** (nested) - reads a parameter, falling back to `default`.
  - **`_on_det`, `_on_odom`, `_on_js`** - store the latest parsed `/detections` JSON with
    its wall-clock arrival time (bad JSON is ignored), the odometry as (x, y, yaw) with yaw
    from the quaternion, and each joint's position by name.
  - **`_on_scan(msg)`** - stores the scan and sets `front_min`, the minimum valid range in
    a sector of n/24 beams either side of the **middle index** (±15° around forward with
    360 beams), or 99.0 if there are none. The comment records the fault. The LiDAR spans
    -π..+π, so index 0 is directly behind. The old code sampled `ranges[:k] + ranges[-k:]`,
    which "watched the rear, which is why the forward guard never once fired"
    (PROJECT_STATUS §7).
  - **`log(s)`** - `get_logger().info`.
  - **`cmd(lin, ang)`**, **`stop()`** - publish a Twist, and a zero Twist.
  - **`fresh(name)`** - the detection of `name` if the last `/detections` message is under
    0.6 s old and `found` is true, else `None`. Every perception read goes through this.
  - **`grippers(left, right=None, settle=1.2)`** - publishes `[left, left, right, right]` to
    the gripper controller, then sleeps `settle` seconds. `right` defaults to `left`. It
    exists because one array drives all four fingers, so the hands cannot be commanded
    separately.
  - **`set_grasp(name, attach, tries=6)`** - publishes `Empty` on the attach or detach
    topic. After each publish it waits up to 0.6 s for `/grasp/<name>/state` to read
    `attached` or `detached`. It tries up to 6 times, then logs a warning and returns
    `False`. The docstring says why: "A single dropped Empty message otherwise leaves the
    object silently welded (or loose) and poisons everything downstream."
  - **`send_pair(traj_l, traj_r, extra_wait=6.0)`** - publishes both trajectories and polls
    `/joint_states` until every joint is within 0.08 rad of its final target, or until the
    trajectory time + 6 s. On timeout it logs the four worst joints ("left_j3 off 0.212"),
    because "without this a non-convergence is unactionable". Returns whether it
    converged.
  - **`move_arms(waypoint_pairs, dt, t0=1.5)`** - `pair_trajs` then `send_pair`.
  - **`tuck()`** - joint-space move of both arms to `TUCK_LEFT`/`TUCK_RIGHT`, arriving at
    3.0 s.
  - **`wait_odom()`** - blocks until the first odometry message.
  - **`rotate_by(delta, note_seen=None, seen=None)`** - turns in place at ±`scan_w`,
    integrating the wrapped yaw change from odometry until |turned| ≥ |delta|. If
    `note_seen` is given, it adds every object with a fresh detection to `seen`. This is how
    the survey works. `goto` uses it for all its turns, so every turn runs at `scan_w`
    (0.4 rad/s).
  - **`rotate_until_found(name, timeout=40.0)`** - turns at `scan_w` until `name` is
    detected in 4 consecutive polls, 0.08 s apart. It holds still while a detection is
    present, so the count builds on a stable blob. Returns `False` on timeout.
  - **`center_on(name, tol=0.03, timeout=15.0)`** - proportional turn, 1.2 × bearing,
    clamped to ±0.4 rad/s, until |bearing| < `tol`. It waits in place while the object is
    not detected.
  - **`drive_odom(dist, guard=True)`** - straight drive by odometry distance (negative is
    reverse) at min(`v_lin`, 0.12 + |dist|). It stops 5 mm early. When driving forward
    with `guard`, it also stops if `front_min` < `front_guard`. `front_min` is a raw LiDAR
    range, measured 0.2775 m behind the bumper.
  - **`goto(gx, gy, gyaw, slow=False, guard=True)`** - turn, drive, turn to an odometry
    pose. It first turns to face the goal, then drives with v = min(cap, 0.1 + 0.5 d) and
    ω = 1.5 × heading error, clamped. The caps are 0.22 m/s and 0.5 rad/s, or 0.14 m/s and
    0.35 rad/s when slow. If the heading error exceeds 0.8 rad it stops and re-aims. It
    arrives within 0.04 m, then turns to `gyaw`. The collision guard is expressed as
    **bumper clearance**: it stops when `front_min` < `bumper_clear` + 0.2775 m (0.4275 m
    with the YAML value) and returns `False`. The docstring says why: the LiDAR sits 0.1 m
    behind the base centre and so 0.2775 m behind the bumper, and a raw range limit would
    stop far too late (navigate README).
  - **`_board_cluster(max_range=2.5, half_fov=1.0)`** - runs `board_detect.find_board` on
    the latest scan and keeps the rejection list in `self._dock_reject`. Since round 2 it is
    a thin wrapper: the geometry was moved out so that `test_board_detect.py` could cover
    it, including "the case that failed in the field (board at ~1.5 m with a wall behind
    it)". FIX_LOG_ROUND2 says the round-1 widening of this search to 2.5 m "made this worse
    by pulling more wall into the window" until the range-jump split was added.
  - **`_dock_servo(timeout=30.0, full_search=False)`** - servo onto the board. Returns
    `'docked'`, `'lost'` or `'notfound'`.
    - With no board in view, it sweeps back and forth at 0.3 rad/s around the arrival
      heading: ±0.7 rad (the comment says ±40°), or ±π when `full_search` is set.
    - Once a board has been seen, losing it returns `'lost'`.
    - With a board in view: v = 0.6 × (range - `shelf_stop_range`), clamped to
      -0.12..0.15 m/s, and ω = 1.5 × bearing, clamped to ±0.4 rad/s. It is docked when the
      range error is under 0.02 m and |bearing| < 0.04 rad.
    - `full_search` exists because "odometry heading can be wrong by tens of degrees after
      a loaded carry", and then the shelf is not in front of the robot at all. A full turn
      is safe because the width and contrast tests reject walls.
    - On timeout it logs the rejected clusters (tag C4.1, "say WHY nothing was accepted").
      The rejection lines in FIX_LOG_ROUND2 ("width 3.68 m outside 0.15-0.70") came from
      here. The fallback message still says "nothing within 1.6 m in the forward 100 deg",
      the window before round 1 widened it. The code now uses 2.5 m and ±1.0 rad.
  - **`dock_to_shelf()`** - up to three docking attempts. Attempt 1 uses the bounded sweep.
    Attempts 2 and 3 use a full rotation.
    - After a successful dock it compares odometry with `shelf_pose`. Over 0.9 m apart, it
      logs "dock disagrees with odometry by X m", but accepts the sensed board anyway,
      "because the board is real and odometry is the thing that drifts". Both branches
      return `True`. FIX_LOG_ROUND2 quotes this line from the run: "by 1.05 m".
    - Between attempts it reverses 0.35 m unguarded before turning, because the carried
      object and the extended arms sweep about 0.45 m and would snag the back-board. Then
      it re-approaches with `goto(shelf_pose, slow=True)`.
    - After the last failure it logs "docking failed twice; placing at odometry pose" (the
      message says twice after three attempts) and returns `False`. The caller ignores the
      return value. The docstring's rule is that the robot must never be left at an
      arbitrary interrupted position, so the worst case is a bounded odometry-frame
      placement.
  - **`approach(name)`** - drives from sighting to grasp stand-off. Returns `True` when
    parked. It has three stages:
    1. **Visual servo**, up to 60 s. It turns at 1.2 × bearing (±0.5 rad/s) and drives at
       `v_lin` only while |bearing| < 0.25 rad. It stops when `range_base` ≤
       `approach_stop_range` (0.55 m), or when the blob is lost after being seen ("dropped
       below FOV: creep blind"). If `front_min` < `front_guard` it aborts. The object
       centre is estimated as `range_base` + `half_len`, because the bottom of the blob is
       the object's **near end** (its axis points at the robot).
    2. **Re-centre** with `center_on(tol=0.015, timeout=8.0)` and refresh the estimate.
    3. **Closed-loop creep**: up to 14 steps of at most 0.06 m each, re-measuring after
       every step. A new reading is accepted only if it is unclipped, positive and no more
       than 5 cm above the previous estimate. A hard bound (`base_radius` + 0.08 =
       0.2575 m) keeps the object centre outside the bumper envelope. At the first clipped
       or missing reading it **dead-reckons** the remaining gap once and stops measuring,
       logging "object inside camera blind zone; dead-reckoning the final X m".

    The comments record two generations of fault. First, a single blind creep from one
    measurement "drove the base ON TOP OF the object whenever that measurement was long".
    The object ended up under the bumper, the weld captured a garbage pose, the object
    dragged, the wheels slipped and odometry was wrecked. That is why the creep is stepped
    and re-measured: a fixed pixel error in the bottom row maps to a range error that
    shrinks with distance. Second, round 2 (FIX_LOG_ROUND2, Error A): the creep then
    believed **saturated** readings. The bottle logged "parked ... at 0.487 m (target 0.30)",
    and 0.487 m is exactly the 0.387 m near limit plus the bottle's 0.10 m `half_len`. It
    stopped 0.19 m short, the grippers closed on nothing, and the weld froze a tilted pose.
    The bowl (0.317 m) and box (0.300 m) converged before saturating, because their
    `half_len` is shorter. The fix was to discard clipped readings and dead-reckon the blind
    zone. The step count went from 12 to 14 in the same round.
  - **`pick_flip_place(name)`** - the manipulation half of the cycle. The hands grip at
    `lying_z` + `grasp_z_off` and release at `z_place` + `grasp_z_off`.
    1. **Grasp.** Open to `open_pos`. Move both arms to the staging pose (2.5 s). Send the
       left arm to its hover and wait 3 s, then the right arm and wait 3 s. The hover is
       **staggered** because "both arms swing toward the centerline and cross paths if moved
       simultaneously". Then run `grasp_waypoints` (dt 2.5 s, t0 3.5 s). If that does not
       converge, open, return to hover and descend once more. A second failure is logged
       and ignored. The comment says aborting loses the object and the descent is usually
       close enough.
    2. **Weld, then close.** `set_grasp(name, True)` comes **before** the fingers close,
       and if it is not confirmed the object is abandoned. The comment explains: "A
       DetachableJoint welds the object at whatever relative pose exists the instant it is
       created". Closing first pushed the object off its lying pose, and the weld then
       froze "the visible cause of every tilted carry" (PROJECT_STATUS §7). The fingers then
       close only to `close` + 0.006 m, a clearance. Pressing the left fingers into a body
       already welded to the left palm is "a redundant constraint", and "the solver fights
       itself and shoves the arm off its trajectory". The catalogue records that section A
       later reversed this order, to close onto the object first and weld second, because
       fingers stopped short made "the grasp ... a fiction" (E3).
    3. **Reorient.** `flip_waypoints` at 2.5 s per waypoint. Tag C2.2: at 1.1 s "the arm
       could not track the commanded motion". If it does not converge, retry at 3.0 s. A
       second failure is logged and the carry continues "with an unverified pose". Tag
       C1.4: previously the return value was discarded.
    4. **Carry and dock.** `goto(shelf_approach, slow=True)`. If the collision guard stops
       it early, the LiDAR dock takes over. Then `dock_to_shelf()`.
    5. **Place.** `place_waypoints` with `place_y_off` (dt 3.0 s), retried once at 3.5 s.
       Detach, and detach again if unconfirmed. Open (1.0 s). `clear_waypoints` (dt 2.0 s).
       Reverse `backup_dist` unguarded. Tuck.

    Note that `grasp_z_off` is added in +z at both ends. After the 90° flip the grip offset
    lies horizontal in the object, not vertical. The catalogue records that the later
    reorient section had to rotate this offset with the object (E6 and its correction).
  - **`_safe_run()`** - runs `run()`. On any uncaught exception it logs
    "mission aborted" and stops the base.
  - **`run()`** - the mission:
    1. Wait for odometry and until all twelve joints in `ARM_JOINTS` report ("right arm
       inactive would otherwise silently sit out the grasp"), then 2 s more.
    2. Detach all three welds with confirmation, since they start attached at world load
       (E1). Open the grippers and tuck.
    3. Survey rotation of 2π + 0.3 rad, logging the set seen.
    4. For each object in `objects` order: skip it if unseen; return to `scan_hub` so the
       arrival direction matches the lying axis; reacquire (with the second vantage
       point); centre; upright check; `approach`; `pick_flip_place`. Each object runs inside
       its own `try`, so one failure (logged "FAILED with ...; recovering") cannot end the
       mission.
    5. Log `MISSION COMPLETE: all detected fallen objects processed`. This line prints
       whether or not anything was placed. There is no ground-truth check in this build.
- **`main(args=None)`** - `rclpy.init`, spin a `MissionNode` (the worker thread runs
  alongside), and destroy and shut down on exit. It is the `mission_node` console script.

#### `config/mission_params.yaml` - every tunable number

One file loaded by both nodes. Its header says the geometry values must stay consistent
with the xacro, `ik.py` and the world SDF.

`perception_node` block:

| parameter | value | meaning |
|---|---|---|
| `cam_height` | 0.42 m | camera height, which must equal `cam_z` in the xacro |
| `cam_pitch` | 0.2618 rad | 15° down tilt, which must equal the xacro |
| `cam_x` | -0.075 m | camera behind the base centre. Added to camera range to give `range_base` |
| `min_area` | 120 px | smallest blob accepted |
| `max_range` | 4.0 m | back-projected ranges beyond this are rejected ("beyond the room") |
| `objects` | [bottle, bowl, cracker_box] | which HSV bands to run |
| `bottle.hsv_lo/hi` | [5,150,40] - [22,255,255] | orange (OpenCV H 0-179). The S floor rejects wood and grey. The V floor is **low on purpose** so the shaded base stays in the mask, since a mask that stops above the floor contact inflates the range |
| `bowl.hsv_lo/hi` | [100,110,35] - [135,255,255] | blue. Low V for the same reason. S ≥ 110 rejects the grey-blue arms (`arm_blue` has S ≈ 41) |
| `cracker_box.hsv_lo/hi` | [40,90,35] - [80,255,255] | green. Low V for the same reason |

`mission_node` block:

| parameter | value | meaning |
|---|---|---|
| `autostart` | true | start the worker thread. The launch argument overrides it |
| `objects` | [bottle, bowl, cracker_box] | priority order |
| `grasp_forward` | 0.30 m | object centre ahead of the base centre at the grasp. Used as the creep target and passed to the grasp and flip waypoints |
| `approach_stop_range` | 0.55 m | visual servo hands over to the odometry creep below this `range_base` |
| `shelf_approach` | [-0.83, 0.0, 3.14159] | odom-frame park pose at the shelf, facing -x. With the object held at `FLIP_X` 0.35 m, it sits at world x ≈ -1.18, over the slab centred at -1.2 |
| `shelf_stop_range` | 0.594 m | LiDAR range to the board at the right park spot. The comment's derivation: \|board face (-1.325) - park x (-0.83)\| + LiDAR rear offset 0.099 |
| `backup_dist` | 0.6 m | reverse after placing |
| `open_pos` | 0.062 m | finger open position, per finger (limit 0.065) |
| `v_lin` | 0.22 m/s | top linear speed in `approach`, `drive_odom` and `goto` |
| `w_rot` | 0.5 | read into `self.w_rot` and never used. `goto` hard-codes 0.5 / 0.35 rad/s and turns through `rotate_by` at `scan_w` |
| `scan_w` | 0.4 rad/s | survey, search and every in-place turn |
| `front_guard` | 0.35 m | raw LiDAR forward stop for `drive_odom` and `approach`. The code default is 0.22 |
| `bumper_clear` | 0.15 m | `goto` guard as bumper clearance, giving a raw limit of 0.4275 m |
| `scan_hub` | [0.0, 0.0] | where the robot returns before hunting each object, so every approach comes from the direction the object axes point at |

Per-object keys (read by `mission_node` only):

| key | bottle | bowl | cracker_box | meaning |
|---|---|---|---|---|
| `half_len` | 0.10 | 0.05 | 0.09 | half the lying length. Centre = near-end range + `half_len` |
| `lying_z` | 0.031 | 0.041 | 0.031 | centre height when lying (radius or half-thickness + 1 mm) |
| `s` | 0.050 | 0.035 | 0.050 | each hand's station offset from the centre along the axis |
| `close` | 0.037 | 0.047 | 0.047 | "closed" finger position: half-width + pad + 1 mm. The mission adds 6 mm of clearance |
| `grasp_z_off` | 0.010 | 0.010 | 0.010 | grip this far above the lying centre-line. Also added at release |
| `z_place` | 0.225 | 0.175 | 0.215 | object-centre height at release: 0.12 slab + half height + 5 mm |
| `place_y_off` | 0.0 | +0.10 | -0.10 | lateral slot on the slab, so the objects stand side by side |
| `upright_h` | 0.20 | 0.10 | 0.18 | real upright height. Skip if `est_h` ≥ 70 % of it |
| `check_upright` | true | false | true | "aspect/height cannot separate bowl poses" |

`place_y_off` is this build's answer to "objects knocking each other - all placed at the
same spot on the shelf". The later sections separated slots by rotating in place instead
(PROJECT_STATUS §7).

#### `setup.py`, `setup.cfg`, `package.xml` - packaging

`setup.py` (no defs) installs the Python package, excluding `test/`. It also installs the
ament resource marker, `package.xml` and `config/*.yaml` into
`share/kobuki_bimanual_behavior`, and declares two console scripts: `perception_node` and
`mission_node`. `setup.cfg` puts the scripts in `lib/kobuki_bimanual_behavior`, where
`ros2 launch` looks for them. `package.xml` declares rclpy, the message packages, numpy and
OpenCV, and pytest and ament_copyright for testing.

#### `test/test_ik.py` - IK and whole-choreography reachability

This test runs without ROS (`python3 test/test_ik.py` or pytest). Its docstring says it
"validates the ENTIRE mission choreography offline: every grasp, flip and place waypoint
used by mission_node must be reachable within joint limits for both arms". FIX_LOG_ROUND2
reports 4/4 passing, and they still pass. It checks joint limits and reachability only.
Nothing checks arm-to-arm or arm-to-base clearance. The later pick-place suite added
`test_arms_never_cross_the_centreline` for exactly that failure of this build.

Key constants: `OBJECTS` is a hand-kept copy of the YAML per-object values (`lying_z`, `s`,
`z_off`, `z_place`, `y_off`), marked "keep in sync with config/mission_params.yaml". It
currently matches.

- **`check_roundtrip(x, y, z, p, side, tol=1e-9)`** - `solve` then `fk` must return the
  same point and pitch, with pitch compared modulo 2π.
- **`test_roundtrip_grid()`** - FK/IK round trip over a grid: x 0.18-0.36 m, y ±0.12 m,
  z 0.05-0.35 m, pitch 0/-45°/-90°, both arms. It requires more than 100 reachable points,
  so a geometry change that silently empties the workspace fails.
- **`test_unreachable_raises()`** - a target 1 m away must raise `IKError` and not return a
  clamped solution.
- **`_flip_waypoints_unused()`** - an empty placeholder with no body and no caller.
- **`test_mission_choreography_reachable()`** - for each object it builds the exact
  sequence `pick_flip_place` uses: grasp and flip at `lying_z` + `z_off`, place and clear
  at `z_place` + `z_off` with `y_off`. That is 16 waypoints per object. It asserts every
  left and right target is reachable. FIX_LOG_ROUND2 records that "the reachability test"
  rejected a compact carry pose, because the near hand came too close to its own
  shoulder.
- **`test_tuck_pose_within_limits()`** - `TUCK_*` and `STAGE_*` are inside the joint
  limits, and their hands are above 0.15 m and less than 0.35 m forward. The stage hands at
  x 0.342 m pass by 8 mm.
- The `__main__` block runs every `test_*` function and exits non-zero on any failure.

#### `test/test_board_detect.py` - shelf detection against the failed run

Offline tests that reproduce "the exact geometry that FAILED in the 2026-09-16 run, where
the log reported clusters of 'width 2.41 m', '2.96 m' and '3.68 m' and rejected the real
board sitting right in front of the robot" (FIX_LOG_ROUND2, Error B). The scan is 360 beams
from -π. All five tests pass. Later carried over:
`navigate-new/src/navigate_behavior/test/test_board_detect.py` differs from this file only
in its import line.

- **`synth(board_dist, board_width=0.40, wall_dist=None, board_bearing=0.0)`** - builds a
  synthetic scan: a flat panel of the given width at the given distance and bearing, a flat
  wall at `wall_dist` across the forward half-plane, and inf everywhere else.
- **`test_board_found_at_docking_distance()`** - a board at 0.60 m with a wall at 2.40 m is
  found within 0.05 m and 0.05 rad. This is the normal docking view.
- **`test_board_found_from_far_when_odometry_drifted()`** - **the regression**. A board at
  1.50 m with a wall at 2.40 m is found within 0.08 m. In the run, odometry was about 1 m
  out, so the board was about 1.5 m ahead when the robot thought it had arrived. The old
  code merged board and wall into a 3.68 m cluster and threw the board away.
- **`test_board_found_off_axis()`** - a board at 1.20 m and 0.5 rad bearing is found within
  0.08 rad. This covers the heading error after a loaded carry that motivated
  `full_search`.
- **`test_bare_wall_is_rejected()`** - a wall at 1.20 m with nothing in front must return
  `None`, with at least one rejection reason. The contrast and width tests must never take
  a wall for the shelf, which is what makes the full-rotation search safe.
- **`test_empty_scan_is_safe()`** - an all-inf scan returns `None` without raising.
- The `__main__` block works as in `test_ik.py`.

### What broke, and why the project moved on

**The last recorded run.** FIX_LOG_ROUND2 reviews the 2026-09-16 01:20 run and names two
faults:

- **Error A, the tilt.** The camera range saturated inside the 0.387 m near limit, so the
  creep stopped the bottle 0.19 m short, and the weld froze a tilted pose.
- **Error B, objects left far from the shelf.** Odometry was about 1 m out, so at the
  believed shelf pose the board was 1.5 m ahead. The cluster code, which never split on a
  range jump, merged the board with the wall and rejected it. The robot then docked at a
  board range of 0.613 m while "disagreeing with odometry by 1.05 m".

Both were fixed in code (`clipped`, `board_detect.py`, the new tests). The log ends "NOT run
in Gazebo - that is your side", and no later run of this build is recorded. PROJECT_STATUS
§7 lists the faults of this build that each "cost multiple debugging rounds", with where
each is prevented later:

| fault | cause | later answer |
|---|---|---|
| arms colliding | both hands sent to the centreline | lateral grasp topology, where each hand stays on its own side |
| sagging, dragging arms | `position_proportional_gain` at its 0.1 default | 1.9, with the ladder documented |
| object tilted in the gripper | weld created after the fingers closed | weld first, then a clearance |
| objects placed metres from the shelf | final pose from odometry after about 1 m of drift | shelf dock closed on the sensed board |
| shelf never found | clusters split only on invalid beams | `board_detect.py`, 5 offline tests |
| collision guard never fired | forward sector sampled at index 0, which is behind | middle index, bumper clearance |
| robot drove onto objects | monocular range saturated when the blob clipped | `clipped` discarded, then a downward camera |
| objects knocking each other | all placed at one spot | separate slots |
| a stale build being debugged | xacro/config edits not reaching the robot | `--symlink-install`, and checking the expanded xacro |

**Why one workspace became five sections.** In this build every subsystem ran in every
test, so faults in different subsystems showed up as the same end-of-run symptom, and
through each other. The code records one full cascade, in `approach`:

1. A long range reading drove the base onto the object.
2. The weld captured a garbage pose.
3. The object dragged on the floor and the wheels slipped.
4. Odometry was wrecked.

PROJECT_STATUS §6 calls driving onto an object and dragging it "the coupling that wrecked
odometry in the old build". The round-2 run shows the confusion directly. A robot parked
short of an object and a robot parked away from the shelf both look like "the base is in the
wrong place". One was a perception fault (saturated range) and the other a navigation fault
(odometry drift plus a detector that could not separate board from wall).

The lesson was written down as a working rule: "**Isolate one unreliable subsystem per
section**, so a failure has only one possible home. Perception and navigation were
deliberately split because their symptoms are indistinguishable - a saturating range
estimate looks exactly like odometry drift" (PROJECT_STATUS §8). The pick-place README says
bundling them "cost several debugging rounds on the previous build". The project README
gives the result: five standalone colcon workspaces, run in order.
- A `pick-place`: fixed base.
- B `reorient`: fixed base, collaborative flip.
- C `perceive`: fixed base, senses the pose.
- D `navigate`: drives, arms never move.
- E `final`: all of it. E is "the only place their interactions appear", so a failure
  there is one of a short list of couplings.

Two more habits came from this build's way of judging success:
- **Numbers instead of video.** This run was judged from terminal text and a video, and the
  node prints `MISSION COMPLETE` regardless of outcome. The navigate README says "the old
  build confidently reported arriving at the shelf while standing a metre away". Every
  later section ends in a numeric PASS/FAIL from a `verify_node` scored against Gazebo
  ground truth (PROJECT_STATUS §8).
- **Offline proof.** FIX_LOG_ROUND2 notes that `test_board_detect.py` made docking
  "verifiable offline" for the first time. That became "prove geometry offline before
  launching" (PROJECT_STATUS §8).

**Why 4 DOF was the wrong shape (STORY §1).** Every hand *position* in the task was
reachable at 4 DOF. The problem was *orientation*. With the object held rigidly in two hands,
each hand's rotation must follow the object's rotation,
`hand rotation(t) = R(t) · hand rotation(0)`. A 4-DOF arm can orient its hand only within
one vertical plane, and J1 fixes that plane from where the hand must be. In this code,
`ik.solve` takes `q1 = atan2(dy, dx)` and the target offers only `pitch`. STORY §1 traces
three failures to the missing axis:

1. **Gripper orientation was not controllable.** The fingers close perpendicular to the
   arm's plane, so their direction followed the hand position. "Objects lying at −37° and
   +42° were gripped diagonally", which are the bowl and box yaws in `main.sdf`. Even on the
   straight-ahead bottle, `ik.solve` puts the arm planes at q1 = -19.2° (left) and +29.8°
   (right) at the grasp, because the shoulders are 0.089 m either side of the centreline
   where both hands work. So neither hand closes square across the object's axis.
2. **The mid-air flip was geometrically impossible, so it was approximated.** That
   approximation is `flip_waypoints`' lift-then-rotate arc, and "it never produced a truly
   upright object".
3. **Reorientation collapsed to a single arm**, abandoning the bimanual premise. STORY says
   no more than that. In this code the object is welded to the left palm only, and both
   hands' fingers stop at a clearance, so the right arm carries no load.

The centreline topology was a second, separate dead end. Both hands on y = 0 meant both arms
reached across the middle and shared one volume. The staggered hover in `pick_flip_place`
works around that without removing it. The later answer was to lay objects across the reach
direction with each arm taking one end: "a topology problem, not something tuning can fix"
(pick-place README). PROJECT_STATUS §5 later made this the one hard constraint: an object
axis pointing straight at the robot, which is exactly the layout `main.sdf` was built
around, forces the arms to cross.

**4 -> 5 DOF: the wrist roll (section A, pick-place).** A roll about the approach axis was
added. Its axis passes through the grasp point, so the existing analytic position-and-pitch
solution is unchanged and the roll is appended as `q5 = axis_angle − q1`, "zero added IK
complexity". That freed the gripper's spin, so the fingers could be laid across any object
axis: "5 DOF fixed grasping" (STORY §1; pick-place README). The same redesign also:
- raised the elbow limit from 115° to 145°, shrinking this build's 0.174 m dead zone
  (`D_MIN_SOFT`) to 0.096 m;
- widened the arm separation from 17.75 cm to 26 cm and raised the shoulder from 0.18 m to
  0.24 m, giving each arm its own lateral lane.

**5 -> 6 DOF: the spherical wrist (section B, reorient).** Five DOF still leaves the
approach *direction* trapped in the arm's plane, and a 90° flip needs that direction itself
to rotate. So "5 DOF fixed the easy half and left reorientation impossible" (STORY §1). The
6-DOF arm has J1 yaw, J2 and J3 pitch, then a spherical wrist of J4 roll, J5 pitch and J6
roll, whose axes intersect. The IK stays closed form: wrist centre, cosine rule for J1-J3,
then X-Y-X Euler angles for J4-J6. The cost is two servos of about 110 g each, about
0.35 N·m of a 6 N·m shoulder budget.

The proof came late. PROJECT_STATUS claimed for weeks that a configuration sweep proved
the flip impossible at 4 and 5 DOF. STORY §1 records that the proof "did not exist". It now
exists as
`test_the_flip_is_impossible_at_4_and_5_dof_and_solvable_at_6`. Over 40 flip configurations,
6 DOF solves 40/40, 5 DOF 4/40 and 4 DOF 0/40, with the wrist roll driven up to 96.1°.
PROJECT_STATUS §3 adds that the wrist pitch had to reach 128° at the 70° point of the flip.
The 6-DOF J5 was given ±140° for it. STORY §1's summary: "The 4-DOF design could translate
objects but not reorient them, and reorientation is the premise."

> **From one workspace to five sections.** Generation 1 failed in ways that could not be told
> apart: a grasp that closed on air could be perception, parking, IK or the gripper. So the
> project was split into sections A–E, each a separate workspace with its own world and tests:
> - **A** pick-place: grasp two-handed and place;
> - **B** reorient: the collaborative flip;
> - **C** perceive: sense and decide;
> - **D** navigate: drive and park;
> - **E** final: all of it.
>
> A failure in one can only have one home. At the same time the arm grew from 4 to 6 joints,
> because a 4-DOF arm cannot turn an object over (STORY §1). Parts 2 and 3 are that generation.

---

## Part 2 — Generation 2 — the 6-DOF sections: pick-place and reorient

Generation 2 is the first robot with six degrees of freedom per arm, and the first time the task
was split into separate "sections", each a standalone colcon workspace that isolates one
capability so that a failure can have only one home (PROJECT_STATUS §8, project README). Both
sections here have a fixed base: the Kobuki only rotates in place and never drives to an object.
Section A (pick-place) picks objects off the floor with both hands and lays them on a shelf.
Section B (reorient) picks an object up with both hands, turns it through 90 degrees in the air
and stands it upright where it lay, which is the premise of the whole project (STORY §3).

Four folders under `~/Desktop/project` belong to this generation:

| Folder | Section | Folder date | Last file edit | Packages | Offline result, re-run for this guide on a copy | Gazebo, per the record |
|---|---|---|---|---|---|---|
| `faster-pick-place` | A, speed-tuned copy of the original `pick-place` | 18 Sep | 20 Sep 15:38 | `pnp_description`, `pnp_gazebo`, `pnp_behavior` | `test_task.py` 61/61, `harness.py` 9/9, `crosscheck.py` 33/33 | never run (SESSION/SESSION2_HANDOVER.txt) |
| `pick-place-new` | A, copy of the original `pick-place` with 6 N fingers | 21 Sep 17:33 | 21 Sep 17:53 | same names | 60/60, 9/9, crosscheck 32/33 (E4 open, see `crosscheck.py`) | no run recorded for this folder |
| `reorient` | B, the first 6-DOF reorient section | 18 Sep | 21 Sep 17:35 | `reorient_description`, `reorient_gazebo`, `reorient_behavior` | `test_flip.py` 31/31, `harness.py` 12/12 | its final state (friction grasp, ridged jaw, 70 deg handover) was never run; earlier states were run 19-21 Sep |
| `reorient-new` | B, revision | 22 Sep | 24 Sep 00:53 | same names | 41/41, 12/12 | 23 Sep: both objects stood upright, tilt 0.0 deg (STORY §5, §8) |

The original `pick-place` folder - the one section confirmed working in Gazebo, "60 offline checks
plus a 9/9 headless harness" (STORY §2) - is no longer in the project tree. `pick-place-new` is
a copy of it: its README is exactly the "Original README follows" part of `faster-pick-place`'s
README, and its timings (2.5 / 2.0 s per waypoint, 5 s grace) are the values STATE.txt lists
for `pick-place`. Both pick-place folders therefore descend from `pick-place` side by side;
`pick-place-new` is later in date but is not derived from `faster-pick-place`.

To run the offline checks of any folder (no ROS, no Gazebo needed):

```bash
cd ~/Desktop/project/<folder>/src/<pkg>_behavior
python3 test/test_task.py      # section A  (test/test_flip.py in section B)
python3 test/harness.py        # the real task node against a fake robot
python3 crosscheck.py          # section A only: the error catalogue re-derived from shipped files
```

and to launch (from the folder root): `colcon build --symlink-install`, `source install/setup.bash`,
then `ros2 launch pnp_gazebo pnp.launch.py` or `ros2 launch reorient_gazebo reorient.launch.py`
(`autostart:=false` brings the simulation up with the task idle). The catalogue's E30 applies to
every folder: Gazebo loads worlds and models from `install/`, so `rm -rf build install log`
before rebuilding whenever an SDF, world or YAML changes.

### How the four folders share files

Every file was compared with md5 for this guide. "v1/v2" below means two different versions of a
file with the same name. Each distinct file is documented once, in the place given.

| File (behaviour package) | Identical copies | Different versions | Documented under |
|---|---|---|---|
| `ik.py` | all four folders | - | Shared behaviour library |
| `wall_ref.py` | all four folders | - | Shared behaviour library |
| `collision.py` | v1 in `reorient`, `faster-pick-place`, `pick-place-new` | v2 in `reorient-new` | Shared behaviour library |
| `arm_commander.py` | v1 in `reorient`, `faster-pick-place`, `pick-place-new` | v2 in `reorient-new` | Shared behaviour library |
| `choreography.py` | pick-place version in both pnp folders | two reorient versions | Section A / Section B |
| `task_node.py` | none | four versions | Section A / Section B |
| `verify_node.py` | pnp version in both pnp folders; reorient version in both reorient folders | - | Section A / Section B |
| `test/harness.py` | pnp version in both pnp folders | two reorient versions | Section A / Section B |
| `test/test_task.py` | - | two versions | Section A |
| `test/test_flip.py` | - | two versions | Section B |
| `crosscheck.py` | both pnp folders | - | Section A |
| `_b1.py` | `reorient` only | - | Section B |
| `__init__.py` | empty in all four | - | - |

| File (description and gazebo packages) | Identical copies | Different versions |
|---|---|---|
| `urdf/base.xacro`, `urdf/mast_sensors.xacro` | all four folders | - |
| `urdf/arm.xacro` | - | four: `faster-pick-place`, `pick-place-new`, `reorient`, `reorient-new` |
| `urdf/robot.urdf.xacro` | both pnp folders | plus `reorient`, `reorient-new` |
| `urdf/ros2_control.xacro` | - | four |
| `urdf/gazebo_plugins.xacro` | pnp pair; reorient pair | two |
| `config/controllers.yaml` | `reorient`, `faster-pick-place`, `pick-place-new` | v2 in `reorient-new` |
| `launch/*.launch.py`, `worlds/*.sdf`, `models/*` | `pnp.launch.py`, `pick_place.sdf` and the pnp models in both pnp folders; `reorient.launch.py`, `reorient.sdf` and the reorient models in both reorient folders | - |
| `README.md` | `reorient` = `reorient-new` | the two pick-place READMEs differ only by `faster-pick-place`'s preface |
| `HOW_CONFIG_SOLVING_WORKS.txt` | both pnp folders | - |

PROJECT_STATUS §2 and the project README claim `arm.xacro` is "byte-identical across all five
folders: one robot". By 21 Sep that was no longer true: it exists here in four versions. The
divergence was deliberate for `reorient` (SESSION2_HANDOVER round 5, and the test
`test_the_arm_xacro_divergence_from_the_other_sections_is_deliberate` in `reorient`), but it is
also the first sign of the drift that ended this generation (see the last section).

### The robot: the `*_description` packages

The robot is a Kobuki-class differential-drive base (radius 0.1775 m, deck top at 0.140 m) with a
sensor mast at the back and two 6-DOF arms mounted on the deck. `base_link` sits on the ground
under the base centre, so every z in the code is a height above the floor (`ik.py` docstring).

**What changed from the 4-DOF original, and why.** The first design had four joints per arm: a
yaw and three coplanar pitches. That can put the hand anywhere in its workspace but can orient it
only within one vertical plane, and the plane is dictated by where the hand has to be (STORY §1).
Holding an object rigidly with two hands makes both position and orientation follow the object -
`hand rotation(t) = R(t) · hand rotation(0)` - so each hand's approach axis has to rotate with the
object, and a 4-DOF wrist has no axis to do that. STORY §1 lists three failures that trace back
to it: the gripper's closing direction was set by where the hand was (objects at -37 and +42 deg
were gripped diagonally), the mid-air flip was geometrically impossible and was approximated by a
lift-then-rotate arc, and reorientation collapsed to a single arm. The changes, as the file
headers and the record give them:

* **A wrist roll (5 DOF).** The header of `robot.urdf.xacro` still records this intermediate
  step: a roll about the approach axis frees the gripper's spin, which fixed grasping at any
  object angle, but the approach direction stays trapped in the arm's plane (STORY §1 "Why 6 and
  not 5").
* **A spherical wrist (6 DOF): J4 roll (x), J5 pitch (y), J6 roll (x), with all three axes
  meeting at the wrist centre.** This keeps the inverse kinematics closed form (see `ik.py`). The
  flip needed 124-128 deg of wrist pitch against a 120 deg limit, so J5 was given +/-140 deg
  (HOW_CONFIG_SOLVING_WORKS.txt §5).
* **Elbow limit 115 -> 145 deg**, which shrank the dead sphere in front of each shoulder from
  0.174 m to 0.096 m at the then 0.160 m links (`robot.urdf.xacro` header; at today's 0.180 m links
  `ik.D_MIN` computes to 0.108 m).
* **Shoulders moved to (0.080, +/-0.120, 0.240)**, chosen by a sweep of mount positions against
  36 flip configurations: the only candidate with all 36 solving and the mount 33 mm inside the
  deck edge (HOW_CONFIG_SOLVING_WORKS.txt §6). The header's "arm separation 17.75 -> 26 cm"
  predates that sweep; the file itself sets 0.24 m.
* **Lateral grasp topology**: objects lie with their long axis across the reach direction and
  each arm takes one end, so each arm stays on its own side of the centreline (header; the older
  design sent both hands to the centreline and the arms collided).
* **Links 0.160 -> 0.180 m** (reach limit 0.320 -> 0.360 m). At 0.160 the lift and the
  base-clearance windows overlapped by 4 mm against a +/-10 mm aim correction (STORY §2).
* **LiDAR 0.46 -> 0.68 m and walls 0.60 -> 0.90 m**, because the robot was scanning its own
  wrists (STORY §2).
* **Fingers 55 -> 80 mm** so they straddle the object's equator (ERROR_CATALOGUE E29, closed 19 Sep).
* **J1-J3 effort 6 -> 12 N·m** (E26 mitigation, 19 Sep), and force sensing added:
  four finger contact sensors, two wrist force/torque sensors and a base IMU (SESSION2_HANDOVER).

| Joint | Axis | Limit | Effort (shared file / `reorient-new`) | Damping |
|---|---|---|---|---|
| J1 yaw | z | +/-150 deg (2.618 rad) | 12 / 12 N·m | 0.7 |
| J2 shoulder pitch | y | +/-115 deg (2.007) | 12 / 12 | 0.7 |
| J3 elbow pitch | y | +/-145 deg (2.531) | 12 / 12 | 0.7 |
| J4 wrist roll | x | +/-180 deg | 3.5 / 12 | 0.5 |
| J5 wrist pitch | y | +/-140 deg (2.443) | 3.5 / 12 | 0.5 |
| J6 tool roll | x | +/-180 deg | 3.0 / 12 | 0.5 |
| finger (prismatic, x2 per hand) | palm y | 0.008-0.065 m | 3 N (`faster-pick-place`), 6 N (`pick-place-new`, `reorient`), 6 N left / 1.5 N right (`reorient-new`) | 0.5 |

All arm joints have a velocity limit of 3.0 rad/s; the fingers 0.10 m/s.

#### `robot.urdf.xacro` - the top-level robot and every geometry constant

The file that the launch expands with `xacro`. It declares every dimension as a property,
includes the other five xacro files, and instantiates the base, the mast, the two arms
(`reflect` +1 for left, -1 for right), `ros2_control` and the Gazebo plugins. Its constants are
what `ik.py` and `collision.py` must mirror; the suites catch drift (`test_collision_model_agrees_with_the_ik`,
`test_the_robot_cannot_see_its_own_arms`, and in `reorient-new` the gripper tests that read this
file directly).

Key constants:
- `base_radius` 0.1775, `base_body_z0` 0.020, `base_body_top` 0.125, `deck_top_z` 0.140; wheels
  radius 0.038, width 0.030, separation 0.230; casters radius 0.019.
- `arm_mount_x` 0.080, `arm_mount_y` 0.120, `shoulder_z` 0.240.
- `L1` = `L2` = 0.180, with the comment recording why they grew from 0.160 (the 4 mm lift window).
- `LG` 0.070, wrist centre to grasp point.
- `yaw_lim`, `pitch2_lim`, `pitch3_lim`, `wpitch_lim`, `wroll_lim` as in the table above;
  `finger_travel` 0.065.
- `mast_x` -0.100; `lidar_z` 0.68, with the comment explaining that at 0.46 the LiDAR was 20 mm
  above the robot's own wrists and the wall fit read them as wall (rms 105 mm), and that the arms
  can reach 0.240 + 0.320 + 0.05 = 0.610 m (a figure computed with the old 0.160 links);
  `cam_x` -0.075, `cam_z` 0.420, `cam_pitch` 0.2618 (15 deg down).

Versions: both pick-place folders share one copy (robot name `pnp_bimanual`, header line "6 DOF
per arm (spherical wrist)"). `reorient` differs only in the robot name `reorient_bimanual`, the
package paths and a header that still says "5 DOF per arm". `reorient-new` adds the grip
asymmetry: `arm_6dof side="left" ... finger_effort="6.0"` and `side="right" ... finger_effort="1.5"`,
with a comment that the left hand "grips the object at its centre". That comment describes a
centre grip that DESIGN.txt records as built and then rejected; the code grips both ends.

#### `arm.xacro` - the 6-DOF arm macro (four versions)

One macro, `arm_6dof(side, reflect)`, builds one arm. The version in `faster-pick-place` is the
file SESSION2_HANDOVER.txt identifies by md5 (3889235a) as shared by "the other five" sections;
it is described first, then what each other folder changed.

**The shared arm (`faster-pick-place`).** The header states the conventions `ik.py` must match:
positive J2/J3/J5 pitch rotates down (right-hand rule about +y), the grasp point is LG = 0.07 m
beyond the wrist centre along the tool x axis, and fingers are prismatic along the palm's local y
with positive meaning open.

- `${side}_shoulder_link` - a 0.10 m riser cylinder (radius 0.020, 0.16 kg) on J1, which sits on
  the deck at `(arm_mount_x, reflect*arm_mount_y, deck_top_z)`. The J1 comment records why the
  effort went from 6.0 to 12 N·m: the shoulder pitch needs 2.17 N·m static and 3.74 N·m with a
  0.5 kg payload, and "arms did not converge, left_j5 off 0.642" looked like saturation (E26).
- `${side}_upper_arm_link` - a box `L1` x 0.045 x 0.032 (0.16 kg) plus a joint-housing cylinder;
  J2 sits 0.100 m above the deck at z 0.240.
- `${side}_forearm_link` - a box `L2` x 0.038 x 0.028 (0.15 kg); J3 at `L1` along the upper arm.
- `${side}_wrist_roll_link` (J4 at `L2`), `${side}_wrist_pitch_link` (J5) - small cylinder and
  sphere; all three wrist joint origins coincide, "which is what decouples position from
  orientation".
- `${side}_palm_link` on J6 - a hub cylinder and the palm plate, a box 0.022 x 0.140 x 0.040 at
  x = 0.032. The plate's wide 140 mm axis is the finger-travel axis (across the object).
- A `force_torque` sensor on J6 publishing `/ft/<side>` at 100 Hz, measuring everything distal.
- The `finger` sub-macro, used twice per hand (`l` with faxis +1, `r` with -1): a plate
  0.080 x 0.012 x 0.030 starting 0.030 m out from the wrist, so the tips reach 0.110 m from the
  wrist and 0.040 m past the grasp point. The long comment keeps the history: 0.075 m long it drove
  the tips 9-19 mm into the floor; 0.055 m long it left them 10 mm above the object's axis, so
  every contact was on the upper curve, wedging a cylinder down out of the grip with a 1.27x
  friction margin (E29); at 0.080 m it spans z 0.030-0.110 about an axis at 0.045, straddles the
  widest point, and the friction margin rises to about 2.7x. The prismatic joint is limited to
  0.008-0.065 m at 3 N; the effort comment records 30 N -> 8 N -> 3 N, because four fingers at
  8 N applied 0.30 m ahead of the wheel axle tipped the base (E4). Each finger has mu 1.8 and a
  `contact` sensor on its collision.

**`pick-place-new`** differs in one line: finger effort 6.0 N, "ported from reorient ... The
ridged jaw was NOT ported - see the note in the test suite". No such note exists in
`pick-place-new/src/pnp_behavior/test/test_task.py`, and `crosscheck.py` reports this change as E4
open (it requires 5 N or less).

**`reorient`** adds the trapezoidal ridged jaw and 6 N fingers. Properties `RIDGE_W` 0.015,
`RIDGE_X` 0.065, `RIDGE_H` 0.006; each finger gets two 8 mm ridge boxes standing 6 mm proud of the
pad at link x 0.050 and 0.080. The comments record two corrections: the ridges were first centred
on the pad's own midpoint (0.040), which left the upper ridge 47 mm off the object "in free air"
(STORY §3 gripper table); and the torque they were built for (0.375 N·m, the horizontal case)
turned out not to apply, the real single-hand requirement being 0.110 N·m, so the jaw was kept
for resisting roll about the object's axis and taking the margin from 0.98x to 2.4x.

**`reorient-new`** rewrote the gripper (DESIGN.txt records each step):
- The macro takes `finger_effort:=6.0`, and `robot.urdf.xacro` passes 6.0 for the left hand and
  1.5 N for the right. This is the **asymmetric grip**: two rigid grasps on one rigid object form
  an over-constrained closed chain; one wrist carrying a 4.41 N object read 19.5 N. A weak support
  hand can transmit only about mu·N of shear before it slides, so the internal force is capped by
  construction (STORY §3 "The closed-chain fight"; DESIGN.txt change 3).
- The wrist efforts J4-J6 went from 3.5 / 3.5 / 3.0 to 12 N·m (DESIGN.txt change 2). MASS_BUDGET.md
  §3 later called this a 25x over-specification (0.54 N·m needed) and an error.
- The ridges are removed and the pad is 0.080 x 0.012 x **0.040**: 40 mm along the object's
  axis. DESIGN.txt records 30 -> 60 mm (to resist gravity tipping the far end once one hand is
  alone; the resisting moment is N·a, set by pad length, not by friction) and then 60 -> 40 mm,
  because the 60 mm pad overhung the object's end under 0.19 rad of wrist error. The file's pad
  comment still says 0.060. Pads are mu 2.2 ("silicone").
- A **distal phalanx** per finger: `${side}_finger_${fprefix}_tip_link`, a 0.022 x 0.012 x 0.040
  box (0.012 kg) hinged at x 0.080 on the proximal plate by the revolute `..._tip_joint`, axis
  `(0, 0, -faxis)` so positive always curls inward, limit 0-0.70 rad, effort `finger_effort`.
  The comment explains why: the object's equator is grip_dz + LG = 95 mm down the finger for any
  radius and the rigid plate ends at 110 mm, so it could never get under the widest point; a
  hinged tip curls inward as the hand closes and the two fingers close into a basket (STORY §3
  "Where it is now"). In hardware one tendon and a spring would drive it; here it is commanded in
  step with the closure (`_curl_for` in `task_node.py`), "because passive spring joints are not
  dependable across Gazebo physics engines". STORY §3 quotes a 30 mm segment; the shipped 22 mm
  comes from the floor-clearance fault recorded in `test_the_fingertips_clear_the_floor_with_the_hand_OPEN`.
- A 30 mm **suction cup** per finger, flush with the pad face at `RIDGE_X_CUP` 0.065 (the
  equator). F = P·A = 60 kPa x pi(0.015)^2 = 42 N per cup. Flush on purpose: a cup 1 mm proud was
  caught holding the pad off the object. The cup's `<visual>`/`<collision>` sit inside the
  `<gazebo reference>` block; DESIGN_7DOF.md (27 Sep, round 2) later found that Gazebo cannot
  parse URDF geometry there, so the cups were never built. The suction itself is modelled by the
  DetachableJoint, not by this geometry (see `engage_grasp`).

#### `base.xacro` - the Kobuki base (identical in all four folders)

Two inertia helper macros and the base macro.
- **`cyl_inertial(m, r, h, *origin)`**, **`box_inertial(m, x, y, z, *origin)`** - emit an
  `<inertial>` with the solid-cylinder or solid-box inertia tensor for the given mass and size.
- **`kobuki_base`** - `base_footprint` (fixed to `base_link` at the ground), the base cylinder
  from z 0.020 to 0.125 (3.2 kg) with a cosmetic red bumper ring, the `deck_link` disc at 0.140
  (0.4 kg), two continuous drive wheels at y +/-0.115 (the `drive_wheel` sub-macro, mu 1.0) and
  frictionless front and rear caster spheres at x +/-0.15 (the `caster` sub-macro).
- A base IMU on `base_footprint`, `/imu` at 100 Hz. Its comment gives the reason: roll and pitch
  of the base are the lift-off fault measured directly, because the arm works 0.30 m ahead of the
  wheel axle. It feeds `check_base_level` and the protective stop.

#### `mast_sensors.xacro` - mast, LiDAR and camera (identical in all four folders)

- **`mast_sensors`** - `mast_link` at `(mast_x, 0, deck_top_z)`: two rods of radius 0.020 at
  y +/-0.099 running up to `lidar_z - 0.015`, a crossbar and a forward camera bracket (0.45 kg).
  The comment records the rods going from 0.012 to 0.020 m radius when the LiDAR moved to 0.68 m;
  its remark that `collision.py` models one central cylinder is out of date (`collision.MAST_Y`
  models the two rods). `lidar_link` at `(mast_x, 0, lidar_z)` carries a `gpu_lidar`: 360 samples
  over 360 deg, 10 Hz, range 0.12-8.0 m, topic `scan`. `camera_link` at `(cam_x, 0, cam_z)` pitched
  15 deg down: 640 x 480, 69 deg horizontal field of view, 15 Hz, topics `camera`/`camera_info`.
  No node in this generation reads the camera; it is bridged for the later perception sections.

#### `ros2_control.xacro` - joint interfaces (four versions)

Declares the `gz_ros2_control/GazeboSimSystem` hardware and one `<joint>` per controlled joint.
The hardware parameter `position_proportional_gain` 1.9 turns position error into a velocity:
"there is no PID anywhere in this robot", every joint is a first-order lag of about 0.53 s at
gain 1.9 (STORY §3 "The closed-chain fight").

- **`ctrl_joint(name, init:=0.0)`** - a position command interface and position/velocity state
  interfaces, with `initial_value` set to `init`.
- **`finger_if(name)`** (`init:=0.060` in `reorient-new`) - the same for a finger joint.
- **`bimanual_ros2_control`** - the system block: the twelve arm joints and four finger joints.

Every version passes each arm joint its travel-pose angle as `init` (left
`[-0.6202, -1.9871, 1.6451, 0.0, 1.9129, -2.1910]`, right with J1 and J6 mirrored), so the arms
load already parked. The comment in three of the versions tells why: with every joint at 0.0 both
arms loaded straight out (each hand 0.524 m from the base centre), the first command was a 126 deg
step, at gain 6.0 the arm whipped (36.8 N at an empty wrist), the protective stop froze it
extended, and `face()` rotated the base like a windmill - the bottle ended 3.153 m away and the
wall fit fell from 165 beams to 9 (STORY §3 "The startup windmill"; 20 Sep run).

Differences: `faster-pick-place` carries both the parked-start comment and "GAIN BACK TO 1.9", the
record that it had been raised to 6.0 (its README still says 6.0). `reorient` has "GAIN 1.9, AND
LEAVE IT THERE": 6.0 tracked three times better on paper (right_j4 off 0.151 rad against 0.448)
but made the arm ring, the base shake and the robot walk. `pick-place-new` has the parked `init`
values with none of the comments. `reorient-new` adds the four `..._tip_joint` interfaces with
`init` 0.0, and a comment recording that a velocity command interface added as feedforward made
tracking worse (worst wrist errors 0.299/0.256/0.213 -> 0.621/0.513/0.470 rad), because the plugin
then applies two targets to one joint; it was reverted (DESIGN.txt, 22 Sep 18:15 revision, item 3).

#### `gazebo_plugins.xacro` - drive, grasp welds and the control plugin (two versions)

- **`bimanual_gazebo`** - the `DiffDrive` system (wheel separation 0.230, radius 0.038, `/cmd_vel`,
  `/odom` at 50 Hz, TF on `/tf_gz`, `max_angular_acceleration` 1.5), the grasp welds, and the
  `gz_ros2_control` plugin pointed at `config/controllers.yaml` with gain 1.9.
- **`grasp_joint(obj)`** - one `DetachableJoint` per object between `left_palm_link` and the
  object's `link`, with `/grasp/<obj>/attach`, `/detach` and `/state` topics. It carries
  `<suppress_initial_attach>true</suppress_initial_attach>`: without it every object was welded to
  the palm from t = 0 and hung in mid-air (E1).

The pick-place copy declares welds for `bottle`, `can` and `box`; the reorient copy for `bottle`
and `box`. Only the left palm carries the weld, which is why section B's flip is arranged so the
left hand ends on top (see `choreography.py` in section B).

#### `config/controllers.yaml` - the controller manager (two versions)

`update_rate` 200 Hz with sim time. `left_arm_controller` and `right_arm_controller` are
`joint_trajectory_controller/JointTrajectoryController`s over J1-J6 of each arm, position command,
position and velocity state, `allow_partial_joints_goal: false`,
`allow_nonzero_velocity_at_trajectory_end: true`, `stopped_velocity_tolerance` 0.5 and `goal_time`
0.0. `gripper_controller` is a `position_controllers/JointGroupPositionController` - a plain
position forwarder with no trajectory, which is why the task nodes ramp every gripper command (E5).
In `reorient-new` its joint list has eight entries: the four closures, then the four distal
`..._tip_joint`s, and `grippers()` publishes eight values in that order.

#### Package files of `*_description` and `*_gazebo`

`CMakeLists.txt` installs `urdf/` and `config/` (description) or `worlds/`, `models/` and
`launch/` (gazebo) into the package share directory. The `package.xml` files list the runtime
dependencies (xacro, robot_state_publisher, the controllers, gz_ros2_control, ros_gz_sim,
ros_gz_bridge). Their description texts are stale ("Section A: 5-DOF ... two 4-DOF arms" in
`reorient_description`, "Section A world" in `reorient_gazebo`).

#### What the 6-DOF mass budget found (MASS_BUDGET.md)

MASS_BUDGET.md is the 6-DOF baseline that the 7-DOF budget is compared against. Computed for
L1 = L2 = 0.180, LG = 0.070, a 0.45 kg object and a 0.29 kg hand:
- the simulated link masses (0.07 kg for a 180 mm link) are 5-10x lighter than real hardware, so
  the model is fit for kinematics and clearance only (§2);
- continuous torque needed: wrist 0.54 N·m, elbow 3.06 N·m, shoulder 5.68 N·m (§3). The 12 N·m
  wrists of `reorient-new` are over-specified by about 25x, from a torque-saturation diagnosis
  later retracted;
- the shoulder does not close: 5.68 N·m needed against 3.53 N·m continuous from the best servo in
  the class; a gravity counterbalance spring (about $30 and 120 g) closes it, shorter links and a
  lighter payload do not (§5);
- with both arms fully extended and loaded the robot tips forward by 18.5 mm; at the 0.30 m flip
  station the margin is 19.1 mm (§11);
- the jaw captures +/-15 mm, and three measured error terms (parking 9.0 mm, heading residual
  2.4 mm, wrist lag 6.6 mm) already root-sum-square to 11.4 mm, 76% of the window, with five terms
  unquantified (§15). STORY §6 calls this the result that reframes the debugging history.

### The shared behaviour library

Four ROS-free modules sit under `<pkg>_behavior/<pkg>_behavior/` in every folder. `ik.py` and
`wall_ref.py` are byte-identical in all four folders; `collision.py` and `arm_commander.py` exist
in a first version shared by three folders and a second version in `reorient-new`. The package
name differs (`pnp_behavior`, `reorient_behavior`) but the files do not.

#### `ik.py` - closed-form 6-DOF inverse kinematics with a spherical wrist

Identical in `reorient`, `reorient-new`, `faster-pick-place` and `pick-place-new` (md5 b51c4f44).
Pure Python and `math`, so the whole motion plan can be proven feasible offline
(HOW_CONFIG_SOLVING_WORKS.txt). Used by `collision.py`, `arm_commander.py`, both choreographies,
both task nodes, the harnesses and the suites. Its docstring states the reason for six axes and
the three-step solution; STORY §1 gives the same argument with the measured proof.

Frames: `base_link` on the ground under the base centre, x forward, y left, z up. A tool rotation
matrix has columns (approach, finger-closing axis, third axis).

Key constants:
- `SHOULDER_X` 0.080, `SHOULDER_Y` 0.120, `SHOULDER_Z` 0.240 - the J2 pitch centre ("MUST match
  the robot description xacro").
- `L1` = `L2` = 0.180, `LG` 0.070.
- `YAW_LIM` 150 deg, `PITCH2_LIM` 115 deg, `PITCH3_LIM` 145 deg, `W_ROLL_LIM` 180 deg,
  `W_PITCH_LIM` 140 deg ("120 was too small").
- `D_MIN = sqrt(2·L1²·(1 - cos(pi - PITCH3_LIM)))` - the closest the elbow can fold; 0.108 m at the
  current links (the "0.096 m" in the comment is the 0.160 m figure).
- `DOWN` = -pi/2 (not used by the other modules in this generation).

Functions:
- **`IKError`** - the exception every infeasible solve raises, with a message naming the reason
  (beyond reach, dead zone, which limit).
- **`mat_mul`, `mat_vec`, `transpose`, `rot_x`, `rot_y`, `rot_z`, `cross`** - 3x3 list-of-lists
  helpers: product, matrix-vector product, transpose, elementary rotations, cross product.
- **`_unit(v)`** - normalise, raising `IKError('degenerate axis')` below 1e-12.
- **`frame(approach, finger)`** - build a tool rotation from an approach axis and a finger axis,
  orthogonalising the finger axis against the approach (Gram-Schmidt) and completing the third
  column with a cross product.
- **`tool_down_fingers_along(axis_angle)`** - the grasp orientation for a lying object: approach
  straight down, finger-closing axis horizontal and perpendicular to the object's axis at
  `axis_angle`, so the two fingers straddle it.
- **`shoulder(side)`** - the J2 centre for `side` +1 (left) or -1 (right).
- **`solve(p, R, side, prefer_elbow_up=True)`** - the inverse kinematics. (1) The wrist centre is
  `W = p - LG·approach`. (2) J1 = atan2 of W's horizontal offset from the shoulder; reject beyond
  `YAW_LIM`, beyond reach `L1 + L2` or inside `D_MIN`. J2 and J3 come from the cosine rule on the
  two-link chain: `alpha` is the angle at the shoulder, `beta` at the elbow, `gamma` the elevation
  of W; for each elbow branch (elbow up first) the upper-arm elevation is `e2 = gamma ± alpha`, the
  forearm elevation `e3 = e2 ∓ (pi - beta)`, and `q2 = -e2`, `q3 = e2 - e3` (positive pitch is
  down). (3) The forearm frame `Ra` at the wrist is built from `q1` and `e3`; the residual
  `Rw = Raᵀ·R` is split as X-Y-X Euler angles: `q5 = acos(Rw[0][0])`, `q6 = atan2(Rw[0][1], Rw[0][2])`,
  `q4 = atan2(Rw[1][0], -Rw[2][0])`, with the equivalent branch `(q4 + pi, -q5, q6 + pi)`; at the
  singularity (sin q5 ≈ 0) q4 is set to 0 and the roll is taken into q6. Wrist angles are wrapped
  with `math.remainder` and the first candidate inside the limits is returned as `[q1..q6]`. There
  is no iteration and no tolerance, "a failure is a true geometric impossibility".
- **`fk(q, side)`** - forward kinematics, the exact inverse: wrist centre from the two link
  elevations, `R = Ra · Rx(q4) · Ry(q5) · Rx(q6)`, grasp point `W + LG·approach`. Returns
  `(p, R)`.
- **`reachable(p, R, side)`** - True if `solve` does not raise. (No module or test in these four
  folders calls it.)

#### `wall_ref.py` - the robot's pose from two LiDAR walls

Identical in all four folders (md5 ce24d937). The fixed base only rotates, about 530 deg over a
section A run; wheel slip made the odometry heading drift about 29 deg per run (E13) and also
translated the base (E14). A flat wall gives an absolute heading; a second, perpendicular wall
makes x and y observable too. Written for section A and ported into section B unchanged on 19 Sep
(ERROR_CATALOGUE "SECTION B REBUILT"; the port is `_b1.py`). Used by both task nodes' `relocalise()`
and `aim()`, and by the harnesses (`synth_scan`). The docstring says the LiDAR sits at 0.46 m; it
has been at 0.68 m since the self-scanning fault (STORY §2).

Key constants:
- `WALL_NORMAL_AZIMUTH` 0.0 - wall A's inward normal in the world.
- `WALL_A_X` 0.46, `WALL_B_Y` 0.46 - wall A is the plane x = -0.46, wall B the plane y = -0.46.
  **These are the wall centres, not the faces.** Both walls are 20 mm boxes centred at -0.46, so the
  faces the LiDAR sees are at -0.45; every pose fix in this generation is therefore 10 mm off in x
  and in y. The fault survived because the harnesses' fake LiDAR scans walls placed at these same
  constants; it was found on 27 Sep in the 7-DOF work (STORY §10, DESIGN_7DOF.md "27 September").

Functions:
- **`scan_points(ranges, angle_min, angle_increment, range_min, range_max, band=None)`** - valid
  returns as `(x, y, bearing, range)` in the LiDAR frame, dropping None, non-finite and
  out-of-range beams and anything outside the optional `band`.
- **`fit_line(points)`** - total-least-squares line fit through the smaller eigenvector of the 2x2
  scatter matrix, returning `(normal_bearing, distance)` with the normal pointing back towards the
  origin; at least 8 points. The docstring gives the reason for TLS over `y = mx + c`: the latter
  blows up for a wall parallel to the y axis, which is this wall when faced squarely.
- **`wall_fit_quality(points, normal_bearing, distance)`** - RMS point-to-line distance, the number
  to gate on.
- **`heading_from_scan(..., band, max_rms=0.02, min_beams=12, max_spread=150 deg)`** - heading from
  wall A alone: reject too few beams, a return set spanning more than 150 deg (using the gap-based
  spread when the set wraps through +/-pi), a failed fit or rms above 20 mm; otherwise the heading
  is `-normal_bearing`. Kept for the single-wall tests.
- **`_fit_rms(points)`** - `fit_line` plus its rms, as `(bearing, distance, rms)`.
- **`pose_from_scan(..., lidar_offset=(-0.10, 0.0), band, max_rms=0.02, min_beams=24, min_each=10,
  expect_heading=0.0)`** - the full pose `(x, y, heading)`. Points are split between the walls by
  the heading prior: wall A is seen along bearing `pi - expect_heading`, wall B along
  `-pi/2 - expect_heading`, and each point goes to the nearer look direction (the nested
  **`angdiff(x, y)`** is the absolute wrapped difference). Two refinement passes then reassign each
  point to whichever fitted line it is closer to. Wall A is rejected if its normal is more than
  60 deg from the prior; wall B likewise, or if its rms fails. Heading is `-bearing_A`; the LiDAR
  position is `(dist_A - WALL_A_X, dist_B - WALL_B_Y)` and the base position subtracts the rotated
  mast offset. The docstring records two failures it replaces: a search for the corner "failed
  almost every time in simulation" (nine in ten), and an earlier partial result `(x, None,
  heading)` crashed the first caller (E18). A pose is complete or `None`.
- **`aim_target(pose_fix, azimuth, radius, nominal_reach, nominal_axis=pi/2)`** - the pure
  decision function: with no fix, the nominal `(reach, 0, axis, False)`; with a malformed fix it
  raises `ValueError`; otherwise the world target `radius·(cos az, sin az)` in the base frame and
  the tangential axis `az + pi/2 - heading`, flagged `True`. Both of section A's runtime bugs (the
  stale fix, E17, and the partial fix, E18) lived in this logic.
- **`world_to_base(point, pose)`** - rotate and translate a world point into the robot frame.
- **`synth_scan(true_heading, wall_x, half_width, lidar_xy=(-0.10, 0), n=360, ..., noise, seed,
  base_xy, wall_b_y, wall_b_span)`** - a synthetic 360-beam scan of wall A (x = -wall_x,
  |y| <= half_width) and optionally wall B (y = -wall_b_y over `wall_b_span`), with Gaussian range
  noise; misses return `inf`. The suites and the fake robots use it to drive the fit from a known pose.

#### `collision.py` - the capsule body model (two versions)

v2 lives in `reorient-new` (md5 bba0e0f4, 488 lines) and is documented in full here; v1 (md5
1bc9b31b, 338 lines) is byte-identical in `reorient`, `faster-pick-place` and `pick-place-new` and
is v2 minus the additions listed at the end.

Why it exists (module docstring): every earlier offline test treated a gripper as a point and
checked only that two grasp points were reachable and 50 mm apart; a hand is a body 140 mm across
with long fingers, and in simulation the forearms passed through each other, fingers went below
the floor and arms swept through the base "while 54 point-based checks passed". Every link is
modelled as one or more capsules (a segment plus a radius) that enclose the real box, so the check
is conservative; distances are signed clearances, negative meaning interpenetration. The suites
assert that its kinematic chain agrees with `ik.fk` to 1e-9. Used by both test suites, the
section B task node (`report_self_collision`), `crosscheck.py`, and by the sweeps that chose the
flip station.

Key constants:
- `BASE_RADIUS` 0.1775, `DECK_TOP_Z` 0.140, `BASE_BODY_TOP` 0.125; shoulder, link and `LG`
  values imported from `ik`.
- The mast: `MAST_X` -0.100, `MAST_Y` 0.099 (two rods - "modelling a single central cylinder left
  the real posts invisible"), `MAST_R` 0.030 (the URDF rods are 0.020), `MAST_TOP` 0.695.
- `LINK_CAPSULES`, in each link's own frame: shoulder riser 0-0.10 m up, radius 0.020; upper arm
  and forearm along x with the half-diagonal of their box sections (27.6 and 23.6 mm); zero-length
  wrist markers of radius 0.020; the palm hub (0-0.030 along x, radius 0.018) and the palm plate
  running along local y from -0.070 to +0.070 at x 0.032, radius 22.8 mm. The comment on the palm
  axis: "Getting this axis wrong is what made an earlier hand analysis ... come out wrong".
- `FINGER_CAPSULE` from x 0.030 to 0.110, radius 16.2 mm (the half-diagonal of a 12 x 30 mm
  plate), and `FINGERTIP_X` 0.110, so the tips reach 0.040 m past the grasp point and, with a grasp
  0.025 m above the axis, 0.015 m below it. (In `reorient-new` the pad is 40 mm wide; the coarse
  finger capsule still has the 30 mm plate's radius, while `FINGER_BOX` below uses 40 mm.)
- `DISTAL_L` 0.022 (v2) - the hinged tip segment, beyond `FINGERTIP_X`.
- `BOX_LINKS` (upper arm 32 x 45 mm, forearm 28 x 38 mm, wide along y), `FINGER_BOX` (12 x 40 mm,
  wide along z), `PALM_BOX` (22 x 40 mm, filled along z) (v2). The note on `PALM_BOX` records a
  bug fixed here: filling the row along y stretched the 140 mm plate to 258 mm and invented a
  -1.8 mm breach against the base (DESIGN_7DOF.md "Two model bugs").
- `BODY_CHAIN` ('shoulder', 'upper_arm', 'forearm', 'palm', 'finger') and `THIN_HALF` (v2), the
  real half-thickness of each body in its thin axis. DESIGN_7DOF.md records that `THIN_HALF` held
  half the WIDE axis for the upper arm (0.0225) and forearm (0.019); `reorient-new` still carries
  those values (the 7-DOF copy has 0.016 and 0.010).

Functions:
- **`_half_diag(a, b)`** - radius of a capsule enclosing an a x b rectangle.
- **`finger_reach(curl=0.0)`** (v2) - how far the fingertip reaches past the wrist:
  `FINGERTIP_X + DISTAL_L·cos(curl)`. The comment explains why the floor checks need it: the finger
  is longest with the hand open, exactly when it descends onto a floor-lying object, and sizing the
  segment without this "gave a tip sitting exactly at floor level while the suite still reported
  13.8 mm".
- **`_add`, `_sub`, `_scale`, `_dot`, `_norm`** - 3-vector helpers.
- **`_apply(T, p)`**, **`_compose(A, B)`** - apply an `(R, t)` transform to a point; compose two
  transforms.
- **`segment_distance(p0, p1, q0, q1)`** - shortest distance between two 3D segments, handling a
  segment that is a point (the wrist markers) and parallel segments, with one clamped refinement of
  the parameter `s`.
- **`link_frames(q, side)`** - the world transform of each arm link frame, following `arm.xacro`
  joint by joint: mount at the deck with Rz(q1), J2 0.100 m above it with Ry(q2), J3 at `L1` with
  Ry(q3), J4 at `L2` with Rx(q4), J5 Ry(q5) and J6 Rx(q6) at the same point. The palm frame's x is
  the approach axis and its y the finger-travel axis, matching `ik.frame`.
- **`arm_capsules(q, side, finger_pos=0.0)`** - every link capsule in world coordinates, plus the
  two finger capsules offset `±finger_pos` along the palm's y.
- **`object_capsule(centre, axis_angle, length, radius, theta=0.0)`** - a held object as a capsule,
  its axis tilted by `theta` about the horizontal perpendicular (`theta = pi/2` is upright).
  Nothing in these folders calls it, so held objects are never passed to `check_pose` here.
- **`_row(a, b, thin, wide, axis, n=3)`** (v2) - `n` capsules of radius `thin/2` along a..b, spread
  across the wide axis, so a flat box is represented as flat.
- **`arm_capsules_fine(q, side, finger_pos=0.0)`** (v2) - `arm_capsules` with the upper arm,
  forearm, palm plate and fingers decomposed by `_row`. Why (the comment above it): a circular
  capsule around the 12 mm finger plate is 42 mm across, and that 20 mm of slop "made every
  self-collision and arm-arm figure a BRACKET rather than a number" (STORY §8 "The deeper fix").
  With it, the 6-DOF cycle measured -19.6 mm (bottle) and -19.7 mm (box), 23 and 21 of 94
  arm-poses intersecting - the measurement that confirmed the seventh axis.
- **`_body_rank(name)`** (v2) - the index of a capsule's body in `BODY_CHAIN`, or -1.
- **`self_clearance(caps, optimistic=True)`** (v2) - the worst clearance between non-adjacent
  bodies of one arm and the pair responsible. It drops zero-length capsules (they are joints, not
  bodies), ranks bodies along the real chain (palm attached to forearm), skips pairs adjacent in
  it, and with `optimistic=True` replaces each radius by the body's `THIN_HALF`, giving a lower
  bound on interference; a collision is certain only where the optimistic bound is negative. The
  comment above it lists the four wrong inline copies it replaced - zero-length wrist capsules
  giving a constant -43 mm, a ranking that made forearm and palm non-adjacent (-41.6 mm), a lookup
  of `THIN['fingerL']` where the key was `'finger'` (14 mm too pessimistic), and palm hub against
  forearm (every waypoint "blocked") - which is STORY §8's "one calculation written four times".
  Recomputed for this guide on the `reorient-new` bottle flip: optimistic coarse bound +22.6 mm at
  0 deg, -3.3 mm at 70 deg and -11.2 mm at 90 deg; with `arm_capsules_fine` -19.6 mm at 90 deg,
  always the forearm against the left finger.
- **`arm_arm_clearance(caps_left, caps_right, ignore_shoulders=True)`** - worst clearance between
  the two arms, skipping the shoulder-shoulder pair (bolted 240 mm apart).
- **`floor_clearance(caps, floor_z=0.0)`** - lowest capsule endpoint minus radius.
- **`base_clearance(caps, radius, top_z)`** - capsule endpoints below the deck against the base
  cylinder (shoulder capsules skipped). It tests endpoints only, not whole segments.
- **`mast_clearance(caps)`** - every capsule against both mast rods.
- **`check_pose(ql, qr, finger_pos=0.0, obj=None, floor_z=0.0)`** - the full report for one instant:
  arm-arm, floor, base and mast clearances with the bodies responsible, and for a held object its
  floor clearance and its clearance to the far links (palm, finger and wrist capsules skipped,
  since they hold it), plus `worst` and `worst_name`.
- **`check_waypoints(pairs, finger_pos=0.0, obj_of=None, floor_z=0.0)`** - IK on both arms at every
  waypoint pair (IK failures skipped - reachability is tested separately) and `check_pose` on each;
  returns `(worst, detail, index)`.

**v1 (`reorient`, `faster-pick-place`, `pick-place-new`).** The same module without `DISTAL_L`,
`finger_reach`, `BOX_LINKS`, `FINGER_BOX`, `PALM_BOX`, `_row`, `arm_capsules_fine`, `BODY_CHAIN`,
`THIN_HALF`, `_body_rank` and `self_clearance`; every other definition is textually the same.
Its 18 defs are: `_half_diag`, `_add`, `_sub`, `_scale`, `_dot`, `_norm`, `_apply`, `_compose`,
`segment_distance`, `link_frames`, `arm_capsules`, `object_capsule`, `arm_arm_clearance`,
`floor_clearance`, `base_clearance`, `mast_clearance`, `check_pose`, `check_waypoints`. What
changed and why: v1 never checked an arm against itself, so the finger pressing into its own
forearm, which the operator saw on screen, was invisible to every test (DESIGN.txt 23 Sep (2)
"KNOWN OPEN FAULT"); v1's circular capsules could only bracket that fault; and v1 knew nothing of
the distal phalanx, so its floor figures described the proximal plate alone (STORY §5).

#### `arm_commander.py` - waypoint pairs to `JointTrajectory` messages (two versions)

v2 lives in `reorient-new` (md5 14ec71df) and is v1 plus gripper constants; v1 (md5 dfec6aad) is
identical in `reorient`, `faster-pick-place` and `pick-place-new`. The only module in the library
that imports ROS message types (`builtin_interfaces`, `trajectory_msgs`); the harnesses stub them.
Used by both task nodes.

Why velocities are set (docstring, and E7): given positions only, `joint_trajectory_controller`
interpolates linearly, a velocity step at every waypoint - the jerk seen at pickup and placing.
Given velocities too it fits a cubic spline. Every trajectory therefore carries zero velocity at
both ends and a central-difference estimate in between.

Key constants:
- `LEFT_JOINTS`, `RIGHT_JOINTS` - `left_j1`..`left_j6`, `right_j1`..`right_j6`.
- `FINGER_JOINTS` - the four prismatic finger joints, left hand first; the task nodes slice
  `[:2]` and `[2:]` per hand.
- v2: `TIP_JOINTS` - the four distal joints, same order, kept as a separate list so the contact and
  stall logic is untouched.
- v2: `CURL_CLOSED` 0.637 rad - how far the distal segment curls when the hand is shut. The comment
  above it narrates the step from 0.80 to 0.709 rad (at 0.80 the tips sat 5.9 mm inside the surface
  and levered the object off the pads, DESIGN.txt 23 Sep); the value is 0.637, the figure STORY §5
  and §8 give ("the tip bites 2.0 mm and is still 32.7 mm below the equator").
- v2: `CLOSE_REF` 0.048 - the closure at which the curl is complete; must match `close` in
  `objects.yaml`.
- v2: `SUCTION_KPA` 60.0, `CUP_RADIUS` 0.015, `CUPS_PER_HAND` 2 - the suction rating; only the
  holding hand's two cups are counted, 84.8 N against a 4.41 N object.

Functions (identical in both versions):
- **`_duration(t)`** - seconds to a `builtin_interfaces/Duration`.
- **`_velocities(q_list, dt)`** - central differences, zero at the first and last point. Zero ends
  matter because a trajectory ending with velocity leaves the controller ramping into the next
  phase, "how a smooth-looking path still produces a lurch at a phase boundary".
- **`joint_traj(names, q_list, dt, t0=1.0, with_velocities=True)`** - one `JointTrajectory`, the
  first point at `t0` and one point every `dt` seconds.
- **`pair_trajs(waypoint_pairs, dt, t0=1.0)`** - solve both arms with `ik.solve` at every waypoint
  and return two time-matched trajectories. It raises `IKError` if any waypoint is unreachable, so
  a partly valid motion is never sent: "a half-executed flip would drop the object".
- **`solve_pairs(waypoint_pairs)`** - the joint solutions only, for offline checks (no caller in
  these folders).
- **`final_positions(traj)`**, **`total_time(traj)`** - the last point as a joint-name dict, and the
  trajectory length in seconds.
- **`hold(joints, current, dt=0.25)`** - a one-point trajectory at t = 0 commanding the joints to
  stay where they are. Used by the protective stop: simply ceasing to publish does not stop the
  arm, because the controller keeps driving to the last goal - the one that was pressing.

### Section A: `faster-pick-place` and `pick-place-new`

Section A picks objects lying on the floor with both hands and places them, still lying, on a
three-slot shelf behind the robot. The base never translates on purpose; it rotates in place to
face each object and each slot. There is no perception (targets come from `config/targets.yaml`)
and no reorientation. It is the section that took "roughly 35 catalogued faults" to get working
(STORY §2; all of them in ERROR_CATALOGUE.txt), and the original `pick-place` was confirmed in
Gazebo with all three objects.

Per object the task node runs:

```
recentre -> face the object -> aim -> hover and descend -> close the fingers -> weld -> lift
-> recentre -> face the slot -> aim -> yaw-align over the slot -> lower to 16 mm above rest
-> release the weld -> settle the last 16 mm on friction -> open -> retreat -> travel pose
```

The two folders are both copies of the original `pick-place`. Their only differences:

| What | `faster-pick-place` | `pick-place-new` |
|---|---|---|
| `dt_slow` / `dt_fast` (s per 25 mm waypoint) | 1.0 / 0.7 (25 and 36 mm/s) | 2.5 / 2.0 (10 and 12.5 mm/s) |
| `grippers()` ramp / steps / settle | 0.4 s / 12 / 0.5 s | 0.8 s / 16 / 1.0 s |
| `send_pair()` convergence grace | 2.0 s | 5.0 s |
| finger effort (`arm.xacro`) | 3.0 N | 6.0 N |
| `ros2_control.xacro` | parked `init` values, with the history comments | the same values, no comments |
| `test_task.py` | 61 tests, including `test_the_arms_load_already_parked` | 60 tests, without it |
| README | a preface describing the speed changes, then the original README | the original README |

Everything else in the two workspaces is byte-identical.

#### `README.md` and `HOW_CONFIG_SOLVING_WORKS.txt`

`pick-place-new/README.md` is the section A README as it stood after the first simulation run: the
scope, the build and run commands, the verification output format, the design decisions (lateral
grasp topology; the 5-DOF wrist roll step; elbow limit 115 -> 145 deg; weld-then-close ordering,
since reversed - see `task_node.py`), the layout table, the grasp-target contract (object centre,
axis angle, grip offset, closed finger width, filled from config here and from perception or
navigation later), and a table of the five faults of the first run: welds attached at t = 0 (E1),
fingers 25-35 mm in the floor (E2), fingers stopping 8 mm short so the weld did the work (E3), a
jerk at every phase boundary (E7), and slots 20 deg apart knocking placed objects over (E9). Its
figures are out of date in several places (14 offline checks, tolerances 0.07/0.05 m, azimuths
160/180/200 deg); the code and config below are current.

`faster-pick-place/README.md` adds a preface: gain 1.9 -> 6.0, `dt` 2.5/2.0 -> 1.0/0.7 s, gripper
ramp and settle halved, grace 5.0 -> 2.0 s, and a warning that speed is "the one thing that can
reintroduce a lurch" and was unverified. The gain change was undone on 20 Sep - at 6.0 the startup
transient whipped the arms (STORY §3 "The startup windmill"; the "GAIN BACK TO 1.9" comment in its
`ros2_control.xacro`) - but the preface was not updated, and the 2.0 s grace, whose comment in
`send_pair` justifies it by the 6.0 gain, stayed. In section B the same 2.0 s grace was restored to
5.0 because at gain 1.9 "the arm simply needs longer than that to settle" (comment in the
reorient `send_pair`).

`HOW_CONFIG_SOLVING_WORKS.txt` (identical in both) explains the offline feasibility method that
chose this robot's geometry: write a motion as a continuous sequence of required hand poses,
sample it every few degrees, run IK at every sample, and call it feasible only if every sample
solves. For the flip it sweeps 4 reaches x 3 grip separations x 3 heights = 36 configurations x
37 samples x 2 arms = 2664 solves in about a second; it shows the table in which only the wrist
pitch exceeded its 120 deg limit (124-128 deg needed), the shoulder-mount sweep that chose
(0.08, 0.12, 0.24), and states the method's limits: it checks reachability and joint limits, not
collision or dynamics. "Any geometric claim about the robot should be provable without launching
the simulator."

#### `choreography.py` - the section A waypoints (identical in both pnp folders)

md5 3c87f719. Pure geometry, ROS-free; used by `task_node.py`, the harness, the suite and
`crosscheck.py`. The docstring records the redesign of 19 Sep: the old version could only grasp an
object whose axis was exactly tangential, because `face()` rotated the base until it was, which
made heading error rotate the grasp line so that "one hand met the object and the other closed on
air". Now the object's axis angle is a parameter measured from the walls, and the shelf's
tangential cradles are satisfied by a yaw rotation of the held object, done by both arms, at carry
height over the slot. It also lists what must not be broken: E19 (hand assignment pinned, never
re-sorted by y), E6 (the grasp sits `GRIP_DZ` above the object's axis; in section A the object
stays horizontal so "above" is always +z), E7 (phases continuous and sampled by distance).

Key constants: `HOVER_DZ` 0.10; `LIFT_Z` 0.34 (object centre while carried; at 0.30 the carried
underside struck a placed object's top, E10); `PLACE_CLEAR_DZ` 0.06; `PLACE_DROP` 0.016 (released
this far above resting height, E12b); `GRIP_DZ` 0.025; `END_CLEAR` 0.035 (object left beyond each
hand; must exceed the palm's 0.020 m half-extent); `MAX_STEP` 0.025 m between waypoints; `YAW_STEP`
4 deg; `TRAVEL_LEFT`/`TRAVEL_RIGHT` - the parked joint vectors, searched for body clearance
because the previous pose had the palms 45.7 mm inside each other (E8). The comment gives the hands
at (0.15, +/-0.07, 0.37); with today's 0.180 m links the same angles put them at
(0.159, +/-0.064, 0.395), 0.171 m from the base centre, still inside the 0.1775 m base.

- **`grip_half_separation(length, end_clear=END_CLEAR)`** - half the hand spacing: `length/2 -
  end_clear`, so each hand sits about 15% in from its end.
- **`left_sign(psi)`** - which end the left arm takes, decided once from the pick yaw: +1 (the end
  at `centre + s·axis`) when sin(psi) >= 0. This value is carried unchanged through every phase,
  "including the yaw rotation, which is precisely where re-deciding would flip it" (E19).
- **`_stations(cx, cy, cz, psi, s, sign_left)`** - the two hand poses gripping the ends of an object
  with axis `psi`, both with `ik.tool_down_fingers_along(psi)`; `cz` is already the grasp height.
  No sorting by design.
- **`_n_for(start, end)`** - samples for a straight leg: the larger hand travel divided by
  `MAX_STEP`, at least 2.
- **`_leg(start, end, n=None)`** - linear interpolation between two station pairs, excluding the
  start, so each phase begins at the pose the arm already holds and a seam adds no step.
- **`approach_waypoints(cx, cy, gz, psi, s, sign_left, hover_dz)`** - the hover pose, then the descent
  onto the two ends.
- **`lift_waypoints(cx, cy, gz, psi, s, sign_left, lift_z)`** - straight up from the grasp to
  `lift_z + GRIP_DZ`.
- **`yaw_waypoints(cx, cy, psi_from, psi_to, s, sign_left, lift_z)`** - the yaw alignment: both hands
  orbit the object's centre at carry height while their tool frames rotate with it, sampled every
  `YAW_STEP` so the step is bounded however large the turn. "Neither arm can do it alone without the
  object slipping."
- **`place_waypoints(cx, cy, pz, psi, s, sign_left, lift_z, drop)`** - lower from carry height to
  `drop` above the resting height, where the weld is released above the barrier crest (E12b).
- **`settle_waypoints(cx, cy, pz, psi, s, sign_left, drop)`** - the last `drop` after release,
  fingers still closed: a chamfer can only steer a free body.
- **`retreat_waypoints(cx, cy, pz, psi, s, sign_left, clear_dz)`** - lift the opened hands straight
  up off the placed object.
- **`full_cycle(reach, cz, place_z, psi_pick, psi_place, length, end_clear, lift_z, drop)`** - every
  waypoint of one cycle at `(reach, 0)`, mirroring the task node including the single pinned
  `sign_left`; for offline validation.
- **`max_step(pairs)`** - largest distance either hand moves between consecutive waypoints.
- **`is_continuous(pairs, max_jump=1.5·MAX_STEP)`** - True if no hand jumps more than 37.5 mm; a
  jump is invisible to reachability and appears in simulation as a lurch.

#### `task_node.py` - the section A state machine (`pick-place-new` in full, then `faster-pick-place`)

md5 d3853d63 (`pick-place-new`, 953 lines). One ROS node, `task_node`, that runs the whole section
in a background thread. It commands the arms, the fingers, the welds and the base, and checks its
own outcome at each step against ground truth.

Subscribes: `/odom` (Odometry), `/scan` (LaserScan), `/joint_states`, `/imu`, `/ft/left` and
`/ft/right` (Wrench, stored as a magnitude), `/contact/<finger>` for the four fingers (Contacts),
`/model/<obj>/pose` (PoseStamped ground truth), `/grasp/<obj>/state` (String from the
DetachableJoint). Publishes: `/cmd_vel`, `/left_arm_controller/joint_trajectory`,
`/right_arm_controller/joint_trajectory`, `/gripper_controller/commands` (Float64MultiArray, four
values), `/grasp/<obj>/attach` and `/detach` (Empty), `/verify/run` (Empty). Parameters (defaults
in code; values from `targets.yaml` below): `reach` 0.30, `lift_z` (0.30; config 0.34),
`hover_dz` 0.10, `open_pos` (0.062; config 0.065), `rotate_speed` 0.30, `heading_tol` 0.004,
`wall_band` [0.15, 1.60], `wall_max_rms` 0.03, `place_drop` 0.016, `position_tol` 0.010 (read into
`pos_tol` but not used), `reach_max` (0.302; config 0.315), `position_deadband` 0.025,
`drive_speed` 0.08, `tilt_warn_deg` 1.5, `tilt_abort_deg` 4.0, `force_warn_n` 15, `force_abort_n`
30, `settle_tol` 0.08, `dt_slow` 2.5, `dt_fast` 2.0, `order`, per object `pick_azimuth`,
`place_azimuth`, `cz`, `place_z`, `length`, `axis_yaw`, `close`, `grip_dz`, and `autostart`.

The module docstring still says the weld is made before the fingers close; the code does the
reverse, and the comment in `cycle()` explains why (E3). All waits use `time.time()` and
`time.sleep()`, i.e. wall-clock time, while the controllers run on simulation time; that was found
to be wrong on 27 Sep (see the last section).

- **`ARM_JOINTS`**, **`LATERAL`**, **`FINGER_SENSORS`** - the 16 joints the node waits for, pi/2 (a
  tangential axis in the base frame), and the four contact-sensor names.
- **`norm_ang(a)`** - wrap an angle to [-pi, pi].
- **`TaskNode`** - the node.
  - **`__init__()`** - reads every parameter through the nested helper **`p(name, default)`** (which
    returns the default when a parameter is missing or None), builds the per-object dict (the
    comments record that `grip_dz` was once read here but never set - a KeyError on the first cycle,
    E22), creates the publishers and subscriptions, and starts `_safe_run` in a thread unless
    `autostart` is false.
  - **`_on_odom`, `_on_js`, `_on_truth`** - store odometry as `(x, y, yaw)`, joint positions by name,
    and each object's ground-truth pose.
  - **`log(s)`** - info log.
  - **`stop_base()`** - publish a zero Twist.
  - **`grippers(val, settle=1.0, ramp=0.8, steps=16)`** - command all four fingers, ramped from their
    present mean to `val` in `steps` increments over `ramp` seconds, then wait `settle`. The
    gripper controller is a plain position forwarder, so a single message was a 17 mm commanded
    jump - the jerk at every grasp and release, which a lower effort limit could not remove (E5).
  - **`_grippers_step(val, settle=1.0)`** - the old single-step command; no longer called.
  - **`_axis_deg(q)`** - horizontal angle of a lying body's long axis (its local +z) from a
    quaternion, folded to [0, 180) because an axis is a line.
  - **`_on_imu(msg)`** - base roll and pitch combined into one tilt angle, the lift-off fault as a
    number.
  - **`overload()`** - the protective stop's test: a reason string if base tilt exceeds
    `tilt_abort_deg` or either wrist exceeds `force_abort_n`, else None. The docstring derives the
    thresholds: normal running is under about 5 N per wrist, 30 N is six times that and half the
    ~56 N that would tip the chassis; flat ground reads ~0 deg, so 4 deg is unambiguous.
  - **`check_base_level(name, label)`** - log BASE CHECK against `tilt_warn_deg`.
  - **`check_wrist_load(name, label)`** - log LOAD CHECK against `force_warn_n`.
  - **`check_grip(name, close)`** - GRIP CHECK per hand: the finger stall (joint position left above
    the command by more than 1 mm) and the contact sensors, reported separately with
    `SENSOR/STALL DISAGREE` when they differ, because "one gripper on the object and the other
    beside it" was the recurring failure and an average hides it.
  - **`check_lifted(name, want_z, tol=0.05)`** - LIFT CHECK: is the object at carry height?
  - **`check_yaw(name, want_world_deg, tol=12.0)`** - YAW CHECK: did the yaw alignment turn the
    object, in the world frame?
  - **`check_placed(name, azimuth, place_z)`** - PLACE CHECK: the error split radial (15 mm
    tolerance, the cradle's clearance before the object rides a chamfer), tangential (40 mm) and
    vertical (20 mm) (E24).
  - **`set_grasp(name, attach, tries=6)`** - publish attach or detach and wait up to 0.6 s per try
    for the plugin to report `attached`/`detached`, so a dropped message cannot leave an object
    silently welded or loose.
  - **`send_pair(traj_l, traj_r, extra_wait=5.0)`** - publish both arm trajectories and wait until
    every joint is within `settle_tol` (0.08 rad) of its final value, or until the trajectory time
    plus `extra_wait` has passed (then log `arms did not converge` with the three worst joints).
    Every loop checks `overload()`; on a protective stop it publishes `ac.hold` for both arms and
    returns False.
  - **`move_arms(pairs, dt)`** - `send_pair(*ac.pair_trajs(pairs, dt, t0=1.5))`. The comment in
    `cycle()` records E23: the settle call once passed a label string as `dt`.
  - **`travel_pose()`** - both arms to `TRAVEL_LEFT`/`TRAVEL_RIGHT` in one point at 2 s.
  - **`relocalise(tries=8, prior=None)`** - up to 8 wall fits (`wr.pose_from_scan`) 0.25 s apart; on
    success it stores `pose_fix`, updates `heading_bias` (odometry minus true heading) and logs the
    corner fix; on failure it **discards** `pose_fix`. The docstring explains `prior`: the default
    `odom - heading_bias` is stale by a whole turn, which once produced a 61 deg prior error, a fit
    locked on the wrong wall and a heading 19 deg out; the comment at the end explains the discard
    (E17: a pose measured 60 deg earlier aimed the can at (+0.152, -0.271)).
  - **`drive(dist)`** - drive straight at `drive_speed`, closed on the wall fix rather than odometry,
    for at most 12 s.
  - **`recentre()`** - drive the base back to the world origin with up to three rotate-drive
    corrections. The docstring gives the reason the base moves in a section that "never
    translates": slip that rotates also shifts, and the arm's aim correction absorbs only about
    20 mm before the target passes the reach limit. It does nothing inside `position_deadband`
    (25 mm), because the direction of a smaller error is noise - one run logged ten fixes in a
    second while it thrashed (E20).
  - **`averaged_fix(n=5, need=3)`** - mean (x, y) over up to five fixes, or None if fewer than three
    succeed, so the correction's direction is stable (E20).
  - **`aim(azimuth, radius)`** - relocalise with the target azimuth as the prior, convert the
    target's world position into the base frame with `wr.aim_target`, and clamp the radius to
    `reach_max`, because an IK failure is worse than placing a few mm short. Returns
    `(x, y, axis)`; falls back to the nominal `(reach, 0)` with a WARN if there is no fix.
  - **`face(azimuth, tol=None, max_turns=4)`** - rotate until the measured heading matches: turn on
    the best bias, stop, relocalise with the target as prior, compute the residual, repeat, and
    return True once the residual is below 0.6 deg. It must loop because the wall fit needs a prior
    within about 50 deg; a single measure-then-turn landed 14-20 deg off (E19b). The speed
    command is `1.5·err` clamped to `rotate_speed` with a floor of 0.10 rad/s, or 0.035 rad/s in the
    last 0.05 rad. A failed confirmation retries instead of giving up; giving up once left the robot
    23 deg off.
  - **`base_frame_yaw(world_yaw)`** - a world angle in the base frame using the measured heading
    (bias-corrected odometry if there is no fix). This is what makes the grasp angle measured
    rather than assumed (E13).
  - **`release_all(name=None)`** - detach every weld and open the hands, swallowing errors. Called on
    every failure path: a cycle that died holding an object once left it welded, and the next cycle
    picked up a second object with the first still attached (SESSION2_HANDOVER fix 6).
  - **`cycle(name)`** - one pick-and-place (steps 1/7 to 7/7 in the log). Travel pose, recentre,
    and `face(pick_azimuth)`; if the heading cannot be confirmed the cycle aborts, because a 23 deg
    heading error rotates the grasp line by 23 deg. Then `aim`, `psi_pick = base_frame_yaw(axis_yaw)`
    and `sl = left_sign(psi_pick)`, pinned for the whole cycle. Open, hover and descend
    (`dt_fast`); close the fingers onto the object first, check grip, load and base, then weld (the
    order reversed on purpose, E3); lift (`dt_slow`) and LIFT CHECK. Recentre, face the slot, aim.
    The yaw alignment runs from `psi_now = psi_pick` to `base_frame_yaw(place_azimuth + pi/2)`: the
    comment records that recomputing `psi_now` from the floor-time world axis after the base had
    turned commanded rotations of 148 and 267 deg and put the wrist 0.388 m out, whereas a welded
    object turns with the base and its base-frame angle does not change (STORY §2). Then YAW CHECK,
    lower to `place_drop` above rest, release the weld, settle on friction, open, retreat, BASE,
    LOAD and PLACE checks, travel pose.
  - **`_safe_run()`** - `run()` with any exception logged and the base stopped.
  - **`run()`** - wait for odometry and all 16 joints, wait 2 s, detach every weld ("belt and
    braces" with `suppress_initial_attach`), open, travel pose, then `cycle()` each object in
    `order`, logging IK failures and exceptions and calling `release_all` after each; finally
    `TASK COMPLETE` and a `/verify/run` message for `verify_node`.
- **`main(args=None)`** - init rclpy, spin the node, shut down cleanly.

**`faster-pick-place/.../task_node.py`** (md5 9ccc27b3, 956 lines) has the same 36 defs
(`norm_ang`, `TaskNode` with `__init__`/`p`, `_on_odom`, `_on_js`, `log`, `stop_base`, `grippers`,
`_grippers_step`, `_on_truth`, `_axis_deg`, `_on_imu`, `overload`, `check_base_level`,
`check_wrist_load`, `check_grip`, `check_lifted`, `check_yaw`, `check_placed`, `set_grasp`,
`send_pair`, `move_arms`, `travel_pose`, `relocalise`, `drive`, `recentre`, `averaged_fix`,
`aim`, `face`, `base_frame_yaw`, `release_all`, `cycle`, `_safe_run`, `run`, and `main`) and
differs in two defaults only: `grippers(val, settle=0.5, ramp=0.4, steps=12)` and
`send_pair(..., extra_wait=2.0)` with a comment that the grace could be short "with the gain at
6.0". These are the README preface's speed changes; `pick-place-new` has the original values.

#### `verify_node.py` - scoring section A from ground truth (identical in both pnp folders)

md5 e447d02e. Every section ends in a number, not a video judgement (PROJECT_STATUS §8). This
node reads each object's actual pose out of Gazebo and prints PASS/FAIL per object against its
slot. It reads two independent sources and keeps them in separate dicts: `/model/<name>/pose`
from a PosePublisher on each object model (primary, one topic per object) and the world-level
`pose_topic` (fallback). There are two because the world stream "delivered ZERO messages on every
run so far" and the cause was not found; an earlier merge with a priority rule could freeze a stale
value. The report says which source each pose came from, so a run diagnoses the bridge as a side
effect (E25).

Subscribes: `pose_topic` (TFMessage; launch passes `/world/pick_place/pose/info`),
`/model/<obj>/pose`, `/verify/run`. Publishes nothing; it only logs. Parameters: `reach`, `tol_radial` 0.015, `tol_tangential`
0.040, `tol_z` 0.020, `tol_yaw_deg` 12.0, `objects`, and per object `place_azimuth` and `place_z`.

- **`axis_from_quat(x, y, z, w)`** - the horizontal angle of the body's local +z, folded to [0, 180).
- **`_matches(frame, name)`** - accept `name`, `name/...` or `name::...` as that model's frame;
  matching only the bare name silently reported "NO POSE RECEIVED".
- **`VerifyNode`** - the node.
  - **`__init__()`** - parameters via the nested **`p(name, default)`**, the expected slot pose and
    tangential axis per object, the subscriptions, and a 12 s one-shot timer.
  - **`_on_model_pose(name, msg)`**, **`_on_poses(msg)`** - store the primary and the fallback poses
    (and every frame name seen).
  - **`pose_of(name)`** - the primary pose if present, else the fallback, with its source.
  - **`_first_check()`** - after 12 s, say whether ground truth is flowing at all, instead of
    discovering a silent bridge in the final report.
  - **`_on_run(_msg)`** - call `report()`.
  - **`report()`** - per object the radial, tangential and vertical errors in the slot's own frame
    and the axis error, PASS only if all four are inside tolerance (a circular 0.09 m tolerance once
    passed an object hanging 33 mm off its pedestal, E24); if a pose is missing, the frames that
    did arrive and a diagnosis; then `RESULT: n/3 objects placed correctly`.
- **`main(args=None)`** - spin, and report on Ctrl-C so an interrupted run still scores.

#### `config/targets.yaml` - section A parameters (two versions)

The grasp-target contract and every tunable. The header comment describes the pre-redesign
layout (slots at 160/180/200 deg); the values are current. `task_node` block:
- `reach` 0.30 - radius of every object and slot; `reach_max` 0.315, the ceiling on a corrected aim
  radius ("a backstop rather than a constraint that binds" since the 0.180 m links).
- `lift_z` 0.34 - carry height, clearing a placed object's top at 0.260 (E10); `hover_dz` 0.10.
- `open_pos` 0.065 - open finger position, leaving 14 mm clearance per side while descending.
- `rotate_speed` 0.30 rad/s (slower, less slip); `heading_tol` 0.004 rad (reachable because heading
  comes from the wall).
- `tilt_warn_deg` 1.5, `tilt_abort_deg` 4.0, `force_warn_n` 15, `force_abort_n` 30 - protective stop.
- `wall_band` [0.15, 1.60] m, `wall_max_rms` 0.03 m - the wall fit's range window and rms gate.
- `position_tol` 0.010 (unused by the node), `position_deadband` 0.025, `drive_speed` 0.08 m/s.
- `place_drop` 0.016 - release 2 mm above the 0.1843 m barrier crest, then settle 16 mm.
- `settle_tol` 0.08 rad - joint convergence tolerance.
- `dt_slow` / `dt_fast` - 2.5 / 2.0 s per waypoint in `pick-place-new`; 1.0 / 0.7 in
  `faster-pick-place`, whose comment gives 25 and 36 mm/s.
- `order` [bottle, can, box]. The comment above it still describes two objects with the can left
  out; the can was added back as a third angle (96 deg in the base frame).
- Per object: `pick_azimuth` (0 / 55 / -55 deg), `place_azimuth` (130 / 180 / 230 deg; the 180 deg
  slot "sits on the angle wrap", E28), `length` (0.240 / 0.200 / 0.220 m), `axis_yaw` in the world
  (72 / 151 / 53 deg, so 72 / 96 / 108 deg in the base frame, inside the +/-22 deg envelope - "outside
  it a hand strikes the robot's own base"), `cz` 0.045 (lying centre height), `place_z` 0.215
  (pedestal top 0.170 + 0.045), `close` (0.047 / 0.048 / 0.048, sized from the widest point the
  finger plate reaches, E21), `grip_dz` 0.025.

`verify_node` block: `reach` 0.30; `tol_radial` 0.015, `tol_tangential` 0.040, `tol_z` 0.020,
`tol_yaw_deg` 12.0 (directional, E24); `objects`; per object `place_azimuth` and `place_z`.

#### `crosscheck.py` - the error catalogue, re-derived from the shipped files

md5 c0414f23, identical in both pnp folders; lives in `src/pnp_behavior/` and must be run from
there (paths are relative). Written on 19 Sep for the section A redesign; its output is pasted
into ERROR_CATALOGUE.txt ("CROSS-CHECK AFTER THE REDESIGN"). "Every check reads the SHIPPED files,
not test fixtures": the task node, choreography, verify node and config as text, the shelf, world,
arm, plugin and launch files, and the real modules for geometry. It checks E1-E8, E9-E13, E19-E26,
E28, E29, N1, N2, N5 and a full-cycle sanity check for the bottle and the box, and prints one line
per item and a count.

- **`chk(eid, what, ok, detail)`** - record one result.
- **`yaml_f(key, block=None)`** - read a number out of `targets.yaml`, optionally inside one
  object's block.

Re-run for this guide: `faster-pick-place` 33/33 clear; `pick-place-new` 32/33, with **E4 OPEN**
("finger effort=6.0 N") because its fingers were raised to 6 N. Three things to know when reading
the output: `OBJS` is fixed at bottle and box, so the can is never checked; the E29 detail text
always ends "OPEN, needs longer fingers" although the check passes (the fingers were lengthened on
19 Sep); and the E9 detail prints "0 slots" because its display regex differs from the one tested.

#### `test/harness.py` - the real task node against a fake robot (identical in both pnp folders)

md5 99b813fa. The process fix that "changed everything" (STORY §3): four bugs had reached the test
laptop that could only surface by running the node - a label string passed as `dt`, a missing
`sign_left`, three attributes read but never assigned, and a 148 deg yaw rotation. The harness
stubs `rclpy` and every message package in `sys.modules`, replaces `time.sleep` with a no-op,
instantiates the real `TaskNode` with `autostart` off, and drives its real `cycle()` against a fake
robot that integrates `/cmd_vel` into a true heading, synthesises a LiDAR scan from it, echoes
commanded joints back, stalls fingers on the object and carries welded objects with the hands. "It
answers exactly one question: does the code do what it thinks it does?" It is also run by the suite
(`test_the_headless_harness_passes`).

- **`_ns(**fields)`** - a factory for message-like classes; the inner **`M`** and its **`__init__`**
  default-construct each field and accept keyword overrides.
- **`_Vec`, `_Quat`, `_Pose`, `_Twist`** (each with `__init__`) - minimal vector, quaternion, pose
  and twist messages.
- **`_Logger`** with **`__init__`, `_emit`, `info`, `warn`, `error`** - collects log lines in a list,
  tagged by level.
- **`_Param`** (`__init__`) - holds a parameter value. **`_Pub`** with **`__init__`, `publish`** -
  forwards a published message to a sink.
- **`FakeNode`** - enough of `rclpy.node.Node`: **`__init__`**, **`get_logger`**,
  **`get_parameter`** (raises KeyError for a missing name, so the node's `p()` falls back to its
  default), **`create_publisher`** (routes every publish to `FakeNode.SINK(topic, msg)`),
  **`create_subscription`** (records `(topic, callback)`), **`create_timer`**.
- **`install_stubs()`** - put the fake `rclpy`, `rclpy.node` and message modules into `sys.modules`
  before the task node is imported; the nested **`mod(name, **types_)`** creates one module.
- **`load_params(path)`** - flatten the `task_node:` block of the YAML into dotted keys the way ROS
  presents them, parsing numbers and lists; anything else stays a string.
- **`FakeRobot`** - "a robot that is wrong in the ways the real one is, and right about nothing
  else". It starts a few mm off the origin (-0.004, -0.007).
  - **`__init__(objects)`** - heading, position, joints, objects, weld state and records of IK
    failures and yaw rotations.
  - **`odom_msg`, `scan_msg`, `joint_msg`, `pose_msg(name)`, `contacts_msg(stalled)`** - build the
    messages the node reads: odometry from the true pose, a scan from `wr.synth_scan` of walls at
    `wr.WALL_A_X`/`WALL_B_Y` (the same constants the node fits against - which is why the 10 mm wall
    error could not show here, STORY §10), joint states, object poses (a lying body's quaternion as
    the SDF encodes it), and contacts.
  - **`feed()`** - call every subscription with the current state. A finger reports contact when
    the command is past the 0.051 m bind width (the second operand of that test,
    `any(...) is not None`, is always true).
  - **`_carry()`** - move each welded object to the midpoint of the two hands by the node's own FK,
    converted from the base to the world frame, so LIFT, YAW and PLACE CHECK can pass or fail on
    what the commanded joints imply.
  - **`on_publish(topic, msg)`** - integrate `/cmd_vel` over 0.02 s, apply arm trajectories' final
    positions (then carry and feed), clamp fingers at the bind width ("the one physical effect
    modelled"), and record attach/detach.
  - **`grasp_state_msg(name)`** - the plugin's `attached`/`detached` reply.
- **`run()`** - load `targets.yaml`, place the objects at 0.30 m on their pick azimuths, build the
  robot and the node, wrap the node's `move_arms` in **`spy_move(pairs, dt)`** (IK-solves every
  commanded waypoint and records failures) and `ch.yaw_waypoints` in **`spy_yaw(...)`** (records
  each commanded yaw magnitude), echo the grasp state through **`on_pub(topic, msg)`**, and run
  `cycle()` for each object.
- **`main()`** - nine checks via the nested **`check(ok, msg)`**: each of the three cycles returned
  True; no IK failure in any commanded waypoint; no object left welded; the largest yaw rotation is
  at most 95 deg (the 148 deg bug); no ERROR line; no runtime check starred `***` ("the same
  standard the node holds itself to"); no WARN line except deadband notes. Then it prints the node's
  whole log. Re-run for this guide: 9/9, largest yaw 18.4 deg.

#### `test/test_task.py` - the section A offline suite (`pick-place-new` in full)

md5 01d7f2b0 (60 tests). "The first version of this suite passed every check and the section still
failed in simulation, because it modelled each gripper as a POINT." Every clearance check here runs
against `collision.py`. The file keeps its own `OBJECTS` dict (and `REACH` 0.30, `OPEN_POS` 0.065,
`MIN_CLEARANCE` 4 mm, `PICK_PSI` 72/96/108 deg, `PLACE_PSI` 90 deg), and several tests guard that it
agrees with the shipped config. It runs every `test_*` function by name and prints the worst
clearance per object (bottle, can and box all +13.8 mm at the floor on this re-run).

Helpers:
- **`_binding_half_width(o)`** - the widest part of the object the finger plate reaches (at the
  bottom of its span for a cylinder, the full half-width for a flat side); sizing from the grasp
  height once drove the finger edge 9.9 mm into the object (E21).
- **`_yaml_float(key)`** - a scalar read from `targets.yaml`.
- **`_shelf_ramps()`** - every barrier's foot and crest reconstructed from the shelf SDF in
  (radial, z), with its pitch, friction and thickness, so the test cannot agree with itself.
- **`_object_dict_keys()`** - the keys `task_node.py` puts into each object's dict, read from its
  source text.
- **`_world_corners(pose, size)`**, **`_shelf_boxes()`** - world corners of an SDF box; every shelf
  collision box by name.
- **`_placed(name)`**, **`_s(o)`**, **`_psi(name)`**, **`_cycle(o, name=None)`** - an object's
  centre and ends on its slot; its grip half-separation; its pick yaw; its full cycle.

Tests:
- **`test_fingers_do_not_gouge_into_the_object`** - finger penetration between 1 and 4 mm per object
  (E21).
- **`test_grip_holds_the_object_once_the_weld_is_released`** - four faces at 3 N, mu 1.0, exceed
  1.15x weight plus the wedge force of a squeeze on a curved surface. (It still assumes 3 N; the
  `pick-place-new` fingers are 6 N.)
- **`test_palm_clears_the_top_of_the_object`** - palm underside (0.027 m above the grasp point) more
  than 4 mm above the object's top, and the fingertips below the top and above the floor (E6). The
  docstring shows that no object height fixes a centre grasp.
- **`test_shelf_barriers_exist_on_every_slot`** - six ramps, two per slot.
- **`test_shelf_barriers_are_properly_chamfered`** - every ramp is inclined more than 20 deg, rises
  outward, meets the pedestal with no step, clears a placed object by 8 mm, captures at least
  25 mm of error, stays on the pedestal, and has mu below tan(pitch) - 0.15 so objects slide. The
  regression test for the rectangular rails that tipped the robot (E12).
- **`test_contact_topics_use_the_name_gazebo_actually_publishes`** - the launch bridges each finger's
  `world/pick_place/model/pnp_bimanual/link/<f>_link/sensor/<f>_contact/contact` and remaps it to
  `/contact/<f>`: Gazebo ignores `<topic>` for contact sensors (STORY §2).
- **`test_sensor_topics_and_subscriptions_agree`** - `/imu`, `/ft/*`, `/odom`, `/scan` are both
  subscribed and bridged.
- **`test_the_headless_harness_passes`** - runs `harness.py` in a subprocess; fails on any `[FAIL]`.
- **`test_the_robot_cannot_see_its_own_arms`** - `lidar_z` is 50 mm above the travel pose's highest
  point and above 0.24 + L1 + L2 + 0.05, and both walls are taller than the LiDAR (STORY §2).
- **`test_the_lift_has_margin_for_the_aim_correction`** - the lift solves at 0.30 +/- 15 mm for every
  object, and `reach_max` is inside that range (the 4 mm margin, STORY §2).
- **`test_the_object_list_agrees_everywhere`** - config `order`, world spawns, launch bridge loop,
  weld declarations and verify `objects` name the same set; a weld for the removed can once logged
  "child model could not be found" on every update.
- **`test_task_node_sets_every_object_key_it_reads`** - every `o['key']` read is set (E22).
- **`test_every_config_key_is_loaded_and_every_loaded_key_is_configured`** - config and node agree
  in both directions.
- **`test_the_test_objects_match_the_shipped_config`** - `OBJECTS` mirrors `targets.yaml`.
- **`test_barriers_do_not_reach_into_another_slot`** - in world coordinates, no barrier corner above
  the surface lies in a neighbouring slot's footprint (margin > 5 mm); the 0.300 m barriers reached
  3.6 mm into the next slot and pushed objects the wrong way (E12).
- **`test_barriers_are_long_enough_to_cradle_their_object`** - ramp length at least the longest
  object.
- **`test_barrier_is_tall_enough_to_stop_a_roll`** - lifting the object over the crest needs more
  than four times the energy of a 0.15 m/s roll.
- **`test_hands_never_reach_barrier_height`** - at the lowest placement the fingers are separated
  from every barrier both vertically and radially.
- **`test_weld_is_released_before_the_object_can_touch_a_barrier`** - the underside at release is
  above the crest, `place_drop` at most 30 mm, and place -> settle -> retreat is continuous (E12b).
- **`test_every_waypoint_is_reachable`** - IK for every waypoint of every object's cycle.
- **`test_travel_pose_is_collision_free`** - more than 10 mm everywhere at the travel pose (E8).
- **`test_transition_from_travel_to_grasp_is_collision_free`** - the joint-space interpolation from
  travel to the first grasp waypoint, sampled 21 times, stays clear.
- **`test_grasp_tolerates_a_few_mm_of_pose_error`** - at least 2 mm of finger over-travel.
- **`test_travel_pose_is_compact_and_on_side`** - joint limits, inside the base radius, above 0.20 m,
  each hand on its own side.
- **`test_collision_model_agrees_with_the_ik`** - 200 random configurations, palm frame vs `ik.fk`
  to 1e-9.
- **`test_no_body_collides_anywhere_in_the_cycle`** - worst clearance over every cycle above 4 mm.
- **`test_fingertips_stay_above_the_floor`** - tips more than 15 mm up at the grasp (E2).
- **`test_arms_start_on_their_own_sides`** - the first waypoint has the left hand at +y, the right at -y.
- **`test_path_is_continuous`** - no step above 37.5 mm (and none above 80 mm).
- **`test_fingers_actually_reach_the_object`** - squeeze between 2 and 10 mm (E3).
- **`test_fingers_clear_the_object_while_descending`** - open fingers clear by 5 mm.
- **`test_grip_points_lie_within_the_object`** - `s` between 0.30 L and L/2.
- **`test_wall_gives_the_true_heading_from_any_orientation`** - single-wall heading within 0.01 deg at
  every 11 deg.
- **`test_wall_fix_survives_range_noise`** - 2 mm noise within 0.15 deg, 5 mm within 0.30 deg.
- **`test_wall_fix_rejects_rubbish_rather_than_guessing`** - an empty scan and a circular one are
  rejected with a reason.
- **`test_corner_gives_the_full_pose_not_just_heading`** - seven offset poses recovered within 1 mm
  and 0.01 deg (E14).
- **`test_corner_fix_survives_noise`** - with 5 mm noise, within 5 mm and 0.5 deg.
- **`test_aim_correction_absorbs_the_residual_drift`** - drifts of 5-20 mm in four directions at
  three azimuths remain reachable and clear.
- **`test_release_happens_above_the_resting_height`** - `place_drop` between 5 and 20 mm.
- **`test_pose_fix_is_never_partially_valid`** - `pose_from_scan` returns a full pose or None,
  never a tuple with None (E18).
- **`test_aim_target_handles_a_missing_fix_without_crashing`** - None gives the nominal aim; a good
  fix a corrected one; a malformed fix raises.
- **`test_a_stale_pose_fix_is_worse_than_none`** - a pose from 60 deg earlier misaims by more than
  150 mm and is unreachable (E17).
- **`test_the_arms_never_swap_ends`** - a yaw rotation driven deliberately through the y crossing
  (-40 -> +40 deg) keeps each hand on its pinned end with no jump; with the old y-sort restored it
  reports a 169.9 mm jump (E19; ERROR_CATALOGUE corrections).
- **`test_grasp_detection_has_margin`** - the stall over-travel is more than twice the 1 mm contact
  threshold.
- **`test_the_runtime_checks_are_actually_wired_in`** - `check_grip`, `check_lifted`, `check_yaw` and
  `check_placed` are defined and called, and the node's threshold equals this file's.
- **`test_yaw_alignment_actually_reaches_the_slot_angle`** - the yaw phase ends tangential in bounded
  steps.
- **`test_pick_yaws_are_inside_the_measured_envelope`** - each pick yaw is 5-22 deg off tangential and
  clears by 8 mm (N1).
- **`test_the_two_objects_bracket_tangential`** - pick yaws lie on both sides of 90 deg.
- **`test_config_axis_yaw_agrees_with_the_world_spawn_pose`** - the SDF spawn yaw minus 90 deg equals
  `axis_yaw`, and the spawn position and height match the config (N5).
- **`test_config_grip_dz_matches_the_choreography_constant`** - config `grip_dz` equals
  `choreography.GRIP_DZ`.
- **`test_every_choreography_call_in_the_node_has_the_right_arity`** - every `ch.*` call in the node
  source has an argument count inside the real signature (E23).
- **`test_waypoint_steps_are_bounded`** - largest step at most 37.5 mm (E7).
- **`test_hands_stay_on_the_object_along_its_axis`** - each hand at least 25 mm in from its end and
  8-25% of the length in.
- **`test_the_rotating_object_clears_the_robot_and_placed_objects`** - the swept disc clears the mast
  by 20 mm and the carried underside clears a placed top (N2).
- **`test_carried_object_clears_an_already_placed_one`** - by more than 20 mm (E10).
- **`test_placed_object_has_real_margin_on_its_pedestal`** - more than 30 mm each side (E11).
- **`test_placed_objects_do_not_overlap`** - slot spacing exceeds the mean object length (E9).
- **`test_placed_objects_clear_the_robot_base`** - placed ends more than 15 mm outside the base.
- **`test_placed_objects_sit_on_a_pedestal`** - every placement within 20 mm of a pedestal centre.
- **`test_config_matches_this_file`** - `reach`, `open_pos` and each object's `cz`, `place_z`,
  `length` and `close`.

**`faster-pick-place/src/pnp_behavior/test/test_task.py`** (md5 f988d23e, 61 tests) is the same file
plus one test: **`test_the_arms_load_already_parked`** - every arm joint's `init` in
`ros2_control.xacro` equals its travel-pose angle and the gain is 1.9. Its docstring records that
this variant "shipped with gain 6.0 while all twelve arm joints still loaded at 0.0", the
combination that wrecked section B's run of 20 Sep. `pick-place-new` has the parked values but not
the guard.

#### Package files of `pnp_behavior`

`setup.py` installs the package, `package.xml`, and `config/*.yaml` into the share directory, and
declares the console scripts `task_node` and `verify_node`. `setup.cfg` puts them in
`lib/pnp_behavior`. `resource/pnp_behavior` is the empty ament index marker, `__init__.py` is
empty. `package.xml` still describes "analytic 5-DOF IK". Because the YAML ships through
`data_files`, `--symlink-install` does not track it: rebuild after editing it (SESSION2_HANDOVER).

#### `launch/pnp.launch.py` - bringing up section A (identical in both pnp folders)

- **`generate_launch_description()`** - declares `autostart` (default true); appends the package's
  `models/` to `GZ_SIM_RESOURCE_PATH`; starts Gazebo on `worlds/pick_place.sdf` (`-r -v3`);
  `robot_state_publisher` with the expanded xacro and sim time; `ros_gz_sim create` spawning
  `pnp_bimanual` at z 0.005; and one `parameter_bridge` carrying `/clock`, `/scan`, `/camera`,
  `/camera_info`, `/cmd_vel`, `/odom`, `/imu`, `/ft/left`, `/ft/right`, the four contact sensors on
  their Gazebo-generated names (remapped to `/contact/<finger>`), `/tf_gz` (remapped to `/tf`),
  `/world/pick_place/pose/info`, and per object `/grasp/<obj>/attach`, `/detach`, `/state` and
  `/model/<obj>/pose`. The nested **`spawner(name)`** makes a `controller_manager` spawner node.
  Order: the spawn process exits -> `joint_state_broadcaster` -> `left_arm_controller` ->
  `right_arm_controller` -> `gripper_controller` -> after 3 s, `verify_node` and `task_node`, both
  with `targets.yaml`. The spawners are chained strictly one after another because in parallel they
  contend for the controller manager's lock, "and the task can then start while an arm controller
  is still inactive - which silently leaves one arm out of the grasp". The world pose topic is not
  remapped: the bridge names its ROS side after the Gazebo topic and the old remap to
  `/model_poses` never took effect (E25).

#### `worlds/pick_place.sdf` - the section A world (identical in both pnp folders)

A 1 ms physics step at real-time factor 1.0; the Physics, UserCommands, SceneBroadcaster, IMU,
ForceTorque, Contact and Sensors (ogre2) systems; a sun; a 10 m ground plane with mu 1.0. The
`shelf` model at the origin (it contains the pedestals, barriers and the two LiDAR walls). Three
objects, each lying with roll 1.5708 at z 0.045 on radius 0.30 m: `bottle` at (0.300, 0.000) with
spawn yaw 2.8274 rad (162 deg, axis 72 deg), `can` at (0.172, 0.246) with 4.2062 rad (241 deg,
axis 151 deg), `box` at (0.172, -0.246) with 2.4958 rad (143 deg, axis 53 deg). A 90 deg roll lays a
cylinder's axis along -y, so the world axis is the spawn yaw minus 90 deg
(`test_config_axis_yaw_agrees_with_the_world_spawn_pose`). The world tests grasping at three
distinct angles, none of them tangential, and a yaw alignment before every placement. Its header
comment (slots at 160/180/200 deg, "the can is deliberately absent") predates the current layout.

#### `models/` - bottle, can, box and shelf (identical in both pnp folders)

- **`bottle`** - a cylinder 0.090 x 0.240 m, 0.45 kg, mu 1.5, soft contact parameters (kp 1e6,
  kd 100), orange. **`can`** - a cylinder 0.090 x 0.200 m, 0.35 kg, blue ("replaces the old bowl: a
  bowl is too short and too shallow to grip by its two ends"). **`box`** - 0.090 x 0.090 x 0.220 m,
  0.5 kg, green. All three share mu 1.5 and the same contact parameters. All are 90 mm across, so
  one finger close value serves every object, and lying down they put their centre 0.045 m up, a
  clearance requirement for the fingertips (E2). Each carries a
  **PosePublisher** system publishing the model pose on `/model/<name>/pose` at 20 Hz, with
  `static_publisher` false: publish-on-change "is the same trap as dynamic_pose/info: a resting
  object ... would never appear" (E25).
- **`shelf`** - one static model. Three pedestals 0.18 m radial x 0.32 m tangential x 0.17 m tall,
  centred on radius 0.30 m at 130, 180 and 230 deg, mu 1.0 (they overlap into one arc; a single
  rectangular slab wide enough would intersect the base). Each slot has two chamfered barrier plates
  0.025 x 0.260 x 0.006 pitched +/-35 deg (0.6109 rad) with mu 0.30; computed from the SDF for this
  guide, every foot is at radial 0.060 m on the surface (z 0.170) and every crest at 0.0805 m,
  z 0.1843. (The long comment still quotes the earlier 0.056 / 0.0765; the feet moved to 0.060 with
  the longer fingers, ERROR_CATALOGUE "SECTION B REBUILT".) The comment records the history: flat
  rails the object landed on and pressed until the robot tipped, 0.300 m barriers reaching into the
  neighbour's slot, the length 0.260 that clears it by 11.7 mm, and why the weld must be released
  before the chamfer can steer (E12, E12b). The two LiDAR walls: `backwall` a 0.02 x 0.90 x 0.90 m box
  centred at x -0.46 (face at -0.45) and `sidewall` 0.56 x 0.02 x 0.90 m centred at (-0.18, -0.46),
  spanning x -0.46 to 0.10 (face at y -0.45); 0.90 m tall so the 0.68 m LiDAR sees them.

### Section B: `reorient` and `reorient-new`

Section B is the premise of the project: find an object lying down, pick it up with two arms,
rotate it in the air and set it upright where it lay (STORY §3). The base only rotates in place;
there is no shelf and no transfer, so a failure can only be in the flip. Two objects are used, at
azimuths 0 and -55 deg, presenting 15 deg either side of tangential (75 and 105 deg in the base
frame). ERROR_CATALOGUE ("SECTION B REBUILT"), the config and one test say this exercises both
branches of `left_sign()`; by the code it does not - `left_sign` is +1 whenever sin(psi) >= 0,
which holds at both angles - but it does run the yaw alignment in both directions.

The cycle in `reorient-new`:

```
face the object -> aim -> hover and descend onto both ends -> close (tips curl if round)
-> suction attach -> lift to the flip station -> yaw-align to the canonical axis
-> flip 70 deg with BOTH hands, in three segments -> lower (right) hand opens and withdraws
-> left hand alone turns it the last 20 deg -> lower to 10 mm above the floor -> release
-> settle on friction -> open -> lift off -> rise clear -> travel pose
```

How the section got here, from the record:
- **18 Sep** (the README): the first run lowered both hands after the flip, trapping the lower hand
  under the object, and the arms swapped targets mid-flip (a 170 mm jump). Fixed by flipping so the
  welded left hand ends on top (`FLIP_DIR = -1`), withdrawing the lower hand first, and pinning the
  hand assignment.
- **19 Sep** (ERROR_CATALOGUE "SECTION B REBUILT"; SESSION_HANDOVER fault 22): section A's fixes were
  ported (ramped gripper, `grip_dz`, `close`, release before the floor, verify topics); the grasp
  offset made the full two-handed flip unreachable at any station, so the lower hand now lets go at
  `FLIP_HANDOVER` and the welded hand finishes alone; yaw alignment was added because the flip
  envelope is one-sided; wall localisation was ported in (`_b1.py`).
- **20-21 Sep** (SESSION2_HANDOVER rounds 2-5; STORY §3): the startup windmill and the parked start;
  gain 6.0 tried twice and reverted; the box's 53 deg grasp-frame bug; contact read as a fresh
  timestamp; the slip frame fix; friction grasping, which made the handover drop the object every
  time; the ridged jaw and 6 N fingers; the torque misdiagnosis (0.375 N·m was the horizontal case)
  and the handover moved from 60 to 70 deg. **This is the state of the `reorient` folder.**
- **22-23 Sep** (DESIGN.txt; STORY §3, §5): `reorient-new` - the closed-chain fight and the
  asymmetric grip, capture range, the two-phalanx finger, suction cups, the three-segment flip,
  shape-aware curl, the self-collision recorded as an open fault. **23 Sep: both objects upright in
  Gazebo** (bottle tilt 0.0 deg, drift 3 mm; box tilt 0.0 deg, drift 14 mm; right hand releasing at
  about 70 deg; `grasp_mode: suction`) - "the confirmed result and the baseline nothing should
  regress" (STORY §8).
- **23-24 Sep**: the collision model's fine geometry and single `self_clearance()` were added here
  (STORY §8), and `reorient-7dof` was created as an exact copy of this folder (DESIGN_7DOF.md).

#### `README.md` (identical in both folders) and `DESIGN.txt` (`reorient-new`)

The README (18 Sep) describes the section as it was before the handover existed: the goal, why the
flip is collaborative and needs three wrist axes, build and run, the verification output, the
6-DOF joint table, the load-bearing details (weld before close, close to a clearance, a folded
travel pose, gains), and "What changed after the first simulation run" (the trapped lower hand, the
target swap, a flip station swept to reach 0.29 m / height 0.30 m with +13.8 mm margin, 13 checks).
It is out of date in both folders: it names `test_all_36_flip_configurations`, which neither suite
contains (STORY §1: the sweep PROJECT_STATUS.md cited "did not exist" until
`test_the_flip_is_impossible_at_4_and_5_dof_and_solvable_at_6` was written), and it describes a
full two-handed 90 deg rotation.

`DESIGN.txt` is `reorient-new`'s engineering record and the best single account of why its code
looks as it does: the failure it was built around (a wrist carrying 4.41 N reading 19.5 N - the
two arms fighting through the object, because proportional-only control makes each joint a 0.53 s
lag and the arms lag by different amounts); five changes (velocity feedforward, 12 N·m wrists,
asymmetric grip 6 N / 1.5 N, pads 30 -> 60 mm, mu 2.2 pads with the ridges removed); the margins it
expected (5.1x friction, 3.3x one-hand torque, arm-arm +0.123 / +0.103 m, floor +0.014, base
+0.020); the weakest point stated (0.96x if the support hand let go while horizontal); what was
decided against (a centre grip, which cut arm-arm clearance from +122.8 to +37.8 mm, and - at that
point - the two-phalanx finger). Then revisions: 22 Sep 18:15 (the 22 Sep run cradled the bottle and
dropped it 198 mm; capture range as a requirement; a self-centring ridge pair; pad 60 -> 40 mm;
feedforward reverted), 23 Sep (flaps over-reaching 5.9 mm, curl reduced, suction cups flush),
23 Sep (2) (friction mode, `weld_rescue` off, shape-aware curl and the `bool('false')` trap, the
withdrawn wrist levelled, the self-collision table), and 23 Sep (3) (suction confirmed; the
"fingers inside the grey link" diagnosis corrected to the self-collision; the box engraved on one
side by a curl that drove 16.1 mm into a flat face).

#### `choreography.py` - the flip, the handover and the set-down (`reorient-new` in full)

md5 d6dd34de (533 lines). Pure geometry; used by `task_node.py`, the harness and `test_flip.py`.
The docstring states the problem of the first version (both hands lowered, the lower one ending
15-30 mm above the floor under the object) and the two-part fix: the welded hand ends on top, and
the lower hand clears before the object is lowered.

Key constants:
- `HOVER_DZ` 0.10; `FLIP_REACH` 0.30 and `FLIP_Z` 0.24, the flip station (re-swept after the grasp
  offset was added; with the handover split the station "clears by 38.8 mm where the old one
  cleared by 13.8", `objects.yaml`); `GRIP_DZ` 0.025; `PLACE_DROP` 0.010; `LOWER_CLEAR` 0.08;
  `CLEAR_OUT` 0.15 (how far the lower hand withdraws); `SAMPLES_PER_LEG` 4; `FLIP_SAMPLES` 13.
- `FLIP_DIR` -1.0 - the sense that takes the left (welded) hand up.
- `FLIP_HANDOVER` 70 deg - how far both hands rotate it together. The comment is the reason for
  the handover: standing the object fully upright puts both grasp points on one vertical line;
  every station reachable to 90 deg left under 5 mm between the arms and every station with real
  clearance could not reach the last 30 deg, so the last stretch is done by one hand. The task node
  overwrites it from `flip_handover_deg` (70 in the config). 70 rather than 60 puts the release
  within 4 deg of the gravity-torque minimum and makes the rotation 78% two-handed
  (SESSION2_HANDOVER round 5).
- `TRAVEL_LEFT`, `TRAVEL_RIGHT` - the same parked pose as section A (the comment records the palms
  that were 45.7 mm inside each other, E8).
- `END_CLEAR` 0.035; `RETREAT_UP` 0.140, `RETREAT_Z_MAX` 0.40, `RETREAT_RISE` 3.

Functions:
- **`_rot_about(axis, theta)`** - Rodrigues rotation matrix about a unit axis.
- **`grip_half_separation(length, end_clear=END_CLEAR)`** - `length/2 - end_clear`, hands about 15%
  in from the ends.
- **`left_sign(axis_angle)`** - which end the left arm grips, decided once at theta = 0: +1 when
  sin(axis) >= 0, so each arm starts on its own side.
- **`_ends(centre, axis_angle, s, R_tool, theta=0.0, sign_left=None, grip_dz=None)`** - the two hand
  poses gripping the ends of an object rotated by `theta` about the horizontal axis perpendicular to
  its own. Both the grasp offset and the tool rotation are multiplied by the flip rotation, which is
  the rigid-grip rule (position and orientation both follow the object). Two design points are in
  its docstring: the assignment is fixed, not sorted by y (the 170 mm swap), and `grip_dz` is applied
  along the object's own "up" so it rotates with it - +z when lying, -axis when standing - keeping
  the palm 63 mm from the axis of a 45 mm body in both. `grip_dz` defaults at call time so sweeps
  can vary it (a default bound at definition time once made a sweep test one value,
  SESSION_HANDOVER 22b). `s` may be a `(left, right)` pair for the centre-grip experiment; no caller
  passes a pair.
- **`_leg(start, end, n=SAMPLES_PER_LEG)`** - interpolate positions between station pairs, excluding
  the start, holding the end orientation (every leg here is a translation).
- **`parked_right(centre_xy, axis_angle, s, flip_z, out)`** - the one definition of where the
  withdrawn lower hand waits: its pose at the handover angle, moved `out` along -axis, with the tool
  levelled. Always derived from the flip-station height; recomputing it from the lowered centre once
  sank the parked hand into the floor and made a 140 mm jump at a phase boundary.
- **`_withdrawn(right_p, axis_angle, out)`** - move a point `out` along -axis, back towards the end the
  right hand gripped; retreating along the rotation axis instead was out of reach, and the other way
  drove into the base.
- **`_hold_left_move_right(left_pose, right_start, right_end, n)`**, **`_hold_right_move_left(left_start,
  left_end, right_pose, n)`** - move one hand while the other holds still.
- **`approach_waypoints(centre_xy, cz, axis_angle, s, hover_dz)`** - hover, then descend onto both ends.
- **`lift_waypoints(centre_xy, cz, axis_angle, s, flip_z)`** - lift the still-horizontal object to the
  station.
- **`yaw_waypoints(centre_xy, psi_from, psi_to, s, flip_z, step=4 deg)`** - rotate the held object about
  the vertical to the canonical axis, with the hand assignment pinned from `psi_from`. The docstring
  explains why the flip cannot take an arbitrary yaw: the envelope is one-sided (axis lines 65-90 deg
  work, nothing above 90), because at the top of the flip the welded wrist sits LG + grip_dz = 95 mm
  along the object's axis, which pushes it 0.340 m from the shoulder against the then 0.320 m
  reach limit when cos(psi) < 0; neither `FLIP_DIR` nor any station fixed it, while the grasp is symmetric over
  +/-20 deg.
- **`flip_waypoints(centre_xy, axis_angle, s, flip_z, n=FLIP_SAMPLES, upto=None, frm=0.0)`** - the
  collaborative flip from `frm` to `upto` (default `FLIP_HANDOVER`), `n` samples, both hands.
- **`finish_flip_waypoints(centre_xy, axis_angle, s, flip_z, upto=None, n=6, out)`** - the left hand
  alone from the handover angle to 90 deg while the right waits at `parked_right`.
- **`clear_waypoints(centre_xy, axis_angle, s, flip_z, out)`** - the right hand withdraws from its
  handover pose to the parked pose while the left holds the object still.
- **`lower_waypoints(centre_xy, axis_angle, s, upright_cz, flip_z, out)`** - the left hand lowers the
  upright object until its centre is at `upright_cz` (the node passes `upright_cz + place_drop`).
- **`settle_waypoints(centre_xy, axis_angle, s, upright_cz, drop, flip_z, out)`** - the last `drop`
  after the release, fingers still shut, so the object settles instead of being driven into the floor.
- **`release_waypoints(centre_xy, axis_angle, s, upright_cz, clear, flip_z, out)`** - lift the opened
  left hand `LOWER_CLEAR` straight up.
- **`_tool_at(axis_angle, theta)`** - the tool rotation at flip angle `theta`.
- **`retreat_to_travel_waypoints(centre_xy, axis_angle, s, upright_cz, clear, flip_z, out)`** - lift
  the left hand, wrist still rolled, to `min(0.40, max(2·upright_cz + 0.14, start + 0.02))` in three
  steps before the joint-space move home. The fault it fixes: after release the hand sat 45 mm above
  the object's top, across the centreline, and `travel_pose()` went home in one 75-78 deg joint step
  that arced the open fingers around the standing object. The docstring gives the measured fingertip
  clearance along the move home for each rise height (0.30 -> +60 mm, 0.38 -> +82 mm, 0.46
  unreachable), and two worse attempts (levelling the wrist drove the tips 10 mm into the object;
  a Cartesian crossing flipped the elbow branch, a 197 deg step).
- **`full_cycle(centre_xy, cz, upright_cz, axis_angle, s, flip_z=None, drop=None)`** - every waypoint
  of one cycle including the retreat, with `flip_z` and `drop` threaded through explicitly: leaving
  them to each phase's default once made a flip_z sweep evaluate one height 130 times.
- **`left_ends_on_top(axis_angle, s, flip_z)`** - True if the flip leaves the welded hand above the
  object; asserted by the suite.
- **`is_continuous(pairs, max_step=0.12)`** - no hand jumps more than 0.12 m between waypoints.

The phases after the yaw alignment call `_ends` without a sign, so they use `left_sign(LATERAL)` =
+1; that agrees with the pick because both configured objects present at 75 and 105 deg
(sin > 0), the dormant condition `test_flip_direction_matches_the_hand_that_must_end_on_top` records.

**`reorient/.../choreography.py`** (md5 7264edc0, 515 lines) has the same 23 defs (`_rot_about`,
`grip_half_separation`, `left_sign`, `_ends`, `_leg`, `parked_right`, `_withdrawn`,
`_hold_left_move_right`, `_hold_right_move_left`, `approach_waypoints`, `lift_waypoints`,
`yaw_waypoints`, `flip_waypoints`, `finish_flip_waypoints`, `clear_waypoints`, `lower_waypoints`,
`settle_waypoints`, `release_waypoints`, `_tool_at`, `retreat_to_travel_waypoints`, `full_cycle`,
`left_ends_on_top`, `is_continuous`). Three things changed in `reorient-new`:
- `_ends` accepts a `(s_left, s_right)` pair, added for the centre grip that DESIGN.txt then
  rejected.
- `parked_right` returns a levelled tool rotation instead of the grasp's: the inherited roll put the
  withdrawn right hand at j6 = -149 deg, 90% of travel, on a joint that saw 0.17 rad of tracking
  error (DESIGN.txt 23 Sep (2) item 4; -111 deg after).
- `flip_waypoints` gained `frm`, so the flip can be commanded in segments with the object's real
  tilt sampled between them (STORY §5 "The check that finally made failures legible").

#### `task_node.py` - the section B state machine (`reorient-new` in full)

md5 1b0ed1a2 (1559 lines). One node, `task_node`, running the section in a background thread. It
shares its skeleton with section A's node - several methods are the same code, ported (`_b1.py`,
ERROR_CATALOGUE) - but by 22 Sep the two had diverged far enough that they are separate files with
the same method names.

Subscribes: `/odom`, `/joint_states`, `/imu`, `/ft/left`, `/ft/right`, `/contact/<finger>` (four),
`/scan`, `/model/<obj>/pose`, `/grasp/<obj>/state`. Publishes: `/cmd_vel`, both arm trajectory
topics, `/gripper_controller/commands` (eight values: four closures, four curls), `/verify/run`,
`/grasp/<obj>/attach` and `/detach`. Parameters (default; config value): `reach` (0.26; 0.30),
`flip_z` (0.22; 0.24), `hover_dz` 0.10, `open_pos` (0.062; 0.065), `rotate_speed` 0.45,
`settle_tol` 0.08, `grasp_mode` (friction; suction), `weld_rescue` (true; false), `slip_warn_mm` 5,
`slip_abort_mm` 15, `regrasp_attempts` 2, `regrasp_deeper` 0.004, `dt_grasp` 2.0, `dt_flip` 2.5,
`place_drop` 0.010, `flip_handover_deg` (60; 70), `wall_band`, `wall_max_rms` 0.03, `heading_tol`
0.004, `tilt_tol_deg` 8, `move_tol` 0.030, `settle_recheck_s` 2.0, `tilt_warn_deg`, `tilt_abort_deg`,
`force_warn_n`, `force_abort_n`, `order`, per object `azimuth`, `cz`, `upright_cz`, `length`,
`axis_yaw`, `close`, `round`, and `autostart`. (`tilt_tol_deg`, `move_tol` and `settle_recheck_s` are
not in the `task_node` block of the config, so the node runs on its defaults, which equal the
`verify_node` values. No object `mass` is loaded, so every report line uses the 0.45 kg default.)

Key constants:
- `ALL_JOINTS` - the 16 joints `run()` waits for (twelve arm joints and the four closures; the tip
  joints are not included). `LATERAL` pi/2, the canonical axis. `FINGER_SENSORS`.
- `MIN_LOAD_SHARE` 0.25 - the smallest share of the wrist load the unwelded hand may take and still
  count as holding; the 20 Sep run measured 1.7 N against 6.1 N (22%) while both hands read 2/2 in
  contact (SESSION2_HANDOVER round 3).
- `FINGER_EFFORT_LEFT_N` 6.0, `FINGER_EFFORT_RIGHT_N` 1.5, `PAD_HALF_LEN` 0.020 - must match the URDF
  (`test_the_reported_constants_match_the_hardware`).
- `PAD_MU` 2.2, `OBJECT_MU` 1.5, `FRICTION_MU = min(...)` = 1.5: Gazebo combines two surfaces by the
  minimum, so reporting the pad's 2.2 "would overstate every GRASP QUALITY line by 47%".
- `FRICTION_MARGIN_MIN` 2.0; `CONTACT_FRESH_S` 0.4 s.

Functions:
- **`norm_ang(a)`** - wrap to [-pi, pi].
- **`_as_bool(v, default=True)`** - parse a config boolean without `bool('false')` being True; a
  text-parsed `round: false` would otherwise have curled the tips into the box's face. The harness
  caught it by reporting a cuboid as round (DESIGN.txt 23 Sep (2)). (`weld_rescue` and `autostart`
  are still read with plain `bool()`.)
- **`TaskNode`**
  - **`__init__()`** - parameters through the nested **`p(name, default)`**; the per-object dict with
    `round` parsed by `_as_bool`; `self.place_drop` and `ch.FLIP_HANDOVER` assigned from the config
    (the comment records that both were once read but never assigned because a patch's anchor did not
    match - the third E22/E23-class fault); state for the slip monitor, the digest, the contact
    stamps; publishers and subscriptions; the run thread unless `autostart` is false.
  - **`_on_odom`, `_on_js`, `_on_truth`** - store odometry, joint positions and ground truth.
  - **`log(s)`** - info log that also records every starred (`***`) line with the current phase, for
    the end-of-cycle digest.
  - **`_curl_for(closure)`** - the distal curl for a finger command: 0 when open, `CURL_CLOSED` at
    `CLOSE_REF`, linear between, so the tips sweep in as the hand closes and finish under the equator.
    Returns 0 when `curl_this_object` is false: on a flat face the curl drove 16.1 mm in against the
    2.0 mm intended, which was the 19 N wrist load and the 0/2 pads touching on the box.
  - **`grippers_side(side, val, settle=0.8, ramp=0.6, steps=12)`** - ramp one hand's fingers while
    re-sending the other hand's current values (the controller takes all joints in one array);
    needed because the two hands release at different times.
  - **`grippers(val, settle=1.0, ramp=0.8, steps=16)`** - ramp both hands, publishing closures and
    curls together (E5).
  - **`_axis_vec(q)`**, **`_tilt_deg(name)`** - the object's long axis as a world unit vector, and its
    angle from vertical.
  - **`_on_imu`, `overload`, `check_base_level`, `check_wrist_load`, `check_grip`, `check_lifted`** -
    as in section A's node, with `check_grip` reading contact through `touching()` and `check_lifted`
    tolerant to 0.05 m.
  - **`check_yaw(name, want_world_deg, tol=10.0)`** - YAW CHECK on the object's 3D axis; if it slipped
    in the grip the flip runs on an axis it does not have and "an axis error becomes final tilt
    one-for-one".
  - **`_on_contact(key, msg)`**, **`touching(sensor)`** - contact as a timestamp, touching meaning
    reported within 0.4 s. The subscription comment gives the reason: `len(msg.contacts) > 0` latched
    high after the first touch - every run read 2/2, including one where the right hand was watched
    losing the object (SESSION2_HANDOVER round 3).
  - **`_obj_in_base(name)`** - the object's true centre in the base frame, using the wall pose fix.
  - **`_obj_in_left_hand(name)`** - the same point in the left hand's own frame (FK). The docstring is
    the slip-monitor fault: measuring against the hands' midpoint in the base frame gave an apparent
    movement of `2·grip_dz·sin(theta/2)`, exactly 15.0 mm at 34.9 deg, which aborted every flip at
    35 deg in both grasp modes; in the holding hand's frame a held object is stationary by
    construction (STORY §3).
  - **`capture_grasp_reference(name)`** - record that position once the fingers have closed.
  - **`slip_mm(name)`** - distance moved since the reference, or None when unmeasurable ("NOT the same
    as zero").
  - **`report_self_collision(name, deg)`** - SELF-COLLISION after each flip segment, using the one
    `col.self_clearance` (optimistic) on the left arm's current joints. The comment: "Computing it
    inline here is how three wrong versions came to exist." It builds the capsules with no finger
    opening (`finger_pos` 0), and `last_left_q` is never set, so it always uses the measured joints.
  - **`report_abnormal_digest(name)`** - every starred line of this cycle, in order, with its step, and
    with the stars stripped so they are not counted twice. The order tells which failure was causal:
    "19 N on a wrist, 0/2 pads touching and a slip stop are three lines far apart in the log, and they
    are all one fault."
  - **`report_single_hand_torque(name)`** - at the handover, the worst gravity torque over the
    single-handed phase, with the lever arm `|half·cos(theta) - grip_dz·sin(theta)|` (zero at
    73.6 deg), against the pad's `2 x 6 N x 0.020 m` = 0.240 N·m; the worst is 0.110 N·m at 90 deg,
    2.2x. The docstring records the misdiagnosis this number ended: 0.375 N·m (the horizontal case)
    led to a jaw redesign and doubled finger effort chasing "a 4.2x deficit that was really a 0.98x
    margin".
  - **`friction_margin(name, label)`** - GRASP QUALITY: `(2 x 6 + 2 x 1.5) N x 1.5` = 22.5 N of
    friction against the weight, 5.1x, against a 2.0x minimum.
  - **`check_slip(name, label)`** - SLIP CHECK against the warn and abort limits. Defined but not
    called; slip is checked inside `send_pair` instead.
  - **`regrasp(name)`** - open slightly, close 4 mm deeper (the fingers stall at the effort limit, so
    closing further raises the force), and re-capture the reference.
  - **`engage_grasp(name)`** - take hold according to `grasp_mode`. `suction`: log the rating
    (2 cups x 42.4 N = 84.8 N against 4.41 N, 19.2x), set `contacts_are_filtered` (attaching pulls
    the object into the robot's tree, so Gazebo filters finger contacts - "the honest caveat"), attach
    the DetachableJoint and capture the reference. `weld`: attach and capture. `friction`: capture only.
  - **`release_grasp(name)`** - detach if welded; clear `holding`.
  - **`weld_rescue_now(name, why)`** - if enabled, weld the object rather than drop it, and say so
    loudly; the config turns it off because a rescue "converts a FAILED friction grasp into a reported
    pass" (DESIGN.txt 23 Sep (2)).
  - **`hand_contact(side)`** - how many of a hand's fingers are touching now.
  - **`check_both_hands_holding(name, label)`** - BIMANUAL CHECK at the end of the joint flip: both
    hands touching and the right wrist carrying at least 25% of the load; "a finger brushing the
    surface registers exactly like a finger bearing load". In suction mode it reports "not
    measurable" instead of a false failure, because a contact count after the attach is what made
    an earlier version vacuous (STORY §3 "Four checks that could not fail").
  - **`check_handover(name, before_xyz, was_touching, tol=0.03)`** - HANDOVER CHECK: was the lower hand
    touching immediately before it opened, and did the object sag more than 30 mm when it did. The
    old version measured only the sag, which could not fail because the object was welded to the
    other hand; "it would have reported success with the right arm physically removed". Not
    measurable in suction mode.
  - **`check_flip_progress(name, commanded_deg)`** - FLIP PROGRESS after each segment: the true tilt
    from vertical against `90 - commanded`. Before it, a failed flip reported only "axis 90.0 deg from
    vertical", which cannot say whether the object never turned, turned back or was dropped
    (STORY §5).
  - **`check_upright(name, label)`** - FLIP CHECK / STAND CHECK: tilt within `tilt_tol_deg` (8 deg).
  - **`check_stands(name, start_xy, settle=2.0)`** - upright at release and again 2 s later (an
    aspect-2.7 object can pass and then topple), plus DRIFT CHECK within `move_tol`.
  - **`release_all(name=None)`**, **`relocalise(tries=8, prior=None)`**, **`base_frame_yaw(world_yaw)`**,
    **`face(azimuth, tol=None, max_turns=4)`** - as in section A (the port of `_b1.py`, with
    `face()` now retrying a failed confirmation instead of breaking).
  - **`heading_now()`** - the measured heading, else bias-corrected odometry.
  - **`aim(azimuth, radius)`** - as in section A but without the radius clamp, and it returns
    `((x, y), corrected)` so the caller can refuse to grasp without a fix: "Falling back to the
    nominal point silently is how a measured-position design degrades into the open-loop one it
    replaced."
  - **`set_grasp(name, attach, tries=6)`** - attach or detach and wait for the plugin's confirmation.
  - **`send_pair(tl, tr, extra_wait=5.0)`** - publish and wait, like section A's, with two additions.
    The protective stop depends on whether it is carrying: holding something, freeze (moving is how it
    gets crushed); empty-handed, publish the travel pose and retreat, because freezing mid-transit is
    what stranded both arms extended on 20 Sep. And slip-reactive control: past `slip_abort` it holds,
    regrasps up to `regrasp_attempts` times and falls back to `weld_rescue_now`; past `slip_warn` it
    pauses 0.5 s once. The comment on 5.0 s: cutting it to 2.0 at gain 1.9 made quiet phases report
    "did not converge". Note that "REGRASP HELD" compares slip against the reference `regrasp()` has
    just re-captured, so it reads about zero - the vacuous check STORY §3 lists; the harness log shows
    it after every SLIP STOP.
  - **`move(pairs, dt)`**, **`travel_pose()`** - `send_pair` on `ac.pair_trajs(pairs, dt, t0=1.5)`; both
    arms to the parked pose.
  - **`cycle(name)`** - one stand-up. 1/7: travel pose, `face(azimuth)` (abort if unconfirmed: here a
    heading error becomes final tilt). Then, **after** the turn, `psi_pick = base_frame_yaw(axis_yaw)`
    and `aim()`, aborting without a position fix; the long comment is the box bug - computed before
    `face()`, psi was 51.45 deg instead of 104.78 for the box, each hand 67 mm from its end, while
    the bottle at azimuth 0 hid it (STORY §3 "The box that was off by 53 deg"). 2/7: open, hover and
    descend (`dt_grasp`); non-convergence alone no longer aborts - only `overload()` does, because at
    gain 1.9 every phase misses its tolerance and the danger is base tilt with fingers in the floor.
    3/7: set `curl_this_object` from `round` and log the JAW line, close, GRIP / LOAD / BASE checks,
    GRASP QUALITY, `engage_grasp` (abort if unconfirmed). 4/7: lift to `flip_z`, LIFT CHECK. 5/8 and
    4b/8: yaw-align to `LATERAL`, YAW CHECK; the flip to `FLIP_HANDOVER` in three equal segments,
    each followed by FLIP PROGRESS and SELF-COLLISION; BIMANUAL CHECK. 6/8: read right-hand contact,
    open the right hand, HANDOVER CHECK, withdraw it. 7/8: ONE-HAND TORQUE, record the object's
    position, the left hand finishes to 90 deg. 8/8: lower to `upright_cz + place_drop`, release,
    settle, FLIP CHECK, open the left hand, BASE CHECK, the double STAND CHECK and DRIFT CHECK, lift
    off. 9/9: the retreat rise, travel pose, the digest.
  - **`_safe_run()`** - `run()` with exceptions logged and the base stopped.
  - **`return_home()`** - park the arms, then face heading 0: arms first, because turning with the
    arms out is how the 20 Sep run swept its objects across the room. Also driven by the harness,
    because a method only `run()` calls had never been executed offline.
  - **`run()`** - wait for odometry and the 16 joints, detach and open, travel pose, cycle each object,
    release everything, open, `return_home()`, `TASK COMPLETE`, a SLIP SUMMARY, then `/verify/run`.
- **`main(args=None)`** - init, spin, shut down.

**`reorient/.../task_node.py`** (md5 c54393a8, 1328 lines) has 52 defs: `norm_ang`, `TaskNode`,
`__init__`, `p`, `_on_odom`, `_on_js`, `log`, `grippers_side`, `grippers`, `_on_truth`, `_axis_vec`,
`_tilt_deg`, `_on_imu`, `overload`, `check_base_level`, `check_wrist_load`, `check_grip`,
`check_lifted`, `check_yaw`, `_on_contact`, `touching`, `_obj_in_base`, `_obj_in_left_hand`,
`capture_grasp_reference`, `slip_mm`, `report_single_hand_torque`, `friction_margin`, `check_slip`,
`regrasp`, `engage_grasp`, `release_grasp`, `weld_rescue_now`, `hand_contact`,
`check_both_hands_holding`, `check_handover`, `check_upright`, `check_stands`, `release_all`,
`relocalise`, `base_frame_yaw`, `heading_now`, `aim`, `set_grasp`, `send_pair`, `move`,
`travel_pose`, `face`, `cycle`, `_safe_run`, `return_home`, `run`, `main`. What `reorient-new` changed
and why:
- **Grip constants.** `FINGER_EFFORT_N` 6.0, `RIDGE_W` 0.015 and `FRICTION_MU` 1.5 became the
  left/right efforts, `PAD_HALF_LEN` and the minimum of two mu values: the asymmetric grip replaced a
  symmetric 6 N one, and the pad length rather than the ridge spacing now sets the one-hand torque
  (DESIGN.txt changes 3-5). `report_single_hand_torque` changed from
  `mu x 2 x 6 N x RIDGE_W` ("jaw provides" 0.270 N·m, 2.4x) to `2 x 6 N x PAD_HALF_LEN` (0.240 N·m,
  2.2x), and `friction_margin` from four fingers at 6 N to 2 x 6 + 2 x 1.5 N.
- **Added** `_as_bool`, the `round` key and `_curl_for`, and every gripper publish gained the four
  curl values (the two-phalanx finger and the shape-aware curl).
- **Added** the `suction` branch of `engage_grasp` and `contacts_are_filtered`, which makes BIMANUAL
  and HANDOVER CHECK say "not measurable" in suction mode.
- **Added** `check_flip_progress` with the three-segment flip, `report_self_collision`, and the
  phase labels with `report_abnormal_digest`.

#### `verify_node.py` - is each object upright where it started? (identical in both folders)

md5 021219f6. Section A asked a position question; section B asks an orientation question. The node
reads each object's real quaternion, computes the angle between its long axis and vertical, and
also checks drift, "since standing an object up by throwing it would technically satisfy an
orientation-only test". It has the same two-source design as section A's (PosePublisher topics
primary, the world pose stream as fallback, in separate dicts), and reports when `task_node`
publishes `/verify/run` and on Ctrl-C. Its docstring and one report line still mention
`/model_poses`, the topic nothing ever published (E25).

Subscribes: `pose_topic` (default and launch value `/world/reorient/pose/info`),
`/model/<obj>/pose`, `/verify/run`. Publishes nothing. Parameters: `tilt_tol_deg` (default 20; config 8), `move_tol`
(0.10; 0.030), `reach` (0.26; 0.30), `objects`, per object `azimuth` and `upright_cz`. Drift is
measured from the configured spot `reach·(cos az, sin az)`.

- **`axis_from_quat(x, y, z, w)`** - the body's local +z in world coordinates.
- **`_matches(frame, name)`** - accept `name`, `name/...`, `name::...`.
- **`VerifyNode`**
  - **`__init__()`** - parameters via the nested **`p(name, default)`**, the expected positions,
    both subscriptions, the `/verify/run` subscription and a 12 s probe timer.
  - **`_on_model_pose(name, msg)`**, **`_on_poses(msg)`** - store the primary and fallback poses.
  - **`pose_of(name)`** - primary wins, with its source.
  - **`_first_check()`** - after 12 s, say whether ground truth is arriving at all.
  - **`report()`** - per object the tilt from vertical (folded to 0-90 deg), drift and height, PASS if
    tilt and drift are inside tolerance, then `RESULT: n/2 objects standing upright`.
- **`main(args=None)`** - spin; report on Ctrl-C.

#### `config/objects.yaml` - section B parameters (`reorient-new`)

`task_node` block:
- `reach` 0.30, `flip_z` 0.24 - the flip station, re-swept after the grasp offset (the comment:
  "this station clears by 38.8 mm where the old one cleared by 13.8"); `hover_dz` 0.10; `open_pos`
  0.065.
- `tilt_warn_deg` 1.5, `tilt_abort_deg` 4.0, `force_warn_n` 15, `force_abort_n` 30 - protective stop.
- `wall_band` [0.15, 1.60], `wall_max_rms` 0.03, `heading_tol` 0.004 - localisation.
- `place_drop` 0.010 - released 10 mm above the floor, the rest settled on friction.
- `flip_handover_deg` 70.0 - both hands rotate to here, then the lower hand withdraws.
- `grasp_mode: suction` - the long comment keeps both arguments: friction, under which the second
  hand is load-bearing and BIMANUAL/HANDOVER report real numbers, and suction, "the mode that
  actually stood BOTH objects upright in Gazebo", with the trade stated - a suction attachment fully
  constrains the object, so the bimanual claim rests on the lift and the 0-70 deg rotation. `weld`
  is the third option.
- `weld_rescue: false`; `slip_warn_mm` 5.0 and `slip_abort_mm` 15.0 (the comment says "relative to
  the midpoint of the two hands", which predates the move to the left hand's frame);
  `regrasp_attempts` 2; `regrasp_deeper` 0.004.
- `rotate_speed` 0.45 rad/s; `settle_tol` 0.08 rad; `dt_grasp` 2.0 and `dt_flip` 2.5 s per waypoint.
- `order` [bottle, box] - "the third object returns once two work".
- `bottle`: `round: true`, `azimuth` 0, `length` 0.240, `axis_yaw` 75 (15 deg off tangential),
  `cz` 0.045, `upright_cz` 0.12, `close` 0.048. `box`: `round: false`, `azimuth` -55, `length` 0.220,
  `axis_yaw` 50 (105 deg in the base frame, bracketing tangential), `cz` 0.045, `upright_cz` 0.11,
  `close` 0.048. The shared `round` comment gives the bite at 0.637 rad of curl: 2.0 mm into a 45 mm
  cylinder, 16.1 mm into a flat face.
- The header comment's "close = 0.045 ... 8 N effort limit" is from an earlier revision.

`verify_node` block: `tilt_tol_deg` 8.0 (20 before the grasp axis was measured, because axis error
became tilt one-for-one), `move_tol` 0.030 ("what a clean stand-up costs"), `settle_recheck_s` 2.0
(read by neither node from this block), `objects`, `reach` 0.30, per object `azimuth` and
`upright_cz`.

**`reorient/.../config/objects.yaml`** differs in four places: `grasp_mode: friction`,
`weld_rescue: true`, no `round` keys, and `close: 0.054` for both objects - the value for the ridged
jaw, 6 mm plate + 6 mm ridge + 42.4 mm seat (DESIGN.txt 22 Sep 18:15). STORY §3's gripper table
records the consequence when the ridges were removed and `close` stayed at 0.054: the fingers closed
3 mm short and "mimed an entire cycle over a bottle that never moved", while 32 offline checks
passed because the suite's `PAD_REACH` still assumed the ridge.

#### `test/harness.py` - the real section B node against a fake robot (`reorient-new` in full)

md5 793f995f (697 lines). The same design and purpose as section A's harness (documented there);
the stubs are the same code: **`_ns`** (with **`M`**, **`M.__init__`**), **`_Vec`**, **`_Quat`**,
**`_Pose`**, **`_Twist`** (each with `__init__`), **`_Logger`** (`__init__`, `_emit`, `info`,
`warn`, `error`), **`_Param`** (`__init__`), **`_Pub`** (`__init__`, `publish`), **`FakeNode`**
(`__init__`, `get_logger`, `get_parameter`, `create_publisher`, `create_subscription`,
`create_timer`), **`install_stubs`** (with **`mod`**) and **`load_params`**. What is specific to
section B:

- **`FakeRobot`**
  - **`__init__(objects)`** - adds `gripped` (a perfect friction grasp: closing past the surface holds
    the object - added because with `grasp_mode: friction` nothing was ever picked up), `hold` (each
    held object's pose in the left hand's frame) and `grasp_axis_err`.
  - **`odom_msg`, `scan_msg`, `joint_msg`, `contacts_msg`** - as in section A (the scan is again of
    walls at `wr.WALL_A_X`/`WALL_B_Y`).
  - **`pose_msg(name)`** - for a carried object, a quaternion whose local +z is the object's actual
    3D axis (`axis3`), "so a flipped object really does read as vertical"; otherwise the lying pose.
  - **`feed()`** - as in section A, with the bind width 0.045 + 0.012 m, the ridge-era pad reach.
  - **`_grasp_midpoint()`** - world midpoint of the two grasp points, to decide whether an object is
    between the hands when they close.
  - **`_carry()`** - carry each welded or gripped object with the LEFT hand: at the first update it
    records the object's centre and axis in the left hand's frame, then derives the world pose from
    that hand alone, as a DetachableJoint does. Averaging the two hands went wrong the moment the lower
    hand withdrew and reported 79 deg from vertical for a correctly stood object. At capture it also
    checks the hand line against the object's true world axis, with no silent fallback: the key is
    `axis_deg`, and comparing against a missing key with a default would compare the measurement with
    itself - the fourth vacuous check in STORY §3.
  - **`on_publish(topic, msg)`** - as in section A, plus: closing past the bind width grips any object
    within 60 mm of the hands' midpoint, opening releases it.
  - **`grasp_state_msg(name)`** - `attached` if welded or gripped.
- **`run()`** - as in section A, but it finds the node's move method by name (`move_arms` in section
  A, `move` here); **`spy_move(pairs, dt)`** records IK failures; **`spy_yaw(*args, **kw)`** reads
  the two angles by position because the sections' signatures differ ("guessing wrong made the
  harness report an 85 degree rotation that was never commanded"); **`on_pub(topic, msg)`** echoes
  the grasp state; and after the cycles it calls `return_home()`.
- **`main()`** - twelve checks via **`check(ok, msg)`**: both cycles and `return_home()` returned
  True; no IK failures; nothing left welded; yaw rotation at most 95 deg; the grasp axis in the world
  within 6 deg of the object's, per object, and recorded for every object; no ERROR lines; no
  starred runtime failure outside `UNMODELLED`; no WARN lines except deadband notes and the flip
  non-convergence that cascades from an excluded SLIP STOP. `UNMODELLED` lists SELF-COLLISION,
  FLIP PROGRESS, FLIP CHECK, STAND CHECK, DRIFT CHECK, YAW CHECK, LIFT CHECK, SLIP STOP, SLIP CHECK and
  SLIP WARNING, because this fake has a constant frame error in the carried object (it reports
  z = 0.143 m for an object at 0.240 m, and about 97 mm of slip). DESIGN_7DOF.md (27 Sep) found the
  cause: the fake captured the held pose on the first arm trajectory after the grasp, when only the
  LEFT arm had been updated. Re-run for this guide: 12/12, with SLIP STOP 97.5 mm and LIFT CHECK
  z = 0.143 in the (excluded) log lines.

**`reorient/.../test/harness.py`** (md5 9bee1499) has the same 50 defs and differs only in
`UNMODELLED`, which lacks SELF-COLLISION and FLIP PROGRESS (neither check existed yet). Unlike
section A, neither reorient suite runs the harness as a test; it is run separately.

#### `test/test_flip.py` - the section B offline suite (`reorient-new` in full)

md5 63f7985f (41 tests, all passing on the re-run; worst clearance +13.8 mm at the floor, arm-arm
+0.123 m bottle / +0.103 m box). The docstring names the three faults it was rebuilt to catch - a
hand under the object, the arms swapping targets, and the welded hand trapped below. Module values:
`REACH` 0.30, `FLIP_Z` 0.24, `OPEN_POS` 0.065, `MIN_CLEARANCE` 4 mm, `GRIP_DZ` 0.025, `PICK_PSI` 75 /
105 deg, `CANON_PSI` 90, and its own `OBJECTS`. Many tests read the URDF, the config and the node's
source rather than restating constants, which is STORY §4's lesson "derive constants, never restate
them".

Helpers:
- **`_pad_reach()`** - how far the pad face stands proud of the commanded finger position, read from
  the URDF (half the pad thickness, plus `RIDGE_H` if declared). It was a constant 0.012 and stayed
  so when the ridges were removed: "a gripper that closed 3 mm SHORT OF THE OBJECT passed all 32
  checks". `PAD_REACH` is its value (0.006 now).
- **`_s(o)`**, **`_psi(name)`**, **`_cycle(o, name=None)`** - grip half-separation; pick yaw; the full
  cycle (approach, lift, yaw, flip, clear, finish, lower, settle, release).
- **`_binding_half_width(o)`** - as in section A.
- **`_urdf_dir()`**, **`_finger_efforts()`**, **`_pad_half_length()`**, **`_pad_mu()`**,
  **`_object_mu()`**, **`_commanded_curl()`** - read the URDF directory; the left/right finger efforts
  from the `arm_6dof` calls in `robot.urdf.xacro`; half the pad length along the object; the pad mu;
  the single mu shared by the object models; `CURL_CLOSED` from `arm_commander.py`.

Tests:
- **`test_palm_clears_the_object_in_both_orientations`** - the palm clears a lying object's top and a
  standing object's side by 4 mm (E6, with the offset rotating with the object).
- **`test_fingers_do_not_gouge_into_the_object`** - penetration 1-4 mm using `PAD_REACH`.
- **`test_grip_holds_the_object_after_the_weld_is_released`** - one hand at 2 x 3 N, mu 1, exceeds
  1.15x the weight during the settle.
- **`test_the_two_handed_phase_stops_at_the_handover_angle`** - the two-handed share is 50-80% of 90 deg
  and the joint flip ends exactly at the handover angle.
- **`test_the_finish_phase_moves_only_the_welded_hand`** - the parked hand never moves and the finish
  reaches vertical.
- **`test_the_node_assigns_every_attribute_it_reads`** - every `self.x` read in the node is assigned,
  a method, or node API (the `place_drop`/`FLIP_HANDOVER` fault).
- **`test_the_runtime_checks_are_actually_wired_in`** - the six checks are defined and called, and the
  stand check is sampled at release and after settling.
- **`test_every_choreography_call_has_the_right_arity`** - every `ch.*` call against its real
  signature (E23).
- **`test_pick_yaws_bracket_the_canonical_axis`** - one object each side of 90 deg, each 5-20 deg off.
  (Its docstring says this covers both branches of `left_sign()`; 75 and 105 deg both have
  sin > 0, so both take the +1 branch.)
- **`test_the_flip_only_ever_runs_at_the_canonical_axis`** - the node calls `flip_waypoints` with
  `LATERAL` and the yaw alignment comes first (the one-sided envelope).
- **`test_yaw_alignment_reaches_the_canonical_axis`** - the yaw phase ends at 90 deg.
- **`test_flip_direction_matches_the_hand_that_must_end_on_top`** - `FLIP_DIR = -left_sign(canonical)`
  and the welded hand ends on top; the docstring records that -1 is right only while sin(psi) >= 0.
- **`test_every_waypoint_is_reachable`** - IK for the whole cycle.
- **`test_the_flip_needs_the_wrist_pitch_it_was_given`** - the flip's worst |q5| is under the limit
  and above 1 rad, so shrinking the limit fails a test.
- **`test_the_welded_hand_ends_up_on_top`** - invariant 3.
- **`test_the_arms_never_swap_targets`** - the left hand rises and the right falls monotonically
  through the flip, with a 6 mm allowance for the real dip caused by the rotating offset - thirty
  times smaller than the 170 mm swap (invariant 2).
- **`test_no_hand_is_ever_under_the_object_when_it_is_set_down`** - at release the left hand is above
  the object's centre and the parked right hand is beside it, not below (invariant 1).
- **`test_collision_model_agrees_with_the_ik`** - 200 random configurations to 1e-9.
- **`test_no_body_collides_anywhere_in_the_cycle`** - worst clearance above 4 mm (coarse model; it
  does not include self-collision).
- **`test_fingertips_stay_above_the_floor`** - more than 15 mm at the grasp.
- **`test_path_is_continuous`** - no step of 80 mm or more.
- **`test_arms_start_on_their_own_sides`**.
- **`test_fingers_actually_reach_the_object`** - the pad face reaches the surface, squeezes at most
  6 mm, and the open fingers clear by 5 mm.
- **`test_upright_height_is_half_the_length`** - `upright_cz` = length / 2.
- **`test_config_matches_this_file`** - `reach`, `flip_z`, `open_pos` (once unchecked: 0.070 would
  over-travel the 0.065 joint and "every test still passed"), `flip_handover_deg` against the module,
  and each object's values.
- **`test_the_arms_load_already_parked`** - every arm joint's `init` equals the travel pose and the
  gain is 1.9 (STORY §3 "The startup windmill"; its assertion message: "This has been changed three
  times now").
- **`test_the_grasp_frame_is_resolved_after_the_turn`** - in the node's source, `face()` precedes
  `psi_pick`, which precedes the approach, and the grasp centre is not hard-coded to `(reach, 0)`
  (the box bug).
- **`test_the_retreat_does_not_sweep_the_standing_object`** - the fingertips (nested **`tip_state(q)`**
  and **`tip_clearance(q, top)`**) stay more than 60 mm from the standing object through the retreat
  and the sampled joint-space move home. The threshold is calibrated: 76.7 mm with the rise, 45.0 mm
  without; the first version's 20 mm passed both. A bearing-sweep metric was tried and discarded
  (61.1 vs 60.7 deg).
- **`test_slip_is_measured_in_a_frame_that_rotates_with_the_object`** - a held object reads 0 mm of
  movement at 5, 15, 35, 60 and 90 deg of flip in the hand's frame (nested **`rel_at(theta)`**), and a
  real 12 mm shift still reads 12 mm, so the metric is correct rather than blind.
- **`test_one_hand_can_hold_it_once_the_support_hand_withdraws`** - `2 x effort x pad half-length` is
  at least twice the worst gravity torque from the handover to upright, and the pad fits within
  `END_CLEAR`. The docstring: the limit is the pad's length (a pad resists a moment up to N·a), not
  friction or ridges.
- **`test_the_support_hand_is_too_weak_to_fight_the_holding_hand`** - the right hand is weaker than
  the left, its maximum shear `2 x 1.5 N x 2.2` is under half the 19.5 N fight measured, and at least
  twice its share of the weight.
- **`test_the_reported_constants_match_the_hardware`** - the node's `FINGER_EFFORT_*`, `PAD_HALF_LEN`,
  `PAD_MU` and `OBJECT_MU` (nested **`const(name)`**) equal the URDF and model values, and the
  reported mu is the minimum of the two.
- **`test_the_distal_phalanx_wraps_below_the_object_equator`** - a tip segment exists; the commanded
  curl is within the joint limit; at some fraction of full curl the tip reaches inside the surface
  (by 0.5-4 mm - the upper bound was the missing one that let the tips sit 5.9 mm in) while more than
  25 mm below the equator and clear of the floor.
- **`test_the_pad_does_not_overhang_the_end_of_the_object`** - at least 10 mm of object beyond the pad
  (the 60 mm pad overhung).
- **`test_the_distal_curl_is_actually_commanded`** - every gripper publish carries `_curl_for`,
  `CURL_CLOSED` exceeds 0.3 rad, `_curl_for` does not short-circuit, and the controller lists four tip
  joints ("a second phalanx that is never driven is decoration").
- **`test_the_flip_is_impossible_at_4_and_5_dof_and_solvable_at_6`** - the proof STORY §1 quotes:
  the real flip waypoints for both objects at 0-90 deg in 10 deg steps, both hands, 40
  configurations; 6 DOF solves all 40; with j4 and j6 required within 2 deg of zero (4 DOF) none;
  with j4 alone (5 DOF) fewer than 20% (4 of 40 on the re-run); worst |j4| and |j6| above 45 deg
  (96.1, 133.1 and 159.9 deg for j4, j5, j6 on the re-run).
- **`test_nothing_on_the_pad_stands_proud_of_its_face`** - the suction cup's face is not beyond the
  pad face (ridges, over-reaching tips and a cup 1 mm proud were the same fault three times).
- **`test_the_fingertips_clear_the_floor_with_the_hand_OPEN`** - with the tip straight and curled, the
  fingertip is more than 5 mm above the floor at the grasp, and `collision.DISTAL_L` equals the URDF
  segment. A 30 mm segment had put the tip exactly at floor level while the suite reported 13.8 mm
  (E2 by a new route).
- **`test_the_gripper_parts_do_not_interfere_or_exceed_their_limits`** - `close` and `open_pos` inside
  the finger travel, the curl inside its limit, the cup inside the pad and short of the hinge, and the
  curled tips at least 10 mm apart with nothing between them (nested **`num(pat, src)`** reads the
  files). Written after five faults of one kind: something added to the finger whose consequence was
  not re-derived (STORY §5).
- **`test_the_curl_is_disabled_for_flat_sided_objects`** - the node gates the curl, parses `round`
  through `_as_bool` at its call site, the config declares `round` per object, and a flat face at full
  curl would be bitten more than 10 mm.
- **`test_self_collision_is_measured_and_its_state_is_known`** - the known open fault, pinned: the
  optimistic self-clearance of the left arm over 0-90 deg of flip must be at or above -22 mm and
  below zero. It fails if the fault gets worse and if it becomes clear, so the bound is tightened
  rather than left stale. On the re-run the worst is -11.2 mm at 90 deg (coarse model).

**`reorient/.../test/test_flip.py`** (md5 5e1db972, 31 tests; 40 defs: `_s`, `_psi`, `_cycle`,
`_binding_half_width`, the 29 tests it shares with the new file - from
`test_palm_clears_the_object_in_both_orientations` to `test_slip_is_measured_in_a_frame_that_rotates_with_the_object`
with the nested `tip_state`, `tip_clearance` and `rel_at` - and the two below with their nested
`const` and `prop`). `PAD_REACH` is the constant 0.012 and the objects' `close` is 0.054 (the ridged
jaw); `test_config_matches_this_file` does not yet check `open_pos`. Two tests exist only here:
- **`test_one_hand_can_hold_it_from_the_handover_to_the_floor`** - reads `FINGER_EFFORT_N`,
  `FRICTION_MU` and `RIDGE_W` from the node and `RIDGE_W`, `RIDGE_X` and the finger effort from
  `arm.xacro`, checks they agree and that the ridges straddle the equator (`RIDGE_X + 0.030` within
  11 mm of grip_dz + LG) on the plate, then requires `mu x 2 x effort x RIDGE_W` to be at least 1.5x the
  worst gravity torque over the single-handed phase. Its docstring is the record of the misdiagnosis
  (0.375 N·m horizontal, 0.092 at the 60 deg handover, zero at 73.6 deg, the 0.98x margin). Replaced
  in `reorient-new` by the pad-length version when the ridges went.
- **`test_the_arm_xacro_divergence_from_the_other_sections_is_deliberate`** - `reorient`'s
  `arm.xacro` declares `RIDGE_W` and `RIDGE_X` and drives 6 N, and, if sibling section folders are
  present, they share one `arm.xacro` without ridges. It turned manual md5 sweeps into a test, and was
  to be deleted when the jaw was confirmed and ported (SESSION2_HANDOVER round 5). Removed in
  `reorient-new`, whose gripper has no ridges.

#### `_b1.py` - the patch that ported wall localisation into section B (`reorient` only)

md5 c40858ca. A one-off script, not part of the installed package (it sits in
`src/reorient_behavior/`, beside `setup.py`). Run from there, it edits `reorient_behavior/task_node.py`
in memory: it adds the `LaserScan` and `wall_ref` imports, the localisation parameters (`wall_band`,
`wall_max_rms`, `heading_tol`, `pose_fix`, `heading_bias`, `scan`), the `/scan` subscription, the
methods `relocalise`, `base_frame_yaw` and `aim` ported from section A, and replaces the open-loop
`face(azimuth, tol=0.005)` with the iterative one; then it writes the file once at the end. This is
the 19 Sep change recorded in ERROR_CATALOGUE ("WALL LOCALISATION PORTED IN. B had none: no wall_ref,
no relocalise, no walls in its world, and face() servoed on raw odometry").
- **`sub(old, new, label, count=1)`** - replace `old` with `new` in the file text after asserting the
  anchor is present and occurs exactly `count` times, printing `ok` per edit. The assertion is the
  lesson of E22/E23: `str.replace` reports nothing when it matches nothing (SESSION2_HANDOVER: "ASSERT
  EVERY str.replace"). The same handover also records the risk of this script's shape - a script
  that writes once at the end and raises part-way lands none of its edits while earlier lines have
  already printed `ok`.

The versions it inserted have since moved on in the node (for example `face()` in `task_node.py`
now retries a failed confirmation where the ported one breaks, and `aim()` returns a flag).

#### Package files of `reorient_behavior`

`setup.py` installs the package, `package.xml` and `config/*.yaml` and declares the console scripts
`task_node` and `verify_node`; `setup.cfg` puts them in `lib/reorient_behavior`; `resource/` holds the
empty ament marker; `__init__.py` is empty. `package.xml` describes the section correctly ("analytic
6-DOF IK with a spherical wrist, collaborative two-hand flip choreography"). As in section A,
`objects.yaml` ships through `data_files`, so rebuild after editing it.

#### `launch/reorient.launch.py` - bringing up section B (identical in both folders)

- **`generate_launch_description()`** and its nested **`spawner(name)`** - the same bring-up as
  `pnp.launch.py` (documented in section A): Gazebo on `worlds/reorient.sdf`, `robot_state_publisher`,
  the spawn of `reorient_bimanual`, one bridge (with the objects `bottle` and `box`, the contact
  topics on `world/reorient/model/reorient_bimanual/...` names, and `/world/reorient/pose/info`), the
  strictly chained spawners, and `verify_node` and `task_node` 3 s after the gripper controller, with
  `objects.yaml`. Its docstring still reads "Bring up section A ... pnp.launch.py" and the `autostart`
  description says "pick-and-place".

#### `worlds/reorient.sdf` and `models/` (identical in both folders)

The same physics, systems, light and ground plane as `pick_place.sdf`. No shelf. A static `walls`
model is the LiDAR reference: `backwall` 0.02 x 0.90 x 0.90 m centred at x -0.46 and `sidewall`
0.56 x 0.02 x 0.90 m centred at (-0.18, -0.46) - the same L as section A, placed to match
`wall_ref.WALL_A_X`/`WALL_B_Y` "so the module is shared with pick-place unchanged". The comment gives
why section B needs it more than A: the flip turns the object about the axis perpendicular to its
own, so an axis error of d degrees leaves it tilted d degrees, which is why the tilt tolerance once
had to be 20 deg. (Their faces are at -0.45, the 10 mm error of STORY §10.) Two objects lie on
radius 0.30 m with roll 1.5708 at z 0.045: `bottle` at (0.300, 0.000), spawn yaw 2.8798 rad
(165 deg, axis 75 deg), and `box` at (0.172, -0.246), spawn yaw 2.4435 rad (140 deg, axis 50 deg).
The world is built to test the flip alone: with no shelf and no transfer a failure can only be in
the reorientation, and the two objects present 15 deg either side of tangential so the yaw
alignment runs in both directions. The header
comment (radius 0.26 m, LiDAR at 0.46 m, walls 0.60 m) is older than the file's contents.

The `models/` folder holds `bottle`, `box` and `can` with the same geometry, mass, friction and
PosePublisher as section A's (only the comment wording differs). `can` is not spawned, welded or
listed in `order`.

### What broke, and why the project moved on

Generation 2 produced the project's first results that worked: section A placed all three objects
in Gazebo (STORY §2) and `reorient-new` stood both objects upright on 23 Sep (STORY §5, §8). It was
replaced for two separate reasons, both recorded: a six-axis arm could not perform the fully
two-handed reorientation the project exists to show, and the sections' code had become copies that
drifted apart.

**Reach conflicts shaped every station.** Reach was the binding constraint from the start: at
0.160 m links the lift and the base clearance overlapped by 4 mm against a +/-10 mm aim correction,
so a legitimate correction decided at random whether a cycle worked (STORY §2; fixed by 0.180 m
links). In section B the conflict was between reach and arm-arm clearance: once the grasp offset was
added, every flip station reachable all the way to 90 deg left under 5 mm between the arms, and every
station with real clearance could not reach the last 30 deg (SESSION_HANDOVER fault 22; the
`FLIP_HANDOVER` comment). The flip envelope was one-sided - at the top of the flip the welded wrist
sat 95 mm along the object's axis, 0.340 m from the shoulder against what was then a 0.320 m limit,
for any axis past 90 deg - which is why every object is yaw-aligned to one canonical axis before
the flip (`yaw_waypoints` docstring). And the wrist pitch the upright pose needs, 132.7 deg, left only
7.3 deg against the 140 deg limit (DESIGN_7DOF.md §3).

**The handover at 70 deg was forced by the kinematics, not chosen.** At 90 deg the object stands
vertical, so its two ends - and the two hands gripping them - lie on one vertical line 170 mm apart;
both arms must reach the same (x, y) column, and with the shoulders bolted 240 mm apart they meet.
The colliding pair is the lower hand's palm plate against the upper arm's upper link (STORY §5):

```
flip angle   arm-arm clearance   hand separation (horiz / vert)
   0 deg        +122.8 mm           170.0 / 0.0
  70 deg         +41.8 mm            58.1 / 159.7
  90 deg         -11.4 mm             0.0 / 170.0
```

Every grasp separation from 30 to 100 mm collided. So at 6 DOF the last 20 deg had to be done by one
hand, and with the suction grasp that finally worked the second hand was not load-bearing during the
grasp: "the bimanual claim therefore rests on the LIFT and on the 0-70 deg rotation" (DESIGN.txt,
23 Sep (3)). Two proposals were tested and rejected (STORY §8): leader-follower or impedance control
cannot fix it, because the commanded waypoints themselves collide by 24.4 mm with zero tracking
error; and a shoulder-separation degree of freedom only reaches down to 290 mm objects even with the
best separation per length.

**The object survey showed that "use longer objects" was the wrong answer.** A longer object keeps the
hands further apart: 290 mm cleared by +10.6 mm, 310 mm by +26.3 mm (STORY §5). But 13 of 18 surveyed
household objects fall below 290 mm, including the 220 mm, 500 ml water bottle, "the single most
representative object in the set" (STORY §7). Widening the shoulders to +/-170-175 mm would make the
200-330 mm range fully two-handed while staying over the wheel footprint; below about 200 mm nothing
works at any sane separation. Four of the eighteen are also too wide for the 90 mm jaw. "The robot
should fit the objects, not the reverse."

**The hand collided with its own forearm.** The operator saw the finger emerge from the middle of the
grey forearm; `collision.py` had never checked an arm against itself (DESIGN.txt, 23 Sep (2) and (3)).
It was first misdiagnosed as the palm plate, and moving the plate cost 12.8 mm of arm-arm clearance
before it was reverted. Measuring it properly took four attempts, because the self-collision
calculation was rewritten inline four times with different conventions and three of them were wrong;
it became one `self_clearance()` and flat links were modelled as flat (`arm_capsules_fine`). The
result was one number instead of a bracket: over the full 6-DOF cycle, -19.6 mm for the bottle and
-19.7 mm for the box, with 23 and 21 of 94 arm-poses intersecting (STORY §8; DESIGN_7DOF.md §1). It
stayed a known open fault, pinned by `test_self_collision_is_measured_and_its_state_is_known`;
DESIGN_7DOF.md §6: "Resolving it is the *purpose* of this work."

**Why a seventh axis, and why at the shoulder.** For a given hand pose the elbow may lie anywhere on
a circle. Six DOF samples that circle at two points - the two elbow branches `ik.solve` tries - and
each fails somewhere: elbow-up collides arm-to-arm at 90 deg, elbow-down enters the base on the
descent, and switching between them is a 207 deg joint discontinuity. Seven DOF gives the whole
circle, continuously (STORY §8; DESIGN_7DOF.md §1). Measured with the fine model before any code
changed, with an elbow swivel and five constraints at once (arm-arm > 8 mm, floor, base, wrist pitch
<= 140 deg, self-collision): both objects, 47 waypoints, 0 blocked, a 50 deg window at the worst point.
The joint chosen was a roll about the upper arm between J2 and the elbow (the 3-1-3 arrangement of
Franka, iiwa, PR2 and Baxter): it does not move the elbow, it rotates the plane the forearm swings in,
and it sits at the shoulder, "the one place added mass loads nothing downstream" - which mattered
because the 6-DOF mass budget already showed the shoulder torque not closing (5.68 N·m needed against
3.53 N·m) (DESIGN_7DOF.md §2; MASS_BUDGET.md §5). Built on 24 Sep in `reorient-7dof`, which began as an
exact copy of `reorient-new`: a fully bimanual 90 deg flip with no handover, self-collision -19.6 ->
+2.0 mm, arm-arm at the coaxial pose +5.6 -> +38.7 mm, 37 waypoints instead of 47. A forearm slimmed
from 28 to 20 mm was needed as well, and a test removes each change in turn to prove both are
load-bearing (STORY §9).

**Faults of this generation that were found only later.** They are present in the code of these four
folders and were found during the 7-DOF work:
- `wall_ref.WALL_A_X` and `WALL_B_Y` are 0.46, the wall centres; the faces are at 0.45. Every pose fix
  was 10 mm off in x and y, aiming the bottle's grasp 7.1 mm across its closing axis against a
  +/-3 mm pad window. It survived because the harnesses' fake LiDAR scanned walls placed at the same
  constants, so localisation was only ever checked against itself (STORY §10).
- Every wait in the task nodes runs on the wall clock (`time.time()`) while the controllers run on
  simulation time; on a laptop simulating below real time each move was abandoned unfinished and the
  next began early. STORY §11 calls this "almost certainly the 'arms do not converge' fault (E26) that
  had stood undiagnosed for weeks and been blamed on controller lag". The `settle_tol` of 0.08 rad
  also let the fingers close while the hands were still arriving - 34 mm at the shoulder's lever
  (DESIGN_7DOF.md, 27 Sep).
- The suction cups of `reorient-new` were written inside a `<gazebo>` block and were never built
  (DESIGN_7DOF.md, 27 Sep round 2); `THIN_HALF` held half the wide axis for two links (24 Sep); and
  the section B harness captured a carried object's pose when only the left arm had been updated,
  which is why FLIP, STAND, DRIFT, YAW, LIFT and SLIP had to be excluded from it (27 Sep).

**Why the fixed-base sections were rebuilt as `reorient-7dof` and `pick-place-7dof` sharing code.**
Generation 2 was meant to be one robot with several behaviours, and the claim rested on files being
byte-identical - checked by manual md5 sweeps until a test was written for one exception
(SESSION2_HANDOVER rounds 4 and 5). The folders documented above show how that went: four versions of
`arm.xacro`, two of `collision.py` and `arm_commander.py`, four task nodes with the same method names,
and fixes carried from one section to the other by patch scripts such as `_b1.py` - with the
E22/E23 class of fault (an anchor that did not match, so a line was read but never set) turning up a
third time in section B. STORY §8 drew the lesson from the collision model: "Three of the four wrong
answers tonight were one calculation written four times. ... Derive once, put it where it belongs, and
call it from everywhere." STORY §12 records what forced it for the sections: the operator watched
`pick-place-7dof` close its fingers on the top of the blue box, holding nothing. That section "turned
out to be a copy of the reorient code from before any of this month's fixes, plus its own task node,
and both had drifted": it waited on the wall clock with a 2 s grace, nothing waited for the arms to
arrive before the fingers closed, and it never read which objects are flat, so the fingertip curled
into the box's face. The two sections therefore became one robot in code as well as in hardware:
the IK, the planner, the wall fit, the trajectory sender, the parked pose and every task primitive
now live in six files shared byte for byte (`ik.py`, `collision.py`, `arm_commander.py`, `wall_ref.py`,
`motion.py`, `node_base.py`), listed with their hashes in `SHARED_FILES.sha256`, which each suite
enforces; each section's `task_node.py` holds only its own cycle. "Everything reorient had learned ...
reached pick-place by construction rather than by porting." The lesson STORY §12 closes on applies to
this whole generation: "two copies of working code are one working copy and one that is quietly going
stale."

---

## Part 3 — Generation 2 — the 6-DOF sensing sections: perceive-new and navigate-new

Part 2 covered the 6-DOF sections that were told where the objects are. This part covers the two
6-DOF sections that had to find out for themselves:

- **`perceive-new`, section C.** The base is fixed and only turns in place. A downward workspace
  camera measures each object's pose, and the robot decides whether to place it as it is or flip it
  upright first.
- **`navigate-new`, section D.** The arms never move. The robot drives round a 4 x 4 m room and
  parks where a grasp would work, then docks at a shelf using a LiDAR board detector.

Each folder is its own colcon workspace with the usual three packages (`*_description`,
`*_gazebo`, `*_behavior`). Both run on the generation-2 robot described in Part 2: 6-DOF arms,
0.180 m links, LiDAR at 0.68 m. Neither section was ever confirmed working in Gazebo. Their
successors, `perceive-7dof` and `navigate-7dof` (Parts 4 to 8), exist because of what went wrong
here.

Both READMEs still give build paths `~/Desktop/project/perceive` and `~/Desktop/project/navigate`.
The folders have since been renamed with a `-new` suffix, so build from
`~/Desktop/project/perceive-new` and `~/Desktop/project/navigate-new`.

The offline suites were run on a copy of each package, so that no `__pycache__` was written into
the project. All pass: `test_perceive.py` 16/16, `test_approach.py` 6/6 and
`test_board_detect.py` 5/5. The suites passing did not stop either section failing, and the
sections below say why.

---

### `perceive-new` - section C: sense the pose, decide place or flip

**The README** (`perceive-new/README.md`) makes these points:

- **The contract is now filled by sensing.** The grasp-target contract is centre, axis angle, size
  and upright-or-lying. Sections A and B read it from YAML. Here perception publishes the same
  fields on `/targets`, and the config holds no object position. That is the payoff of freezing
  the contract in section A (PROJECT_STATUS §8).
- **The world mixes states.** The bottle starts upright and the can and box start lying. The
  robot has to classify each one itself.
- **An accuracy budget came before the detector.** Grasp tolerance is 16 mm. After a 6° angle
  allowance, perception must be good to about 9 mm and 6°, against about 1.4 mm/px of camera
  resolution. This was derived before the detector was written, "the trap this project fell into
  before". (The 16 mm figure is worked from the old bowl's dimensions; PROJECT_STATUS §4 says
  "bowl".)
- **The one hard constraint.** Both hands grip the object's two ends, so its axis must have a
  sideways component relative to the line from the robot. The angle between the axis and that
  radial line does not change when the base rotates. A radially aligned object therefore cannot be
  gripped two-handed from a fixed base at all. The task reports this case (`graspable_axis`, a
  ±35° window) and moves on. This is also section D's requirement: park so that the axis is
  roughly tangential.
- **What the first simulation run changed.** Perception reported all three objects UPRIGHT and
  measured lying objects at about half their length. The cause is recorded: the resting state was
  guessed from a pixel aspect ratio against a 1.35 threshold, and a 0.10 x 0.08 object seen from
  above has an aspect of 1.25. The wrong guess then picked the wrong projection plane, which
  corrupted the length, so the two errors reinforced each other.
- **The response to that run:**
  - the geometry moved into the ROS-free `vision.py` and gained a round-trip test;
  - an already-upright object is now gripped one-handed from the side;
  - objects sit at radius 0.28 m, which it calls the only radius where both motions reach;
  - the shelf pedestals are 0.10 m tall.

Parts of the README are out of date:

- The "Offline validation" paragraph says seven checks, but the later section and the file both
  have 16.
- "The robot" section says the links are 0.16 m (reach 0.32 m). `robot.urdf.xacro` and `ik.py`
  now use 0.180 m. Several comments in this folder still quote a "0.32 m" wrist-centre limit from
  the older links.
- It says `arm.xacro` is byte-identical in pick-place, reorient and perceive. It is identical to
  `reorient`'s, not to `pick-place-new`'s.

#### `perceive_behavior/vision.py` - camera geometry and the measurement, ROS-free

This file holds all the arithmetic that turns a colour blob into a grasp target. It has no ROS
dependency, so the test suite can drive it. It exists because the first run's measurement lived
inside the ROS node, where "it could only be exercised by running Gazebo and looking at the
numbers". It is used by `perception_node.py` and `test/test_perceive.py`.

Its conventions are Gazebo's camera frame: +x along the optical axis, +y left, +z up. Image `u`
therefore runs along −y and `v` along −z. The camera is the base frame pitched about +y, and a
positive pitch tips it down.

It fixed the aspect-ratio fault but kept a flat-footprint model of every object, and that is what
broke next (see the end of this part).

- **`CameraModel`** - a pinhole camera rigidly mounted on the base and pitched down about +y.
  - **`__init__(self, position, pitch, fx, fy, cu, cv)`** - stores the camera position in
    `base_link`, the pitch in radians and the intrinsics, as floats.
  - **`from_fov(cls, position, pitch, horizontal_fov, width, height)`** - builds a model from the
    SDF's `<horizontal_fov>` and image size, with `fx = width / (2 tan(fov/2))`, `fy = fx` and the
    principal point at the image centre. The docstring explains why `fy` is not recomputed from
    the height: Gazebo derives both focal lengths from the horizontal FOV, so doing that would
    model a different camera from the one simulated.
  - **`ray(self, u, v)`** - the base-frame direction of the ray through pixel (u, v). It forms
    `(1, −(u−cu)/fx, −(v−cv)/fy)` in the camera frame and rotates it by the pitch about +y.
  - **`to_plane(self, u, v, plane_z)`** - intersects that ray with the horizontal plane
    `z = plane_z` and returns base-frame (x, y). It returns `None` if the ray does not point down.
  - **`to_pixel(self, point)`** - projects a base-frame point to pixels using the transposed
    rotation. It is the inverse of `to_plane`, and exists so a test can drive the measurement
    forwards. It returns `None` for points at or behind the image plane.
  - **`metres_per_pixel(self, plane_z)`** - the scale at a plane. It projects the principal point
    and a point 10 px to its right onto the plane and divides their distance by 10. This is used
    for the resolution check and the error budget, and measures 1.30 mm/px at z = 0.045 m.
- **`rect_long_axis_pixels(w_px, h_px, angle_deg)`** - returns the direction (radians, image
  coordinates) and pixel length of a rotated rectangle's long side, plus its short side.
  `cv2.minAreaRect` reports the angle of the side it calls `width`. When `height` is longer, the
  long axis is a quarter turn from that, so π/2 is added. The docstring notes that getting this
  wrong "swaps length for width and makes a lying object look upright".
- **`measure(rect, length, width, camera, lying_cz, upright_cz)`** - turns a `minAreaRect` result
  into the contract. The result is a dict: `found`, `x`, `y`, `axis`, `upright`, `measured_len`,
  `fit_error`, `model_len`, `model_width`. This is the fix for the first run's fault.
  - It no longer guesses the state from the aspect ratio. It measures at **both** candidate
    planes: the object's centre height when lying (`lying_cz`) and when standing (`upright_cz`).
  - It scores each hypothesis against the dimension that hypothesis predicts from above. The
    lying reading should show the full `length`, and the upright reading only the `width`.
  - It keeps whichever has the smaller error.
  - The planes sit at the object's mid-height, not the floor, because the docstring puts the
    parallax from using the floor at "around 20 mm".
  - Nested **`at_plane(plane_z)`** projects the rectangle centre and the two ends of its long side
    onto one plane. From those it returns (centre, axis angle, length). The axis comes from two
    projected points rather than from the pixel angle, so perspective is handled.
- **`footprint_corners(centre_xy, cz, axis_angle, length, width, upright)`** - the four corners of
  what the camera is assumed to see from above. A lying object is a `length x width` rectangle
  along the axis. An upright one is a `width x width` square. The tests use it to synthesise an
  observation of a known pose.
- **`min_area_rect_from_points(points)`** - a pure-Python stand-in for `cv2.minAreaRect`, so the
  suite does not need OpenCV. It searches rectangle orientations from 0° to 89.5° in 0.5° steps
  (a rectangle repeats every 90°) and returns the smallest-area bounding rectangle as
  `(centre, (w, h), angle)`.

**Checked against the recorded fault.** `footprint_corners` models an upright object as a
`width x width` square, and `test_perceive.py` builds its inputs from that same model. This was
checked by projecting the true silhouette of a standing bottle (a 0.09 m x 0.24 m cylinder at
(0.28, 0)) through this module's own `CameraModel` and feeding its minimum-area rectangle to
`measure()`. The result reproduces what STORY §13 and the `perceive-7dof` README record:

- a pixel aspect of 1.66;
- classified **lying**;
- centre 59 mm off;
- axis 79° from tangential, so `graspable_axis` rejects it.

#### `perceive_behavior/perception_node.py` - the node that fills the grasp-target contract

`perception_node.py` segments each object by colour in the workspace camera image and publishes
its measured pose. It replaces the YAML object positions of sections A and B. The module
docstring explains the move to a downward camera. The old forward estimator back-projected a
blob's bottom pixel row onto the floor, and once the blob clipped the frame, that distance
saturated at the camera's near limit (FIX_LOG_ROUND2, Error A). Looking down, position comes from
a ray-plane intersection with no such degeneracy.

- **Subscribes:** `/workspace_cam` (`sensor_msgs/Image`) and `/workspace_cam_info` (`CameraInfo`).
- **Publishes:** `/targets` (`std_msgs/String`), a JSON object `{name: detection}` on every frame.
- **Parameters:** `cam_x`, `cam_z`, `cam_pitch`, `horizontal_fov`, `image_width`, `image_height`,
  `min_area`, `objects`, and per object `<name>.hsv_lo`, `<name>.hsv_hi`, `<name>.length` and
  `<name>.width`.

The functions:

- **`PerceptionNode`** - the node.
  - **`__init__(self)`** - reads the parameters through a nested helper **`p(name, default)`**,
    which returns the default when a parameter is missing or `None`. It then:
    - builds a `vision.CameraModel.from_fov` for the workspace camera (default pose
      (0.05, 0, 0.62), pitch 1.244 rad, 69° FOV, 640 x 480);
    - builds HSV bounds for each object that has both `hsv_lo` and `hsv_hi`;
    - fills `self.dims[name]` with **only `length` and `width`**;
    - creates a 7 x 7 elliptical kernel for the morphological close.

    `self.cam` is also set but never used.
  - **`on_info(self, msg)`** - replaces the intrinsics with those in `CameraInfo.k` once a valid
    message arrives (`k[0] > 1`).
  - **`on_image(self, msg)`** - processes one frame.
    - It accepts only `rgb8` and `bgr8`, warning at most every 10 s otherwise, and converts to HSV.
    - For each object it thresholds, then closes gaps with the 7 x 7 kernel over 2 iterations.
      The comment explains that shading can split a blob, and the largest fragment would then
      misreport the centre and the axis.
    - It takes the largest external contour and, if its area is at least `min_area`, calls
      `measure`.
    - It publishes one JSON message for all objects.
  - **`measure(self, name, contour)`** - calls
    `vision.measure(cv2.minAreaRect(contour), length, width, camera, d['lying_cz'], d['upright_cz'])`.

    **This is the crash recorded in STORY §13 and the `perceive-7dof` README.** `d` is
    `self.dims[name]`, which `__init__` filled with `length` and `width` only. `lying_cz` and
    `upright_cz` are present in `task.yaml` under `perception_node`, but the node never loads
    them. The first frame with an object in it therefore raises `KeyError: 'lying_cz'` inside the
    image callback. `main()` catches only `KeyboardInterrupt`, so the exception ends `rclpy.spin`
    and the node exits. `/targets` then falls silent, and the task node logs every object as
    `NOT SEEN`.

    The robot spawns facing the upright bottle, so the first frame already contains an object.
    The task node's own source calls a missing `dt_grasp` the "Fourth instance of E22's class": a
    value used but never set, invisible to an offline suite that never executes the node. This
    crash has the same shape.
- **`main(args=None)`** - init, spin, and on `KeyboardInterrupt` destroy the node and shut down.

#### `perceive_behavior/task_node.py` - turn, sense, decide, act

`task_node.py` combines sections A and B with perception in place of config. For each object in
`order`:

1. travel pose and face the object's rough bearing;
2. read a fresh measurement;
3. reject it if the axis is outside the graspable window;
4. then either take the upright path (left hand alone, from the side) or the lying path (both
   hands on the two ends, lift, a two-handed flip to 70°, the lower hand opens and withdraws);
5. carry in, turn to the slot, place, release, retreat.

The base only rotates. Heading comes from `/odom` alone: this folder has no `wall_ref.py` and its
world has no walls. The recorded odometry heading drift was about 29° per run (E13), and nothing
here corrects it.

- **Subscribes:** `/targets` (`String`), `/odom`, `/joint_states`, and `/grasp/<name>/state` for
  each object.
- **Publishes:** `/cmd_vel`, `/left_arm_controller/joint_trajectory`,
  `/right_arm_controller/joint_trajectory`, `/gripper_controller/commands`
  (`Float64MultiArray`), `/grasp/<name>/attach` and `/grasp/<name>/detach` (`Empty`), and
  `/verify/run`.
- **Parameters:** `pick_reach`, `place_reach`, `pedestal_top`, `open_pos`, `rotate_speed`,
  `settle_tol`, `dt_grasp`, `dt_load`, `order`, `autostart`, and per object `look_azimuth`,
  `place_azimuth`, `lying_cz`, `upright_cz`, `s` and `close`. See `task.yaml` below.

The functions:

- **`ALL_JOINTS`** - the 12 arm joints plus the 4 finger joints, from `arm_commander`.
- **`norm_ang(a)`** - wraps an angle into [−π, π].
- **`TaskNode`**
  - **`__init__(self)`** - reads the parameters through the nested **`p(name, default)`** and
    builds `self.obj[name]`. Azimuths are converted from degrees. It creates the publishers and
    subscriptions, and starts `_safe_run` on a daemon thread if `autostart` is true.
    - `self.dt_free` and `self.dt_grasp` are both read from `dt_grasp`. The comment on
      `dt_grasp` records that it "WAS NEVER ASSIGNED, though the grasp phases read it" (E22's
      class).
    - `pick_reach` is read but never used, because the pick point comes from perception.
  - **`_on_targets`, `_on_odom`, `_on_js`** - store the latest `/targets` JSON with a wall-clock
    stamp, the odometry (x, y, yaw from the quaternion), and the joint positions by name.
  - **`log(self, s)`** - info log.
  - **`sense(self, name, tries=20)`** - returns the object's detection only if `/targets` is
    fresher than 0.6 s and it reports `found`. It retries every 0.1 s, so 2 s in all, then returns
    `None`. The docstring's reason: "acting on a stale pose is how a robot grasps where an object
    used to be".
  - **`grippers_side(self, side, val, settle=0.8)`** - commands one hand's two fingers and holds
    the other hand at its current joint values. It is needed because after the flip the lower
    (right) hand lets go while the left still carries the object.
  - **`grippers(self, val, settle=1.0)`** - commands all four fingers to one value in a single
    message. This is not the 0.8 s ramp that E5 introduced in section A.
  - **`set_grasp(self, name, attach, tries=6)`** - publishes attach or detach up to 6 times,
    waiting 0.6 s each time for `/grasp/<name>/state` to confirm. It logs a warning and returns
    `False` if the change is never confirmed.
  - **`send_pair(self, tl, tr, extra_wait=5.0)`** - publishes both arm trajectories and waits
    until every joint is within `settle_tol` of its final value. The deadline is the longer
    trajectory's duration plus 5 s. Otherwise it logs the three worst joints ("arms did not
    converge", the symptom E26 records) and returns `False`.
  - **`move(self, pairs, dt)`** - IK-solves a list of waypoint pairs with
    `arm_commander.pair_trajs` (t0 = 1.5 s) and sends them through `send_pair`.
  - **`travel_pose(self)`** - sends both arms to `choreography.TRAVEL_LEFT/RIGHT` over 2 s.
  - **`face(self, azimuth, tol=0.005)`** - turns on the spot to an odometry heading.
    - It is a proportional turn, 1.5 x error, capped at `rotate_speed`.
    - It uses a graded minimum speed: 0.10 rad/s beyond 0.05 rad of error and 0.035 rad/s inside
      it. The comment explains that a flat 0.10 rad/s cannot settle inside 0.005 rad; it hunts.
    - It stops, then pauses 0.4 s.
  - **`cycle(self, name)`** - one sense-decide-act cycle, logged as steps 1/7 to 7/7. It returns
    `'ok'`, `'not_seen'`, `'bad_axis'` or `'no_grasp'`.
    - It gates on `choreography.graspable_axis`. A rejected object is logged with the invariance
      explanation and skipped.
    - **Upright path:** `approach_upright`.
    - **Lying path:** `approach_lying`.
    - It closes the fingers to `close` and **then** welds. The in-line comment says welding first
      "left an 8 mm air gap" (E3). The module docstring still says the weld comes first; the code
      and E3 say otherwise.
    - After the lying path's flip it runs `grippers_side('right', open)`, `clear_lower_hand`,
      `stow_lower_hand`, and then carries from `held_z = FLIP_Z`.
    - Both paths then share `carry_waypoints`, `face(place_azimuth)`, `place_waypoints` at
      `(place_reach, 0)`, detach, open and `retreat_waypoints`.

    **The node never calls `finish_flip_waypoints`.** The two-handed flip stops at the 70°
    handover, but the carry begins at the 90° hold. So the left hand's first carry trajectory
    starts with a 20° orientation change, plus a 4-5 mm move (computed from `choreography`). The
    rotation meant to finish the flip is never commanded as a planned leg. The offline suite does
    not see this, because it checks `full_cycle`, which does include the finish.
  - **`_safe_run(self)`** - runs `run()`. On any exception it logs "task aborted" and stops the
    base.
  - **`run(self)`** - the top level.
    1. It waits for odometry and all 16 joints, then 2 s.
    2. It detaches every object, opens the grippers and goes to the travel pose.
    3. It runs `cycle` for each object, recording `ik_error` or `error` on exceptions and always
       stopping the base.
    4. It logs `TASK COMPLETE`, and publishes `/verify/run` after 2 s.
- **`main(args=None)`** - standard spin and shutdown.

All waits in this node use the wall clock (`time.time()` and `time.sleep()`). The 7-DOF
generation later moved every wait onto simulation time (STORY §12).

#### `perceive_behavior/choreography.py` - the waypoints for both paths

`choreography.py` generates every hand pose of the cycle as (position, rotation) pairs for the
left and right hands. It is pure Python on top of `ik.py`, so the whole plan can be checked
offline. Its docstring states the design:

- a lying object is held by its two ends;
- an upright one cannot be, because its bottom end is on the floor. The left hand alone grips it
  sideways, just below its top;
- that is exactly where the left hand ends up after a flip, so both paths converge on one hold,
  "the left hand holds the object at centre + s along its (now vertical) axis", and carry, place
  and retreat are written once.

The pedestals are 0.10 m, not section A's 0.17 m. Placing upright means reaching the pedestal
height plus almost the whole object, and at 0.17 m the wrist centre would sit 0.376 m from the
shoulder.

Key constants:

- **`HOVER_DZ = 0.10`** - how far above the grasp both hands hover before descending.
- **`FLIP_REACH = 0.28`** - "the only radius where BOTH the flip and the sideways upright grasp
  are reachable". It is defined but not referenced; the cycle works at the measured pick point.
- **`FLIP_Z = 0.30`** - the object's centre height during the flip.
- **`CARRY_REACH = 0.20`, `CARRY_Z = 0.26`** - the carry pose, pulled in so that the object
  hanging below the hand clears the pedestals while the base turns.
- **`PLACE_REACH = 0.28`, `PEDESTAL_TOP = 0.10`, `PLACE_CLEAR_DZ = 0.07`** - the slot radius,
  the pedestal height, and the lift after release.
- **`CLEAR_OUT = 0.15`** - how far the lower hand withdraws along the object's axis.
- **`SAMPLES_PER_LEG = 4`, `FLIP_SAMPLES = 13`** - waypoints per leg and per flip.
- **`FLIP_DIR = −1`** - flips so that the welded (left) hand goes up (from section B).
- **`FLIP_HANDOVER = 70°`** - the recorded fault behind it: the suite reported "arm_arm
  clearance −0.0053 m at waypoint 21" because the flip turned the full 90° with both hands on.
  Upright puts both grasp points on one vertical line, so the wrists are driven together.
  - Section B's cure was ported: both hands turn to 70°, the lower hand withdraws, and the upper
    hand finishes alone.
  - 70° is also close to 73.6°, where gravity's lever arm about a single grip passes through zero.
- **`GRIP_DZ = 0.025`** - the grasp offset from the object's axis, expressed in the object's
  frame so that it rotates through the flip (E6). Before this, section C still grasped at the
  centre. That drove the palm into the object and put the longer fingertips underground.
- **`MAX_AXIS_DEV = 35°`** - the graspable window.
- **`TRAVEL_LEFT/RIGHT`** - the resting pose. It replaces a pose whose palm plates were 45.7 mm
  inside each other (E8). The hands are at (0.15, ±0.07, 0.37), with +92.8 mm clearance standing
  still and +46.0 mm through the move to the first grasp.
- **`_LATERAL`, `_N_LATERAL`, `HELD_R`** - `HELD_R` is the canonical "holding an upright object"
  hand orientation. It is the tool-down orientation for a lateral axis, rotated by
  `FLIP_DIR x 90°` about the lateral normal. After a flip the approach axis is horizontal, and an
  earlier version wrongly assumed both paths held the object hand-down.
- **`RIGHT_STANDBY_XYZ = (0.12, −0.14, 0.30)`, `RIGHT_STANDBY`** - where the right arm waits
  while the left works alone. It was chosen by sweeping: the travel pose left the right hand 32 mm
  off the centreline, which the carrying left arm passed through at −41 mm, while this pose keeps
  +92 mm. Its orientation is `HELD_R`, because changing both position and orientation in one leg
  from the flip needed 154° of wrist pitch against a 140° limit.

Functions:

- **`graspable_axis(cx, cy, axis_angle, max_dev=MAX_AXIS_DEV)`** - returns `(ok, deviation)`,
  where the deviation is `remainder(axis − (radial + 90°), 180°)` and `radial = atan2(cy, cx)`.
  The task's gate.
- **`_rot_about(axis, theta)`** - the Rodrigues rotation matrix about a unit axis.
- **`left_sign(axis_angle)`** - decides once, at θ = 0, which end the left arm grips
  (`+1` if `sin(axis) >= 0`). This pins the assignment. Section B's arms swapped targets when it
  was re-sorted by y at every waypoint (E19).
- **`_ends(centre, axis_angle, s, theta=0.0, sign_left=None)`** - both hand poses for an object
  at `centre`, rotated by `theta` about the horizontal normal to its axis. Each hand sits at
  `±s` along the axis plus `GRIP_DZ` along the object's local "up", with the tool-down rotation
  about the axis rotated by the same amount. The pair is returned (left, right) in the fixed
  `left_sign` order.
- **`_leg(start, end, n=SAMPLES_PER_LEG)`** - linearly interpolates both hands' positions over
  `n` steps, excluding the start, using the end orientations.
- **`_left_only(left_start, left_end, n=SAMPLES_PER_LEG, right=None)`** - the same for the left
  hand, with the right held at `right` (default `RIGHT_STANDBY`).
- **`_upright_hand(centre_xy, cz, s)`** - the left hand at `(cx, cy, cz + s)` with `HELD_R`: the
  shared hold on an upright object.
- **`parked_right(centre_xy, axis_angle, s, flip_z=FLIP_Z, out=CLEAR_OUT)`** - where the
  withdrawn lower hand waits: the right hand's pose at the full 90° flip, drawn back `out` along
  the axis. It is the single definition used by `clear_lower_hand` and `stow_lower_hand`.
- **`approach_lying(centre_xy, cz, axis_angle, s, hover_dz=HOVER_DZ)`** - both hands hover
  `hover_dz` above the ends, then descend in 4 steps.
- **`lift_lying(centre_xy, cz, axis_angle, s, flip_z=FLIP_Z)`** - lifts the still-horizontal
  object from the grasp height to `flip_z`.
- **`flip_waypoints(centre_xy, axis_angle, s, flip_z=FLIP_Z, n=FLIP_SAMPLES, upto=None)`** - the
  two-handed rotation about the object's centre, in 13 steps to `FLIP_HANDOVER`, not to 90°.
- **`finish_flip_waypoints(centre_xy, axis_angle, s, flip_z=FLIP_Z, n=FLIP_SAMPLES, frm=None)`** -
  the left hand alone turns from the handover to 90° while the right is held at
  `RIGHT_STANDBY`, so that the validators still see a pair.
- **`stow_lower_hand(centre_xy, axis_angle, s, flip_z=FLIP_Z, out=CLEAR_OUT)`** - moves the
  right hand from `parked_right` to `RIGHT_STANDBY` while the left holds at the handover pose.
  Without it, the right hand "teleports ... a 0.19 m jump" between phases.
- **`clear_lower_hand(centre_xy, axis_angle, s, flip_z=FLIP_Z, out=CLEAR_OUT)`** - withdraws the
  right hand from its handover grasp to `parked_right` in 4 steps, left holding still.
- **`approach_upright(centre_xy, cz, s, standoff=0.05)`** - the left hand comes in sideways along
  +y from 0.05 m short of the grasp, near the top of an upright object, with the right at standby.
  It does not come from above, because `HELD_R` approaches horizontally and coming down the
  object's own axis would push the palm through its top. The standoff is only 0.05 m because at
  0.08 m the wrist centre passes the reach limit.
- **`carry_waypoints(from_xy, from_cz, s, carry_reach=CARRY_REACH, carry_z=CARRY_Z)`** - brings
  the held object in to (0.20, 0) at hand height `CARRY_Z` before the base turns.
- **`place_waypoints(place_xy, upright_cz, s, pedestal_top=PEDESTAL_TOP, carry_reach=CARRY_REACH, carry_z=CARRY_Z)`** -
  moves out from the carry pose to 0.04 m above the resting height, then lowers the object onto
  the pedestal (`pedestal_top + upright_cz`).
- **`retreat_waypoints(place_xy, upright_cz, s, pedestal_top=PEDESTAL_TOP, clear_dz=PLACE_CLEAR_DZ)`** -
  lifts the opened hand 0.07 m straight up.
- **`full_cycle(pick_xy, cz, upright_cz, place_xy, axis_angle, s, needs_flip)`** - every waypoint
  of one cycle, for offline validation.
  - Flip path: approach, lift, flip, clear, stow, finish.
  - Upright path: `approach_upright`.
  - Both then carry, place and retreat.
- **`is_continuous(pairs, max_step=0.09)`** - `False` if either hand moves more than 0.09 m
  between consecutive waypoints, since "a jump is a velocity step, i.e. a jerk". Nothing calls it;
  the suite computes the step itself.

#### `perceive_behavior/verify_node.py` - on the shelf AND upright

`verify_node.py` is the success criterion for section C, which is A's and B's criteria at once.
It reads each object's pose from the bridged Gazebo pose stream and reports PASS or FAIL. It runs
when `/verify/run` arrives and again on Ctrl-C.

- **Subscribes:** `/model_poses` (`tf2_msgs/TFMessage`) and `/verify/run`.
- **Parameters:** `place_reach`, `pedestal_top`, `tol_xy`, `tol_z`, `tilt_tol_deg`, `objects`,
  and per object `place_azimuth` and `upright_cz`.

E25 records that `/model_poses` "was never published by anything, because the launch remapped the
bridge output and ros_gz_bridge names its ROS side after the Gazebo topic". The later fix was a
per-object `PosePublisher`, which this folder's models do not have. So this node has nothing to
score. That is the "object models published no ground truth" gap the `perceive-7dof` README lists.

- **`long_axis(x, y, z, w)`** - the world direction of the object's long axis. It is the third
  column of the rotation matrix, since every model is authored with its long axis along local Z.
- **`_matches(frame, name)`** - accepts `name`, `name/…` or `name::…`. Gazebo scopes entity
  names, and matching only the bare name would drop all of them and read as a broken bridge.
- **`VerifyNode`**
  - **`__init__(self)`** - reads the parameters with the nested **`p(name, default)`**. It
    computes each object's expected centre as `(reach cos az, reach sin az, pedestal_top + upright_cz)`,
    since the robot never translates, and subscribes.
  - **`_on_poses(self, msg)`** - records every child frame seen, and stores the translation and
    rotation of those matching an object.
  - **`report(self)`** - for each object it computes the tilt `acos(|axis_z|)`, the horizontal
    miss `dxy` and the vertical miss `dz`.
    - `placed` means `dxy <= tol_xy` and `dz <= tol_z`.
    - `upright` means tilt <= `tilt_tol`.
    - PASS needs both. It prints one line per object with notes, then
      `RESULT: n/3 objects on the shelf and standing`, or `NO POSE RECEIVED`.
- **`main(args=None)`** - spin; on `KeyboardInterrupt` it reports before shutting down.

#### `test/test_perceive.py` - 16 offline checks, no ROS, no Gazebo

The module docstring records what the first run exposed. Perception lived in the node, where
nothing could test it, and the gripper was modelled as a point. It also explains the silent
aspect-ratio fault.

The fixtures:

- `OBJECTS` restates bottle 0.240, can 0.200 and box 0.220 m long, all 0.090 m wide, with their
  `lying_cz`, `upright_cz`, `s` and `close`.
- `CAMERA` is `CameraModel.from_fov((0.05, 0, 0.62), 1.244, 1.204, 640, 480)`.
- `PICK = 0.28`, `LATERAL = π/2`, `MIN_CLEARANCE = 0.004`.

Run as a script, it runs every `test_*` alphabetically, prints PASS/FAIL, and prints the camera
scale and each path's worst body clearance. It currently prints 1.30 mm/px and +13.7 mm arm-arm on
every path; the README records +11.6 mm.

Every perception test below gets its input from `footprint_corners`, the same flat model that
`measure()` assumes. STORY §13's lesson is aimed at exactly this: "a test that generates its input
from the model it is testing can only ever agree with it".

- **`test_camera_projection_inverts`** - `to_pixel` then `to_plane` returns the point to 1e-9 on
  a 3 x 3 x 2 grid (x 0.20-0.36, y ±0.15, z 0.045 and 0.120). If they were not inverses, every
  measurement would be wrong.
- **`test_measurement_recovers_a_known_pose`** - the round trip the first version could not do.
  Over 3 objects x 2 states x 3 axes x 3 centres, a synthetic footprint is projected, fitted with
  `min_area_rect_from_points` and measured. The state must match, the position must be within
  10 mm, and a lying object's axis within 6°. It guards the first run's UPRIGHT and half-length
  fault.
- **`test_squat_objects_are_not_misread_as_upright`** - the shortest object, the lying can, at 4
  axis angles must read as lying. This is the exact case the 1.35 aspect threshold got wrong.
- **`test_perception_accuracy_meets_the_grasp_budget`** - the worst position error over 3 objects
  x 3 axes at (0.28, 0.02) must be under 9 mm. That sits inside the roughly 14 mm of finger slack
  it feeds.
- **`test_camera_resolution_is_enough`** - scale below 3 mm/px at z = 0.045 m.
- **`test_axis_gate_accepts_tangential_and_rejects_radial`** - at three azimuths a tangential
  axis passes and a radial one fails, with |deviation| > 80°.
- **`test_rotating_the_base_cannot_fix_a_bad_axis`** - rotating an object's position and axis
  together about the base leaves the deviation unchanged to 1e-9. This asserts the invariance
  claim that defines section D.
- **`test_collision_model_agrees_with_the_ik`** - over 200 random joint vectors for each arm,
  `collision.link_frames` palm plus `LG` along the approach equals `ik.fk` to 1e-9.
- **`_cycle(o, needs_flip)`** - helper: `full_cycle` at (0.28, 0) with a lateral axis, placing at
  (`PLACE_REACH`, 0).
- **`test_both_paths_are_reachable`** - IK solves every waypoint of both paths for all three
  objects. `ik.solve` raises if not.
- **`test_no_body_collides_in_either_path`** - `collision.check_waypoints` with the fingers at
  `close` reports a worst clearance above 4 mm. This guards against the point-gripper model that
  let an earlier suite pass on a broken section.
- **`test_both_paths_are_continuous`** - no hand moves 0.09 m or more between waypoints (E7).
- **`test_the_two_paths_converge_on_the_same_hold`** - the left-hand orientation at the end of
  `finish_flip_waypoints` equals the orientation at the end of `approach_upright`, to 1e-9.
  Otherwise the shared carry would start with a 90° jump. Its comment notes that the flip path
  ends at the finish, not at `clear_lower_hand`. The task node skips the finish, and this test,
  working on `choreography` only, cannot see that.
- **`test_fingertips_stay_above_the_floor`** - the fingertip height at the grasp,
  `lying_cz + GRIP_DZ − (FINGERTIP_X − LG)`, is above 15 mm for every object (E2).
- **`test_fingers_actually_reach_the_object`** - the pad face `close − 0.012` (6 mm plate plus
  the 6 mm ridge) lies 4-10 mm inside the object's half-width. That is enough to self-centre, but
  not a gouge (E21, E3).
- **`test_placed_objects_do_not_overlap`** - reads the slot azimuths out of `task.yaml` and
  requires every pair of upright objects at 0.28 m to be at least the sum of their half-widths
  plus 20 mm apart (E9).
- **`test_config_matches_this_file`** - `pick_reach`, `pedestal_top`, and each object's
  `lying_cz`, `upright_cz`, `s` and `close` in the **task_node** block of `task.yaml` equal the
  test's values. Nothing checks which keys `perception_node` actually loads, and no test executes
  either node. That is how the `KeyError` passed a green suite. The `perceive-7dof` README records
  that a test for it was added there.

#### `ik.py`, `collision.py`, `arm_commander.py` - shared copies

These three files are checked by md5, not assumed.

- **`perceive_behavior/ik.py`** - byte-identical to `reorient/src/reorient_behavior/reorient_behavior/ik.py`
  (md5 `b51c4f44…`), and to the copies in `pick-place-new`, `faster-pick-place`, `reorient-new`
  and `navigate-new`. It is documented with `reorient` in Part 2. Defs: `IKError`, `mat_mul`,
  `mat_vec`, `transpose`, `rot_x`, `rot_y`, `rot_z`, `cross`, `frame`, `_unit`,
  `tool_down_fingers_along`, `shoulder`, `solve`, `fk`, `reachable`.
- **`perceive_behavior/collision.py`** - byte-identical to `reorient`'s (md5 `1bc9b31b…`, also
  `pick-place-new` and `faster-pick-place`), documented in Part 2. Defs: `_half_diag`, `_add`,
  `_sub`, `_scale`, `_dot`, `_norm`, `_apply`, `_compose`, `segment_distance`, `link_frames`,
  `arm_capsules`, `object_capsule`, `arm_arm_clearance`, `floor_clearance`, `base_clearance`,
  `mast_clearance`, `check_pose`, `check_waypoints`.
- **`perceive_behavior/arm_commander.py`** - byte-identical to `reorient`'s (md5 `dfec6aad…`,
  also `pick-place-new` and `faster-pick-place`), documented in Part 2. It emits velocities so
  that the controller splines (E7). Defs: `_duration`, `_velocities`, `joint_traj`, `pair_trajs`,
  `solve_pairs`, `final_positions`, `total_time`, `hold`.

The `kobuki_bimanual_behavior` copies in `~/Desktop/DEV` (Part 1) are the 4-DOF versions and
differ from all three.

#### `config/task.yaml` - every parameter

One file is loaded by all three nodes. Its header records why the pick radius is 0.28 m (the flip
runs out of wrist pitch below 0.27 m, and the sideways grasp overreaches above 0.28 m), why the
pedestals are 0.10 m tall, and why 30° slots are enough for upright objects.

`perception_node`:

- **`cam_x: 0.05`, `cam_z: 0.62`, `cam_pitch: 1.244`** - the workspace camera pose in `base_link`
  (1.244 rad is 71.3° down). It must match `workspace_cam_joint` in `mast_sensors.xacro`.
- **`horizontal_fov: 1.204`, `image_width: 640`, `image_height: 480`** - the intrinsics used
  until `/workspace_cam_info` arrives.
- **`min_area: 250`** - the smallest blob, in pixels, that is measured. The code default is 200.
- **`objects: [bottle, can, box]`** - which colours to look for.
- **per object `hsv_lo` / `hsv_hi`** - OpenCV HSV bounds (H 0-179):
  - bottle orange, H 5-22, S ≥ 150, V ≥ 40;
  - can blue, H 100-135, S ≥ 110, V ≥ 35;
  - box green, H 40-80, S ≥ 90, V ≥ 35.
- **per object `length`, `width`** - model dimensions: 0.240/0.090, 0.200/0.090 and
  0.220/0.090 m.
- **per object `lying_cz`, `upright_cz`** - the centre height lying (0.045 m) and standing
  (0.120, 0.100 and 0.110 m, half the length). They are present here, but `perception_node`
  never reads them: the `KeyError`.

`task_node`:

- **`pick_reach: 0.28`** - read, unused.
- **`place_reach: 0.28`** - slot radius. Placement is at `(place_reach, 0)` after turning to the
  slot azimuth.
- **`pedestal_top: 0.1`** - pedestal height.
- **`open_pos: 0.065`** - the open finger position, the full `finger_travel`.
- **`rotate_speed: 0.45`** - maximum turn rate in `face()`, rad/s.
- **`settle_tol: 0.08`** - joint convergence tolerance in `send_pair`, rad.
- **`dt_grasp: 2.0`, `dt_load: 2.5`** - seconds per waypoint for unloaded and loaded moves.
- **`max_axis_dev_deg: 35.0`** - not read. The gate uses `choreography.MAX_AXIS_DEV`.
- **`order`** - the objects are processed in this order.
- **per object `look_azimuth`** - the heading to face before sensing: 0°, 55° and −55°. This is
  only a rough bearing; the pose itself is sensed.
- **per object `place_azimuth`** - the slot heading: 150°, 180° and 210°.
- **per object `lying_cz`, `upright_cz`** - as above. Used for the grasp heights and the placing
  height.
- **per object `s`** - the grip offset along the axis: 0.086, 0.072 and 0.079 m, which is
  0.36 x length. Section B's grip was also 0.36 x length (SESSION_HANDOVER).
- **per object `close: 0.051`** - the finger command. The block comment explains why the command
  is past contact: the fingers stall on the object at the effort limit, both are commanded to the
  same position, and so the object self-centres. The comment gives the value as 0.045 and says
  "8 N". Since then the 6 mm ridge was ported (every close rose by 0.006, per `test_perceive.py`),
  and `arm.xacro` sets the effort to 6 N. The face therefore still sits 6 mm inside the surface.

`verify_node`:

- **`objects`**.
- **`place_reach`**, **`pedestal_top`**.
- **`tol_xy: 0.08`** - the code default is 0.07. E24 records that in section A a circular
  0.07 m tolerance graded an 83 mm miss as PASS, and calls it "both too loose and the wrong
  SHAPE". This one is looser still.
- **`tol_z: 0.05`**.
- **`tilt_tol_deg: 25.0`**.
- **per object `place_azimuth`, `upright_cz`**.

#### `perceive_gazebo/launch/perceive.launch.py` - bring-up

The docstring is copied from section A ("pnp.launch.py"). The launch file starts, in order:

1. `autostart` launch argument (default `true`);
2. `GZ_SIM_RESOURCE_PATH` += the package's `models`;
3. `gz_sim` with `-r -v3 worlds/perceive.sdf`;
4. `robot_state_publisher` on the expanded `robot.urdf.xacro`;
5. `ros_gz_sim create` of `perceive_bimanual` at (0, 0, 0.005);
6. the `parameter_bridge`.

The bridge carries:

- `/clock`, `/scan`, `/camera`, `/camera_info`, `/workspace_cam`, `/workspace_cam_info` and
  `/odom` (Gazebo to ROS);
- `/cmd_vel` (ROS to Gazebo);
- `/tf_gz`, remapped to `/tf`;
- `/world/perceive/pose/info`, remapped to `/model_poses`;
- per object, `/grasp/<obj>/attach` and `/grasp/<obj>/detach` (ROS to Gazebo) and
  `/grasp/<obj>/state` (Gazebo to ROS).

The comment chooses `pose/info` over `dynamic_pose/info`, because the latter "only carries
entities Gazebo considers to be MOVING", so resting objects never appear. The remapping itself is
what E25 found never produces a `/model_poses` topic.

Then a chain of `OnProcessExit` handlers runs:

1. after the spawn exits: `joint_state_broadcaster`;
2. then `left_arm_controller`;
3. then `right_arm_controller`;
4. then `gripper_controller`;
5. then, after 3 s: `perception_node`, `verify_node` and `task_node`, all with `task.yaml` and
   `use_sim_time`.

The docstring gives the reason for the strict order: spawners run in parallel "contend for the
controller_manager lock, and the task can then start while an arm controller is still inactive -
which silently leaves one arm out of the grasp".

- **`generate_launch_description()`** - builds everything above and returns the
  `LaunchDescription`: argument, path, Gazebo, `robot_state_publisher`, spawn and bridge, then
  the handler chain.
  - Nested **`spawner(name)`** - a `controller_manager spawner` node for one controller.

#### `perceive_gazebo/worlds/perceive.sdf` and the models

The world contains:

- **Physics:** 1 ms steps at real-time factor 1.
- **Systems:** Physics, UserCommands, SceneBroadcaster, Imu, ForceTorque, Contact, and Sensors
  with ogre2.
- **Light:** a directional sun.
- **Ground:** a 10 x 10 m plane, µ 1.0.
- **Robot:** spawned at the origin facing +x. It only rotates.
- **Shelf:** `model://shelf` at the origin, which puts it behind the robot. See below.
- **Objects:**
  - bottle **upright** at (0.280, 0, 0.120);
  - can **lying** at (0.161, 0.229, 0.045), yaw 4.1015 rad;
  - box **lying** at (0.161, −0.229, 0.045), yaw 2.1817 rad.

**There are no walls**, so the LiDAR has nothing to fit. The `perceive-7dof` README records this
as a gap ("localisation had nothing to fit") and switched to reorient's world.

The world is built to test that the robot works out what to do from what it sees: one object to
place as it is, and two to flip. Several of the header comment's numbers disagree with the poses
beneath it:

- It says radius 0.26 m. The objects are at 0.280 m.
- It says the can and box lie 18° and 22° off tangential. Computing their axes from the poses
  gives 145.0° and 35.0°, at azimuths ±54.9°, which is within 0.1° of tangential for both. The
  README repeats the 18°/22° figures.
- It says the slots are at 160/180/200°. The shelf and the config use 150/180/210°.

Models in `perceive_gazebo/models/`:

- **`bottle`** - an orange cylinder, r 0.045 m, 0.24 m long, 0.45 kg.
- **`can`** - a blue cylinder, r 0.045 m, 0.20 m long, 0.35 kg. It "replaces the old bowl: a bowl
  is too short and too shallow to grip by its two ends".
- **`box`** - a green 0.09 x 0.09 x 0.22 m box, 0.5 kg.

All three have µ 1.5 and soft contacts (kp 1e6, kd 100). Their comments give the reason for the
0.045 m lying centre: the fingers reach 0.015 m past the grasp point, so a centre below about
0.037 m drives the fingertips into the floor, as the earlier 0.030 m objects did (E2). None of
them carries a `PosePublisher`.

- **`shelf`** (`models/shelf/model.sdf`) - three static pedestal boxes, 0.16 x 0.12 x 0.10 m, at
  radius 0.28 m and azimuths 150/180/210°, with their tops at 0.10 m. There is also a
  0.02 x 0.50 x 0.60 m board at x = −0.42, which no node in this folder uses.
- **`shelf/shelf/`** - a nested older copy of section A's shelf: three 0.17 m pedestals at
  130/180/230° with a back board each. The world does not load it (`model://shelf` resolves to
  `models/shelf/model.sdf`). Both `model.config` descriptions ("slab top at 0.17 m, 0.45 m wide")
  are inherited text.

#### `perceive_description` - how the robot differs from `reorient`'s

The folder's robot description compares with the other folders as follows (checked by md5 and
diff):

- **`arm.xacro`** - byte-identical to `reorient`'s: 6 DOF, the trapezoidal-ridge jaw, 6 N finger
  effort. Documented in Part 2.
- **`base.xacro`** - byte-identical in every generation-2 and generation-3 folder. Documented in
  Part 2.
- **`robot.urdf.xacro`** - `reorient`'s, with only the robot name (`perceive_bimanual`) and the
  package paths changed. The header comment still reads "SECTION A ... 5 DOF per arm". The file
  sets `L1 = L2 = 0.180` and `lidar_z = 0.68`, and records why the LiDAR moved up from 0.46 m
  (it saw the robot's own wrists).
- **`mast_sensors.xacro`** - `reorient`'s, plus the **workspace camera**. This version was later
  carried unchanged into `perceive-7dof` and `navigate-7dof`. The camera:
  - is `workspace_cam_link` on a fixed joint at (0.05, 0, 0.62), rpy (0, 1.244, 0);
  - is a camera sensor on topic `workspace_cam` with info `workspace_cam_info`: 15 Hz, 69° FOV,
    640 x 480, clip 0.05-5 m;
  - has a cosmetic `cam_boom_link`.

  The comment gives the reason for the camera. The mast camera at 0.42 m cannot see inside about
  0.30 m, because of its field of view and the deck blocking the sight line. From here the sight
  line clears the deck edge by 10 cm and the ground footprint spans x 0.05-0.69.
- **`gazebo_plugins.xacro`** - `reorient`'s, plus a third `DetachableJoint` for `can`, with
  `suppress_initial_attach` (E1). It still has the fixed-base DiffDrive block
  (`max_angular_acceleration 1.5`, no linear limit).
- **`ros2_control.xacro`** - byte-identical to `pick-place-new`'s. The arms initialise at
  `TRAVEL_LEFT/RIGHT`, so the first command is a no-op; `reorient`'s copy records the startup
  "windmill" that this prevents. The position gain is 1.9. It is `reorient`'s file without those
  long comments.
- **`config/controllers.yaml`** - identical in `reorient`, `pick-place-new`,
  `faster-pick-place`, `perceive-new` and `navigate-new`:
  - two `JointTrajectoryController`s with `allow_nonzero_velocity_at_trajectory_end` and
    `goal_time 0`;
  - a `JointGroupPositionController` for the four fingers;
  - 200 Hz.

---

### `navigate-new` - section D: drive and park where a grasp would work; the arms never move

**The README** (`navigate-new/README.md`) states the scope. The objects are out of reach in a
4 x 4 m room, at angles nothing tells the robot. For each object the robot:

1. sweeps the mast camera to find it;
2. drives coarsely on odometry to a staging point;
3. measures it precisely with the workspace camera;
4. if the pose is not yet graspable, repositions along the approach arc and measures again;
5. reports that it has parked.

After every object it docks at the shelf using the LiDAR. **The arms never leave the travel
pose**, so a failure can only be mobility, and a test cycle takes seconds.

- **The goal is inherited from section C** (standoff 0.24-0.28 m, lateral ≤ 40 mm, axis ≤ 35°
  from tangential). Its offline test proves that reaching the computed pose makes the object
  graspable.
  - That window predates section C's revision, which narrowed the usable pick radius to 0.28 m
    (0.27-0.28, per `task.yaml`).
  - SESSION_HANDOVER (18 Sep) records that this section was "NOT revised. Still carries the old
    object set, old grasp geometry, old travel pose".
- **Two arcs.** Facing heading θ with the object ahead at standoff R, the axis must satisfy
  |axis − (θ + 90°)| ≤ 35°. That gives two 70°-wide arcs of valid base positions, one on each
  side of the object. The ideal pose in each is square to the object's side.
- **Why the base must move at all.** A fixed base cannot fix a bad axis, because the angle is
  invariant under rotation. This came out of section C rather than being assumed.
- **The measured parking budget** is ±22 mm forward, ±40 mm lateral and ±9° heading. That is why
  "the final pose never comes from odometry".
- **The sensing is split in two.**
  - The mast camera (0.42 m, 15° down) reports bearing and range only, and flags `clipped`
    readings.
  - The workspace camera (0.62 m, 71° down) measures position and axis close in.

  The README records the history behind the flag: the old build believed a saturated bottom-row
  range "and drove onto objects" (FIX_LOG_ROUND2, Error A).
- **Carried over from the earlier build (Part 1):**
  - `board_detect.py` and its tests, including the 1.5 m board-plus-wall regression
    (FIX_LOG_ROUND2, Error B);
  - the forward-scan fix: the old guard sampled `ranges[:k] + ranges[-k:]`, which with
    `angle_min = −π` is directly behind the robot, so it "never fired once".
- **Section E**, the combination, was left to test only the interaction effects: drift eating the
  9 mm budget, arm torques slipping the wheels, dragging an object.

The README also shows a verification table with a "robot believed" column. Its note says the
difference between the true column and that column is the drift.

#### `navigate_behavior/approach_geometry.py` - where the base must park

This is pure Python, and "the whole of section D's reasoning, kept separate so it can be proven
offline". It is used by `nav_node.py`, `verify_node.py` and `test_approach.py`.

The docstring derives the solution. With the object straight ahead at standoff R and the base
facing θ, `base = object − R (cos θ, sin θ)`. Tangential is then θ + 90°, so θ must lie in
[axis − 90° − tol, axis − 90° + tol], or the same plus 180°. (The docstring's heading says the
requirement is "inherited from section D". It means section C.)

Key constants:

- **`STANDOFF = 0.26`, `STANDOFF_MIN = 0.24`, `STANDOFF_MAX = 0.28`** - the target and the window
  on the object's forward distance, in metres.
- **`LATERAL_TOL = 0.04`** - maximum distance of the object from the base centreline.
- **`AXIS_TOL = 35°`** - maximum deviation of the axis from tangential.
- **`BASE_RADIUS = 0.1775`** - the Kobuki body radius.
- **`BODY_CLEAR = 0.06`** - margin kept between the bumper and any obstacle or wall.

Functions:

- **`norm_pi(a)`** - wraps an angle to [−π, π].
- **`goal_poses(obj_xy, axis, standoff=STANDOFF)`** - the two ideal base poses
  `(x, y, yaw)`, with θ = axis ± 90°. The yaw points at the object, which puts it on the
  centreline, square to its side.
- **`best_goal(obj_xy, axis, from_xy, obstacles=(), walls=(), standoff=STANDOFF)`** - sorts the
  two poses by distance from `from_xy` and returns the first that `base_pose_clear` accepts, as
  `(pose, 'ok')`. Otherwise it returns `(None, 'both approach sides blocked')`.
- **`base_pose_clear(pose, obstacles=(), walls=())`** - the base fits if:
  - it is at least `BASE_RADIUS + r + BODY_CLEAR` from every circular obstacle `(x, y, r)`;
  - and for every wall half-plane `(nx, ny, c)`, `nx·x + ny·y + BASE_RADIUS + BODY_CLEAR ≤ c`.

  The docstring explains why walls are lines: "modelling a room's walls as circles wrongly rules
  out most of the floor".
- **`evaluate(base_pose, obj_xy, axis)`** - scores an achieved pose. It computes the object's
  distance, bearing in the base frame, `forward = d cos(bearing)`, `lateral = d sin(bearing)`,
  and the axis deviation from tangential in the base frame. It returns `(ok, m)`: `m` holds
  `standoff`, `forward`, `lateral`, `axis_dev_deg`, `bearing_deg` and `ok`, and `ok` requires all
  three windows. This is section D's success criterion, and it needs no arm motion.
- **`shelf_goal(shelf_xy, shelf_face, standoff)`** - the docking pose: `standoff` out along the
  direction the shelf's front faces, looking back at it (`yaw = face + π`).

#### `navigate_behavior/board_detect.py` - shelf-board detection from a 2D scan

This file is byte-identical (md5 `ae3f3a90…`) to
`~/Desktop/DEV/bimanual_ws/src/kobuki_bimanual_behavior/kobuki_bimanual_behavior/board_detect.py`,
which Part 1 documents. It was written for FIX_LOG_ROUND2, Error B. Defs: `norm_ang`,
`find_board`, and `find_board`'s nested `rng`.

`nav_node.dock_shelf()` calls `find_board` with `max_range 2.5` and `half_fov 1.0`, with defaults
for the rest:

- `gap 0.15`: split a cluster when adjacent beams differ in range by more than this;
- `width_lo 0.15` and `width_hi 0.70`: the accepted width band;
- `contrast 0.4`: the board must stand this far proud of its neighbours;
- `min_beams 3`.

It returns the bearing and range of the nearest accepted cluster, plus the reasons it rejected the
others.

The docstring describes "a free-standing 0.40 m wide panel". `navigate-new`'s shelf has no such
panel. See the world, below.

#### `navigate_behavior/nav_node.py` - find, drive, refine, dock

`nav_node.py` is the whole of section D's behaviour. Per object:

1. **find:** turn through the search headings until the mast camera sees it;
2. **coarse drive:** turn-drive-turn on odometry to 0.45 m short of the estimate;
3. **refine:** up to 4 times, measure with the workspace camera, compute the object's pose in the
   odom frame, and score it with `approach_geometry.evaluate`. If it is graspable, report. If not,
   drive to `best_goal` on the room's four walls and measure again.

After every object it docks at the shelf, closing the loop on the LiDAR board. The docstring's
reason: "Driving on odometry alone is what wrecked the previous build: wheel slip put the robot a
metre from where it believed it was".

- **Subscribes:** `/odom`, `/joint_states`, `/scan` (`LaserScan`), `/targets_far` and `/targets`
  (`String` JSON).
- **Publishes:** `/cmd_vel`, both arm trajectory topics (used once), `/nav/parked` and
  `/nav/shelf` (`String` JSON), and `/verify/run`.
- **Parameters:** `v_lin`, `w_rot`, `standoff`, `shelf_standoff`, `shelf_xy`, `shelf_face_deg`,
  `bumper_clear`, `order`, `room_half`, `autostart`. See `nav.yaml`.

The functions:

- **`norm_pi(a)`** - angle wrap.
- **`NavNode`**
  - **`__init__(self)`** - reads the parameters through the nested **`p(name, default)`** and
    builds the four wall half-planes `|x|, |y| ≤ room_half`. It creates the publishers and
    subscriptions, and starts `_safe_run` if `autostart` is true.
  - **`_on_odom`, `_on_js`, `_on_scan`, `_on_far`, `_on_near`** - store odometry (x, y, yaw), the
    joint positions, the latest scan, and the latest far and near detection JSON with wall-clock
    stamps.
  - **`log(self, s)`**, **`stop(self)`** - info log; publish a zero `Twist`.
  - **`front_min(self)`** - the closest valid return within ±n/24 beams of the **middle** index
    (±15° for 360 beams). With `angle_min = −π`, index 0 is directly behind; an earlier version
    watched the rear and its guard never fired (PROJECT_STATUS §7).
  - **`park_arms(self)`** - publishes `TRAVEL_LEFT/RIGHT` to both arms and sleeps 4.5 s. The arms
    do not move again.
  - **`wait_odom(self)`** - blocks until odometry arrives.
  - **`rotate_to(self, heading, tol=0.02)`** - a proportional turn, 1.5 x error, capped at
    `w_rot`, with a flat 0.10 rad/s minimum, to within 0.02 rad. It pauses 0.3 s after.
  - **`drive(self, dist, guard=True)`** - drives straight by odometry at
    `min(v_lin, 0.10 + |dist|)` until within 4 mm of `|dist|`.
    - When driving forward with `guard` set, it stops and returns `False` if `front_min()` drops
      below `bumper_clear + 0.2775`.
    - The 0.2775 m is the distance from the LiDAR (at x −0.10) to the bumper (radius 0.1775), so
      the limit is bumper clearance rather than raw range.
  - **`goto_pose(self, gx, gy, gyaw, guard=True)`** - turn to the goal, drive to it, turn to
    `gyaw`. It skips the drive when within 3 cm. The docstring calls it coarse: "gets us close
    enough to SEE the target".
  - **`sense(self, topic, name, timeout=4.0)`** - a detection from `'far'` or `'near'`, only if
    the message is fresher than 0.6 s and `found`. It polls at 0.1 s until the timeout.
  - **`approach_object(self, name, search_headings)`** - the three stages above.
    - The far detection gives `bearing` and `range_base`, which are turned into a world estimate
      from the current odometry.
    - The staging point is 0.45 m short of it, on the line from the robot.
    - In the refine loop, a missing near detection causes a 0.10 m creep forward.
    - It returns `'parked'`, `'not_found'`, `'blocked'`, `'no_approach'` or `'not_refined'`.
    - **The far detection's `clipped` flag is never read here.** The perception docstring says
      "the navigation node ignores them", but the code does not do this. The flag was the fix
      FIX_LOG_ROUND2 made in the old `mission_node.py`.
  - **`report(self, name, base, obj, axis, m)`** - publishes `/nav/parked` with the base pose
    (odometry), the object's estimated world position and axis, and the `evaluate` measurements.
  - **`dock_shelf(self, label='shelf')`** - drives to `shelf_goal`, then makes up to 3 attempts:
    - run `find_board`;
    - if nothing is found, turn +20°;
    - if the bearing is more than 0.05 rad off, turn onto it;
    - if the range is within 2 cm of `shelf_standoff`, publish `/nav/shelf` with the odometry
      pose, board range and bearing, and return `True`;
    - otherwise drive the range error with the guard off.

    On failure it publishes an entry with `board_range None`. The docstring explains why it docks
    after every object: the historical failure was believing it had docked while a metre away, and
    differently each time, so what matters is the spread.
  - **`_safe_run(self)`** - runs `run()`, logs "navigation aborted" and stops on any exception.
  - **`run(self)`** - waits for odometry and any joint state, then 2 s, then `park_arms()`. For
    each object in `order` it runs `approach_object` over the headings 0, ±60°, ±120° and 180°,
    then `dock_shelf(label='after_<name>')`, each wrapped in try/stop. It logs
    `NAVIGATION COMPLETE` and publishes `/verify/run`.
- **`main(args=None)`** - standard spin and shutdown.

#### `navigate_behavior/perception_node.py` - two cameras, two jobs

`perception_node.py` does colour segmentation on both cameras.

- The mast camera goes to `/targets_far`, with bearing and range only. The docstring says an angle
  from 1.5 m "would be poor, so we deliberately do not" publish one.
- The workspace camera goes to `/targets`, with position and axis.

It explains its safeguards against the saturating bottom-row range: readings are flagged
`clipped`, ranges beyond `max_range` are rejected, and close-range work belongs to the downward
camera. Its near measurement is **not** `perceive-new`'s `vision.py`. It is the inline "original
code" that `vision.py`'s docstring describes and replaced.

- **Subscribes:** `/camera`, `/camera_info`, `/workspace_cam` and `/workspace_cam_info`.
- **Publishes:** `/targets_far` and `/targets` (`String` JSON).
- **Parameters:** `mast_cam_x`, `mast_cam_z`, `mast_cam_pitch`, `work_cam_x`, `work_cam_z`,
  `work_cam_pitch`, `min_area_far`, `min_area_near`, `max_range`, `objects`, and per object
  `hsv_lo`, `hsv_hi`, `length` and `width`.

The functions:

- **`Cam`** - intrinsics and pose for one camera.
  - **`__init__(self, x, z, pitch)`** - stores the pose. The default intrinsics are hard-coded
    for 640 x 480 at a 1.204 rad FOV (`fx = fy = 465.6`, principal point (320, 240)).
  - **`update_info(self, msg)`** - takes the intrinsics from a valid `CameraInfo`.
- **`PerceptionNode`**
  - **`__init__(self)`** - reads the parameters through the nested **`p(name, default)`**, builds
    both `Cam`s, the HSV bounds and `dims` (length, width), and a 7 x 7 close kernel. It routes
    `/camera` to `on_image(far=True)` and `/workspace_cam` to `on_image(far=False)`.
  - **`ground_range(self, cam, v_bottom)`** - the forward range from back-projecting an image row
    onto the floor.
    - The depression angle is `pitch + atan2(v − cv, fy)`, and the range is `z / tan(dep)`.
    - It returns `None` if the depression is 0.05 rad or less, or the range exceeds `max_range`:
      "rejecting a bad reading beats amplifying it".
    - For the mast camera the bottom row gives 0.461 m from the camera, or about 0.386 m from the
      base centre. That is the saturation value FIX_LOG_ROUND2 derived as 0.387 m.
  - **`to_plane(self, cam, u, v, plane_z)`** - the same ray-plane intersection as
    `vision.CameraModel.to_plane`, for cameras on the centreline.
  - **`on_image(self, msg, far)`** - for each object: HSV threshold, close, largest contour, the
    area gate for that camera, then `measure_far` or `measure_near`. It publishes one JSON message
    per frame on the matching topic.
  - **`measure_far(self, name, contour, cam, msg)`** - from the contour's bounding box:
    - `bearing = −atan2(u_centre − cu, fx)`;
    - `range_base = ground_range(bottom row) + cam.x`;
    - `clipped` if the box reaches within 2 px of the bottom of the image;
    - `area`.

    The range is to the blob's lowest pixel, that is the object's nearest edge on the floor.
  - **`measure_near(self, name, contour, cam)`** - `minAreaRect`, then:
    - classify **lying if the pixel aspect exceeds 1.35**;
    - project onto `W/2` (lying) or `L/2` (upright);
    - take the axis from the two long-side end points;
    - re-decide `upright` from which of W and L the measured length is nearer.

    This is the guess-then-project order that `vision.py` records as having misread every squat
    object in section C. This folder's bowl is 0.10 x 0.08 m, the aspect-1.25 case that docstring
    quotes. `nav_node` uses only `x`, `y` and `axis`, but the plane choice still shifts all three.
- **`main(args=None)`** - standard spin and shutdown.

#### `navigate_behavior/choreography.py` - carried over, only the travel pose is used

This file is an earlier, 6-DOF "sections A and B combined" choreography. Its docstring still
describes picking, flipping and placing. `nav_node` imports it only for `TRAVEL_LEFT/RIGHT`.
Nothing else in the folder calls it, and no test exercises it.

It predates several fixes: its `_ends` re-sorts the hands by y (E19), there is no grip offset
(E6), and the flip runs the full 90° with both hands.

Key constants:

- `HOVER_DZ 0.10`;
- `LIFT_Z 0.28`;
- `FLIP_Z 0.22`;
- `FLIP_REACH 0.26` (the "36-configuration sweep" station);
- `PLACE_CLEAR_DZ 0.06`;
- `MAX_AXIS_DEV 35°`;
- **`TRAVEL_LEFT/RIGHT = [∓0.90, −1.65, 2.10, 0, 1.40, 0]`** - the old travel pose, also used as
  the arms' initial joint values in this folder's `ros2_control.xacro`.
  - Its grasp points are at (0.16, ±0.019, 0.274) with the current 0.18 m links. With the 0.16 m
    links it was written for they are 64 mm apart, the figure `perceive-new`'s comment gives for
    the pose it replaced.
  - Run through `perceive-new`'s `collision.check_pose`, it gives a palm-plate to palm-plate
    clearance of **−45.7 mm**. That is the interpenetration E8 records for the old travel pose.
  - Since the arms never leave it, the robot runs the whole of section D with its palms modelled
    inside each other.

Functions:

- **`graspable_axis(cx, cy, axis_angle, max_dev=MAX_AXIS_DEV)`** - the same gate as
  `perceive-new`'s.
- **`_ends(centre, axis_angle, s, theta=0.0)`** - both hand poses at `±s` along the axis, rotated
  by `theta`. They are returned sorted so that the larger-y hand is left. That is the y-sort that
  swapped the arms mid-flip in section B (E19).
- **`_rot_about(axis, theta)`** - Rodrigues rotation matrix.
- **`approach_waypoints(cx, cy, cz, axis, s, hover_dz=HOVER_DZ)`** - hover, then the grasp: two
  waypoints only (E7).
- **`lift_waypoints(cx, cy, cz, axis, s, lift_z=LIFT_Z)`** - halfway up, then `lift_z`.
- **`flip_waypoints(cx, cy, axis, s, flip_z=FLIP_Z, n=13)`** - a 90° two-handed rotation in 13
  steps.
- **`carry_to_waypoints(from_xy, to_xy, z, axis, s, theta, n=5)`** - translates the held object
  between two points in front of the robot. The docstring gives the reason: moving it front to
  back in the base frame would route it through the arms' dead zone, so the base turns instead.
- **`normalize_waypoints(from_xy, from_axis, to_xy, to_axis, z, s, n=6)`** - moves the held
  object to the canonical flip pose (centred at `FLIP_REACH`, axis lateral) along the shortest
  angular path. The flip was proven only at that geometry. The `perceive-new` README records this
  "normalisation" as the fix for a flip that failed part-way when started off-centre.
- **`place_waypoints(cx, cy, place_z, axis, s, theta, lift_z=LIFT_Z)`** - at lift height, then
  down to `place_z`.
- **`retreat_waypoints(cx, cy, place_z, axis, s, theta, clear=PLACE_CLEAR_DZ)`** - one waypoint
  0.06 m above.
- **`full_cycle(pick_xy, cz, place_xy, place_z, axis, s, needs_flip)`** - the assembled cycle. It
  asserts that the place target is in front (`x > 0.1`), and adds normalise and flip when needed.
  It has two docstrings in a row, so the second is dead text.

#### `navigate_behavior/arm_commander.py` - an older 6-DOF commander

This file is not identical to any other copy (md5 `74b479a6…`). It is the 6-DOF commander from
before velocities were added: positions only, so the controller interpolates linearly (E7), plus
the `hold()` helper. Only `joint_traj` is actually used, for the one-point travel-pose command.

- **`LEFT_JOINTS`, `RIGHT_JOINTS`, `FINGER_JOINTS`** - `left_j1…6`, `right_j1…6` and the four
  finger joints.
- **`_duration(t)`** - float seconds to `builtin_interfaces/Duration`.
- **`joint_traj(names, q_list, dt, t0=1.0)`** - a `JointTrajectory` through `q_list`, the first
  point at `t0` and then `dt` apart, with positions only.
- **`pair_trajs(waypoint_pairs, dt, t0=1.0)`** - IK-solves every (left, right) pose pair and
  returns time-matched trajectories. It raises `ik.IKError` if any waypoint is unreachable, so a
  partial motion is never sent: "a half-executed flip would drop the object".
- **`final_positions(traj)`**, **`total_time(traj)`** - the last point's positions by name, and
  its time in seconds.
- **`hold(joints, current, dt=0.25)`** - a one-point trajectory at the current positions. It is
  used by a protective stop, because simply ceasing to publish leaves the controller driving
  toward its last goal. Nothing in this folder calls it.

#### `navigate_behavior/verify_node.py` - did the base park where a grasp would work?

`verify_node.py` scores each reported park with `approach_geometry.evaluate`, using the robot's
**reported base pose** (its odometry) and the object's **true pose** from Gazebo. The odom frame
starts at the world origin, where the robot spawns, so the gap between this result and the
robot's own camera-based numbers is odometry drift. The docstring's point: "the previous build
reported arriving at the shelf while standing a metre away". The node then reports the shelf-dock
spread.

- **Subscribes:** `/model_poses`, `/nav/parked`, `/nav/shelf` and `/verify/run`.
- **Parameters:** `objects`, `shelf_xy`, `shelf_face_deg`, `shelf_standoff`, `shelf_spread_tol`.

Its ground truth comes over `/model_poses`, which has the same E25 problem as `perceive-new`'s,
plus the `dynamic_pose/info` source (see the launch file).

- **`long_axis(x, y, z, w)`** - the rotation matrix's third column.
- **`VerifyNode`**
  - **`__init__(self)`** - reads the parameters through the nested **`p(name, default)`** and
    sets up `truth`, `reported` and `shelf_docks`.
  - **`_on_poses(self, msg)`** - for frames equal to `name` or starting `name/` (not `name::`,
    unlike `perceive-new`), stores the true (x, y, axis angle in the plane).
  - **`_on_parked(self, msg)`**, **`_on_shelf(self, msg)`** - store the last park report per
    object, and append each dock report.
  - **`report_shelf(self)`** - prints each dock's odometry pose, board range and bearing, and its
    distance from the ideal `shelf_goal`. It then prints the **spread**, the largest pairwise
    distance between successful docks, as REPEATABLE if ≤ `shelf_spread_tol`, and returns
    `(n_good, spread)`. The slots are separated by rotating in place, so every dock should land at
    the same pose. The positions compared are odometry poses, so the spread includes any drift
    between docks.
  - **`report(self)`** - prints the window. For each object it prints `NOT ATTEMPTED`,
    `NO GROUND TRUTH - is /model_poses bridged?`, or PASS/FAIL with the true standoff, lateral and
    axis deviation next to what the robot believed. Then `RESULT`, then `report_shelf()`.
- **`main(args=None)`** - spin; report on Ctrl-C.

#### `test/test_approach.py` - 6 offline checks of the parking geometry

The suite has no ROS. Run as a script, it prints PASS/FAIL, the window, and the tolerance
measured by `test_driving_error_tolerance`.

- **`test_goal_pose_satisfies_the_grasp_requirement`** - over 300 random objects (±1.5 m, any
  axis), both `goal_poses` pass `evaluate`, with an axis deviation below 1e-6°. The core claim:
  reach the goal and the object is graspable.
- **`test_two_sides_and_blocked_side_rejected`** - for an object at (1, 0) with its axis along +y:
  - the two goals are more than 0.4 m apart;
  - blocking the nearer one with a 0.10 m circle makes `best_goal` return the other;
  - blocking both returns `None` with "blocked".
- **`test_criterion_can_fail`** - four perturbed poses (x −0.10 m, x +0.08 m, y +0.12 m, and
  +50° of heading) must all fail. A criterion that cannot fail is worthless
  (PROJECT_STATUS §8). The first goal faces −x, so the poses labelled "too far" and "too near" are
  in fact the other way round. Both lie outside the window, so the check still holds.
- **`test_driving_error_tolerance`** - steps forward, sideways and yaw error until `evaluate`
  first fails. It asserts at least 18 mm, 35 mm and 8°, and stores the values for the printout:
  22 mm, 40 mm and 9°. These are the first failing steps, the "parking budget" the README and
  config quote.
- **`test_shelf_goal_faces_the_shelf`** - for a shelf at (−1, 0) facing +x, the goal is on the +x
  side, 0.30 m out, looking straight at it.
- **`test_randomized_scene_always_has_an_approach`** - 200 random objects within ±1.2 m in a room
  of |x|, |y| ≤ 2 must all have a clear side. As sampled, this cannot fail. Every goal lies within
  1.2 + 0.26 = 1.46 m of the centre on each axis, and a base there needs only
  1.46 + 0.1775 + 0.06 = 1.70 m, inside the 2.0 m walls.

#### `test/test_board_detect.py` - 5 offline checks of the board detector

This is the old build's test file with only the import changed (`navigate_behavior` for
`kobuki_bimanual_behavior`). It reproduces the geometry of the 16 Sep run, in which the log
showed clusters "2.41 m", "2.96 m" and "3.68 m" wide and the real board was rejected
(FIX_LOG_ROUND2, Error B). Fixed values: `N = 360` beams, `INC = 2π/N`, `AMIN = −π`.

- **`synth(board_dist, board_width=0.40, wall_dist=None, board_bearing=0.0)`** - builds a
  360-beam scan: a flat panel at `board_dist` spanning `board_width`, a flat wall at `wall_dist`
  across the forward half, and `inf` elsewhere.
- **`test_board_found_at_docking_distance`** - a board at 0.60 m with a wall at 2.40 m is found
  within 5 cm of range and 0.05 rad of bearing.
- **`test_board_found_from_far_when_odometry_drifted`** - **the regression**: a board at 1.50 m
  with a wall behind is found within 8 cm. The old clustering merged the two into a 3.68 m blob.
- **`test_board_found_off_axis`** - a board at 1.20 m, bearing 0.5 rad, is found within 0.08 rad.
- **`test_bare_wall_is_rejected`** - a wall at 1.20 m with nothing in front is never accepted,
  and a rejection reason is given.
- **`test_empty_scan_is_safe`** - an all-`inf` scan returns `None` without raising.

#### `ik.py` - shared copy

`navigate_behavior/ik.py` is byte-identical (md5 `b51c4f44…`) to `reorient`'s, documented in
Part 2. Defs: `IKError`, `mat_mul`, `mat_vec`, `transpose`, `rot_x`, `rot_y`, `rot_z`, `cross`,
`frame`, `_unit`, `tool_down_fingers_along`, `shoulder`, `solve`, `fk`, `reachable`.
`arm_commander` and `choreography` import it, but nothing that runs calls into it, since the
arms only ever receive the fixed travel pose. This folder has no `collision.py`.

#### `config/nav.yaml` - every parameter

The header restates the inherited window and the parking budget.

`perception_node`:

- **`mast_cam_x: -0.075`, `mast_cam_z: 0.42`, `mast_cam_pitch: 0.2618`** - the mast camera
  (15° down), "RANGE ONLY at distance".
- **`work_cam_x: 0.05`, `work_cam_z: 0.62`, `work_cam_pitch: 1.244`** - the workspace camera,
  position and axis.
- **`min_area_far: 60`** px ("a distant object is small"); **`min_area_near: 200`** px.
- **`max_range: 5.0`** - far ranges beyond this are rejected.
- **`objects: [bottle, bowl, box]`** - the old object set.
- **per object `hsv_lo`, `hsv_hi`** - the same orange, blue and green bands as section C.
- **per object `length`, `width`** - bottle 0.200 x 0.060, bowl 0.100 x 0.080,
  box 0.180 x 0.060 m.

`nav_node`:

- **`v_lin: 0.18`** m/s and **`w_rot: 0.45`** rad/s - the driving and turning speed caps.
- **`standoff: 0.26`** - the goal standoff given to `best_goal`.
- **`shelf_standoff: 0.30`** - the docking distance. It is used both for `shelf_goal` (from the
  shelf origin to the base centre) and as the target board range from the LiDAR, which sits
  0.10 m behind the base centre.
- **`shelf_xy: [-1.60, 0.0]`, `shelf_face_deg: 0.0`** - where the shelf is and which way its
  front faces (+x).
- **`bumper_clear: 0.12`** - the collision-guard clearance at the bumper. The LiDAR sits 0.2775 m
  behind the bumper.
- **`room_half: 2.0`** - the room's half-width, for the wall half-planes.
- **`order: [bottle, bowl, box]`**.

`verify_node`:

- **`objects`**, **`shelf_xy`**, **`shelf_face_deg`**, **`shelf_standoff`** - as above.
- **`shelf_spread_tol: 0.05`** - the largest allowed spread between docks.

The comments' "section C turns to 160/180/200 deg" predates `perceive-new`'s 150/180/210°.

#### `navigate_gazebo/launch/navigate.launch.py` - bring-up

This is the same structure and order as `perceive.launch.py`, with the same stale "section A"
docstring. It uses the `navigate` world and spawns `navigate_bimanual` at (0, 0, 0.005). Grasp
topics are bridged for bottle, bowl and box. The nodes started are `perception_node`,
`verify_node` and `nav_node`, with `nav.yaml`, after the same strictly sequential spawner chain
and a 3 s delay.

The one difference is the ground-truth source. It bridges **`/world/navigate/dynamic_pose/info`**
to `/model_poses`, the stream `perceive.launch.py`'s own comment rejects because resting objects
never appear on it. In section D the objects are never touched, so they rest throughout. On top
of that the remapping has E25's problem.

- **`generate_launch_description()`** - the same construction as `perceive.launch.py`'s, with
  the names above.
  - Nested **`spawner(name)`** - one controller spawner node.

#### `navigate_gazebo/worlds/navigate.sdf` and the models

The world contains:

- **Physics and systems:** the same as `perceive.sdf`.
- **Ground:** a 20 x 20 m plane.
- **Walls:** four static walls, `wall_xp`/`wall_xn` at x = ±2.05 (0.1 x 4.2 x 0.5 m) and
  `wall_yp`/`wall_yn` at y = ±2.05. Their inner faces are at ±2.0 m, making the 4 x 4 m room, and
  they are **0.5 m tall**.
- **Shelf:** `model://shelf` at (−1.60, 0), front facing +x.
- **Objects**, all lying, 1.3-1.5 m from the start:
  - bottle at (1.30, 0.20), axis +35°;
  - bowl at (0.60, 1.35), axis −70°;
  - box at (−0.30, −1.30), axis +15°.

  These are the poses the header lists, and they check out against the yaw values.

The world is built to test finding each object, choosing the approach side and parking. The
header's point: "choosing the right approach side is the whole problem, not a detail".

Models in `navigate_gazebo/models/`, the old object set:

- **`bottle`** - an orange cylinder, r 0.03 m, 0.20 m long, 0.15 kg.
- **`bowl`** - a blue cylinder, r 0.04 m, 0.10 m long, 0.20 kg ("Blue cup").
- **`box`** - a green 0.06 x 0.08 x 0.18 m box, 0.25 kg.

All three have µ 1.2 and no `PosePublisher`. Lying, the bottle's centre is at 0.030 m, the height
`perceive-new`'s model comments record as driving the fingertips into the floor (E2). That is
harmless here, because no grasp is ever made.

- **`shelf`** - **section A's slab shelf** ("Static shelf for section A"): a 0.16 x 0.45 x 0.02 m
  top at 0.17 m on four 0.15 m legs. It has **no back board**. The old build's shelf carried a
  0.60 m board as its LiDAR landmark (`kobuki_bimanual_gazebo/models/shelf/model.config`), and
  that board is what `board_detect` looks for.

**What the LiDAR can see here.** This comes from the files, not the recorded history. This
folder's `robot.urdf.xacro` puts the LiDAR at `lidar_z = 0.68` m. The walls top out at 0.50 m and
the shelf at 0.17 m, so the scan plane passes over everything in the room. As built, `front_min()`
has nothing to report, and `find_board()` has neither a board nor walls to cluster.
`navigate-7dof` later built its room with walls "0.90 m tall, so they sit above the LiDAR at
0.68 m".

#### `navigate_description` - how the robot differs from `perceive-new`'s

The robot description differs from `perceive-new`'s as follows (checked by diff):

- **`robot.urdf.xacro`** - only the name (`navigate_bimanual`) and package paths differ: links
  0.180 m, LiDAR 0.68 m.
- **`base.xacro`** - identical (see Part 2).
- **`mast_sensors.xacro`** - identical except one word in a comment ("section D"). It has the
  mast camera, the LiDAR and the workspace camera.
- **`arm.xacro`** - `perceive-new`'s **without the trapezoidal ridged jaw**. It keeps the 6 N
  finger effort. The comment: "The RIDGED jaw was NOT ported: this section never carries an
  object in one hand".
- **`gazebo_plugins.xacro`** - a `DetachableJoint` for `bowl` instead of `can`, and its own
  package path. The DiffDrive block and its comment ("Section A uses it ONLY for in-place
  rotation") are unchanged, although this section drives.
- **`ros2_control.xacro`** - the arms initialise at this folder's `TRAVEL_LEFT/RIGHT`
  (∓0.90, −1.65, 2.10, 0, 1.40, 0) instead of section C's pose. SESSION2_HANDOVER (19 Sep) had
  listed navigate as still carrying "the unparked-arm defect", but the current file does not
  start the arms at zero.
- **`config/controllers.yaml`** - identical to `perceive-new`'s.

---

### What broke, and why the project moved on

**perceive-new.**

1. **The first simulation run** (README "What changed after the first simulation run";
   SESSION_HANDOVER, 18 Sep).
   - Section C inherited sections A and B's faults, among them the weld attaching at t = 0 (E1).
   - Its perception reported every object UPRIGHT and measured lying objects at about half their
     length. The aspect-ratio guess (1.35 threshold against a 1.25 aspect) picked the wrong
     projection plane.
   - In response the geometry moved into `vision.py` with a round-trip test, and the upright
     one-handed path was added. The pick radius became 0.28 m and the pedestals 0.10 m.
2. **After porting the grip offset** (E6), the suite had one honest failure: the flip ran out of
   reach at the top, 0.323 m against 0.320 m (ERROR_CATALOGUE "STILL OPEN";
   SESSION2_HANDOVER, 19 Sep). Section C "needs B's handover split and yaw alignment ported". The
   files now carry `FLIP_HANDOVER = 70°`. By 24 Sep STATE.txt lists "perceive-new 16", and all 16
   pass when run now.
3. **"It couldn't detect objects"** (STORY §13; `perceive-7dof` README; STATE.txt, 28 Sep). The
   camera was working. Three faults stood one behind another:
   - **The perception node crashed on the first object it saw.** It read `lying_cz` and
     `upright_cz`, which it never loaded. The `KeyError` killed the node, `/targets` was never
     published, and the task logged every object `NOT SEEN`.
   - **The measurement assumed a shape the camera never sees.** Each blob was treated as a flat
     rectangle at the object's mid-height, and it was tested against the same flat rectangle.
     From a camera 71° down, the standing bottle is a blob about 1.7 times longer than it is wide,
     pointing at the camera. It read as lying, 59 mm off, with its axis radial, and was rejected
     as ungraspable. STORY §13's lesson: "Generate test inputs from the world, not from the code's
     own picture of the world."
   - **The robot's own parked hands hid the workspace.** A lying object lost an end behind a hand
     (7 mm error). The `perceive-7dof` README calls this "likely why the old 6-DOF run measured
     lying objects 'at half their length'".
   - Two more gaps were found on the way. The object models published no ground truth, so the
     verification was blind (E25). The world had no LiDAR walls, so localisation had nothing to
     fit.
4. **The move to generation 3.** At 6 DOF the flip still needed a one-handed finish from 70°.
   For a given hand pose a 6-DOF elbow can sit at only two points, and each fails somewhere
   (STORY §8). A seventh axis gave the elbow a whole circle, and the flip became fully two-handed
   (STORY §9). The fixed-base sections had also drifted apart as copies (STORY §12). So
   `perceive-7dof` was rebuilt on the shared 7-DOF code:
   - its vision predicts each object's true 3-D silhouette and fits pose and resting state to the
     blob's area moments, not to a minimum-area rectangle;
   - the arms move to a look pose, whose sight lines clear both arms by 41 mm, before every look;
   - the world is reorient's;
   - a lying object is stood up in place by reorient's own `stand_up()`, now shared as
     `flip_task.py`, and a standing one is left alone rather than placed on a shelf.

**navigate-new.**

1. **Never revised.**
   - SESSION_HANDOVER (18 Sep) records section D as "NOT revised. Still carries the old object
     set, old grasp geometry, old travel pose. Will fail the same ways A did". It also records two
     faults of its own from its first run: "the board was rejected at exactly the 0.70 m width
     boundary, and the robot never actually faced the shelf".
   - SESSION2_HANDOVER (19 Sep) repeats "navigate, final: not revised at all" and lists it among
     the sections still carrying the unparked-arm defect.
   - STATE.txt records its 11 offline checks passing throughout. That is no contradiction: they
     test `approach_geometry` and `board_detect`, not the node.
2. **What it did inherit** from the old build's second fix round (FIX_LOG_ROUND2; PROJECT_STATUS
   §7):
   - the `clipped` flag on saturated mast-camera ranges (Error A);
   - `board_detect.py`, which splits clusters on range jumps so the board no longer merges with
     the wall behind it (Error B), and its five tests;
   - the forward-sector collision guard, expressed as bumper clearance.
3. **The move to generation 3.** `navigate-7dof` (STORY §14) keeps the one idea proven here: "a
   base that drives can stand square to the object's side, on either side, and that is the park
   pose". Everything else was rebuilt for the whole job, on the shared code:
   - the arms move, and each lying object is stood up by the shared stand-up;
   - a 5 m room with walls above the LiDAR;
   - localisation by fitting whichever of the room's four walls are in view (`room_ref.py`),
     refitted on every scan while driving;
   - planned routes;
   - an explicit camera handover. Between 1.0 m and 0.45 m neither camera can see the object
     whole, so that stretch is driven on the wall fix alone.

> **From six joints to seven, and from copies to one robot.** At 6 DOF both objects did stand up
> in Gazebo (23 Sep), but only with a one-handed finish from 70°. At 90° the two hands meet in one
> vertical line, and a 6-DOF elbow has only two places to go (STORY §8). A shoulder roll gives the
> elbow a whole circle, and the flip became fully two-handed (STORY §9).
>
> Then the fixed-base sections were found to have drifted apart as copies. So the code that makes
> the robot the robot was pulled into shared files, identical in every section (STORY §12).
> Parts 4 to 8 describe that final robot. The shared layers come first — kinematics and the
> planner, then the task primitives and the stand-up, then seeing and driving — and after them the
> section-specific code, the worlds and the tests.

---

## Part 4 — Generation 3 — the shared core: kinematics, the world model and the planner, trajectories, localisation, motion

The 7-DOF generation is one robot driven by four task programs (reorient, pick-place, perceive,
navigate). What the robot *is* does not change between them: its kinematic chain, its body as the
collision checker sees it, how a list of hand poses becomes a joint trajectory, how it finds itself
from the walls, and where its arms rest. That lives in five pure-Python modules, byte-identical in
every section: `ik.py`, `collision.py`, `arm_commander.py`, `wall_ref.py` and `motion.py`. Together
with `node_base.py` (every task primitive, not covered in this part) they form the group `all` of
`SHARED_FILES.sha256`.

They became shared on 28 September, when pick-place-7dof was found to be a copy of the reorient
code from before that month's fixes, with its own drifted task node: it waited on the wall clock,
closed the fingers before the arms arrived, and curled the fingertips into a flat box (STORY §12).
Perceive and navigate were then built on the same files rather than beside them (STORY §13, §14).

### How the five modules fit together, and where they live

**Layering.** Each module imports only the ones below it.

```
wall_ref.py      pure maths, no imports from the package          (LiDAR wall fit)
ik.py            pure maths, no imports from the package          (FK/IK of one arm)
collision.py     imports ik                                        (body model, world, planner)
motion.py        imports collision, ik                             (parked pose, transits, grip)
arm_commander.py imports ik and ROS messages; imports collision    (trajectories)
                 inside solve_pairs()
```

`ik`, `collision`, `motion` and `wall_ref` are free of ROS, so the offline suites and harnesses can
prove a whole motion plan without Gazebo. `arm_commander` pulls in `builtin_interfaces` and
`trajectory_msgs`, which is why the joint order lives in `ik.py` and why the reorient suite reads
`CURL_CLOSED` out of `arm_commander.py`'s text with a regular expression instead of importing it.

**Who calls whom, for one planned cycle.**

```
choreography.cycle_legs()          hand poses, leg by leg      <- motion.parked_pair / transit_waypoints,
                                                                   ik.tool_down_fingers_along
choreography.plan_inputs()         per-waypoint finger closure, obstacles (collision.ARM_LINKS), 'wide' flags
task_node._object_capsules()       each object as exact solids <- collision.object_capsules
node_base.fixture_boxes()          shelves, tables, walls      <- motion.fixture_obstacles -> collision.box_obstacle
        |
flip_task.plan_cycle()  /  pick-place task_node.plan_half()
        |   ac.solve_pairs(all waypoints, seeds, finger_pos, obstacles, pin_start, pin_end, wide)
        v
arm_commander.solve_pairs() -> collision.solve_path()
        left arm:  _best_chain( [_arm_options(...) per waypoint] )
        right arm: _best_chain( ... against the left arm's chosen capsules )
                   _arm_options -> ik.solve_branches -> ik.solve -> ik.elbow_circle
                                -> _pose_clearance_capped(arm_capsules_fine(...)) -> link_frames
        |
node_base.report_clearance()       -> collision.nearest_objects        (the CLEARANCE log lines)
node_base.move()                   looks each leg up in the plan -> ac.joint_traj -> send_pair
                                   (a leg not in the plan: PLAN MISS -> ac.pair_trajs, wide=True)
```

Outside the planner: `node_base.fit_pose()` calls `wall_ref.pose_from_scan()` and `node_base.aim()`
calls `wall_ref.aim_target()`; the protective and slip stops publish `arm_commander.hold()`;
`node_base.report_self_collision()` calls `collision.self_clearance(collision.arm_capsules(...))`;
perceive's and navigate's `sense_task._look_move()` checks the joint-space move to the look pose with
`collision.home_move_report()`; navigate's `room_ref` reuses `wall_ref.scan_points`, `fit_line` and
`wall_fit_quality` for its four-wall room, and `navigation` takes `collision.BASE_RADIUS` as the
robot's footprint; `mass_budget_7dof.py` in the project root imports `ik`, `collision` and
`choreography` so its torques and tipping margins are computed on the planner's real poses (STORY §15).

**Which sections share them.** The copies below were checked for this guide with both `shasum -a 256`
and `md5`; every one matches the manifest.

| section | package directory | manifest groups |
|---|---|---|
| `reorient-7dof` (**source of truth** for `all` and `flip`) | `src/reorient_behavior/reorient_behavior/` | all, flip |
| `pick-place-7dof` | `src/pnp_behavior/pnp_behavior/` | all |
| `perceive-7dof` (source of truth for `sense`) | `src/perceive_behavior/perceive_behavior/` | all, flip, sense |
| `navigate-7dof` | `src/navigate_behavior/navigate_behavior/` | all, flip, sense |

`SHARED_FILES.sha256` is identical in all four section roots. Each suite has a
`test_shared_files_match_the_manifest()` that hashes its own copies of the files in its groups and
fails on any mismatch. To change a shared file: edit it in the source of truth, copy it to every
section in its group, and regenerate the manifest (`shasum -a 256 <file>` per file with its group
appended, as the manifest header says; `update_shared_manifest.py` in the project root does this and
refuses to write while any copy differs).

### The five shared modules (documented from `reorient-7dof/src/reorient_behavior/reorient_behavior/`)

#### `ik.py` - closed-form kinematics of one seven-joint arm

Forward and inverse kinematics for one arm: `j1` yaw (z), `j2` pitch (y), `j2b` shoulder roll (x),
`j3` elbow pitch (y), then a spherical wrist `j4` roll (x), `j5` pitch (y), `j6` roll (x) whose axes
meet at the wrist centre. Frames: `base_link` has its origin on the ground under the base centre,
x forward, y left, z up, so every z is a height above the ground. A tool rotation's columns are
(approach, finger-closing axis, third). Nothing iterates: the wrist centre is the grasp point minus
`LG` along the approach, the arm is solved to it, and the wrist from the residual rotation as X-Y-X
Euler angles, so a failure is a true geometric impossibility (STORY §1; `pick-place-7dof/HOW_CONFIG_SOLVING_WORKS.txt`).

*What it replaced.* In the 6-DOF generation (`reorient-new`) `solve()` and `fk()` were the six-joint
solver. They are kept here, unchanged apart from their names, as `solve6()` and `fk6()`, and new
seven-joint `solve()` and `fk()` were added (DESIGN_7DOF §2-3, "Built and measured"). The reason: for
a given hand pose the elbow may sit anywhere on a circle about the shoulder-wrist line, and six
axes sample that circle at exactly two points, each of which failed somewhere in the fully bimanual
flip. Elbow-up collided arm against arm at the coaxial 90 deg pose, elbow-down entered the base on
the descent, and switching between them was a 207 deg jump in `j3`. Measured with the fine
collision model, six DOF put the finger inside its own forearm on 23 of 94 arm poses, worst
-19.6 mm (STORY §8). A roll about the upper arm's own axis does not move the elbow (j1 and j2 fix
it); it rotates the plane the forearm swings in, the 3-1-3 arrangement of Franka, iiwa and Baxter.
With it and a 20 mm forearm, self-clearance went from -19.6 to +2.0 mm and arm-arm clearance at the
coaxial pose from +5.6 to +38.7 mm (STORY §9). The swivel angle `psi` is an *input*, so the solve
stays closed form; choosing `psi` is `collision.solve_path()`'s job.

Stale text to know about: the module docstring is still headed "the 6-DOF arms"; the comments point
to `collision.best_psi()`, which does not exist (the choice is made in `collision.solve_path()`), and
to `test_psi_zero_matches_six_dof`, which is in none of the four current suites.

Key constants (they MUST match the robot description xacro):
- `SHOULDER_X = 0.080`, `SHOULDER_Y = 0.120` (so 0.24 m between shoulders), `SHOULDER_Z = 0.240` m -
  the shoulder pitch point. Chosen by sweeping mount positions against 36 flip configurations; this
  one solved all 36 and sits 33 mm inside the deck edge (HOW_CONFIG_SOLVING_WORKS.txt §6).
- `L1 = L2 = 0.180` m, reach 0.360 m. The links were 0.160 m until reach proved the binding
  constraint with a 4 mm margin against a +/-10 mm aim correction (STORY §2).
- `LG = 0.070` m, wrist centre to grasp point.
- Limits: `YAW_LIM` 150 deg, `PITCH2_LIM` 115 deg (shoulder), `PITCH3_LIM` 145 deg (elbow, raised to
  shrink the dead zone), `W_ROLL_LIM` 180 deg (j4, j6), `W_PITCH_LIM` 140 deg (j5; 120 deg was too
  small because the flip needed 124-128 deg, HOW_CONFIG_SOLVING_WORKS.txt §5), `ROLL2_LIM` 175 deg (j2b).
- `D_MIN` - the closest the elbow can fold, `sqrt(2 L1^2 (1 - cos(pi - PITCH3_LIM)))` = 0.108 m with
  the current links. The comment beside it (0.096 m at 145 deg, 0.174 m at 115 deg) is the value
  for the old 0.160 m links.
- `DOWN = -pi/2` - defined, used nowhere.
- `ARM_JOINT_SUFFIX = ('j1', 'j2', 'j2b', 'j3', 'j4', 'j5', 'j6')`, `N_ARM_JOINTS = 7` - the one
  statement of the joint order, which is the kinematic chain. `j2b` is named, not renumbered, so every
  existing joint name, log line and recorded pose stayed valid. It lives here because the offline
  tests cannot import `arm_commander`. `test_collision_model_agrees_with_the_ik` takes its joint count
  from `N_ARM_JOINTS` so it cannot silently stop covering a new joint.

Functions:
- **`IKError`** (class, subclass of `Exception`) - raised for every impossibility, with the reason in
  the message (yaw beyond limit, wrist centre beyond reach or inside the dead zone, shoulder pitch,
  elbow, shoulder roll, wrist pitch). `solve_branches` and `reachable` swallow it; `collision._best_chain`
  raises it when no continuous chain exists; `node_base.run_cycle()` logs it as `IK failure`.
- **`mat_mul(A, B)`, `mat_vec(A, v)`, `transpose(A)`, `rot_x(t)`, `rot_y(t)`, `rot_z(t)`, `cross(a, b)`** -
  3x3 list-of-lists helpers; no numpy anywhere in the kinematics.
- **`frame(approach, finger)`** - builds a tool rotation whose columns are the unit approach axis, the
  finger axis made orthogonal to it (Gram-Schmidt), and their cross product.
- **`_unit(v)`** - normalises; raises `IKError('degenerate axis')` below a length of 1e-12.
- **`tool_down_fingers_along(axis_angle)`** - the grasp orientation for a lying object: approach
  straight down, finger axis `(-sin a, cos a, 0)`, perpendicular to the object's axis, so the fingers
  straddle it. The choreography builds every grasp orientation from this.
- **`shoulder(side)`** - the shoulder point `(0.080, side * 0.120, 0.240)`; `side` is +1 for the left
  arm, -1 for the right.
- **`solve6(p, R, side, prefer_elbow_up=True)`** - the previous generation's six-joint IK, unchanged:
  wrist centre, `q1 = atan2` of its offset from the shoulder, `q2`/`q3` by the cosine rule for elbow up
  then elbow down, then the X-Y-X wrist with its two equivalent candidates `(q4, q5, q6)` and
  `(q4 + pi, -q5, q6 + pi)` (only one, with `q4 = 0`, at the `sin q5 = 0` singularity). Returns six
  joints. The docstring says it is kept for the tests that prove six axes insufficient; no current
  suite calls it. (The suite's `test_the_flip_is_impossible_at_4_and_5_dof_and_solvable_at_6` calls
  `ik.solve()` and still reads `q[3]` and `q[5]` as the wrist and tool rolls, which in the seven-joint
  order are `j3` and `j5`.)
- **`fk6(q, side)`** - six-joint forward kinematics: a planar two-link arm in the yaw plane
  (elevations `e2 = -q2`, `e3 = -(q2 + q3)`), then the wrist. Returns `(grasp point, tool rotation)`.
- **`elbow_circle(p, R, side)`** - the circle the elbow may lie on. Computes the wrist centre `W`,
  checks `D_MIN <= |W - S| <= L1 + L2`, then centre `C = S + a n` with
  `a = (L1^2 - L2^2 + d^2) / 2d`, radius `sqrt(L1^2 - a^2)`, and basis `u` = world +z with its
  component along the shoulder-wrist line removed (world +x if that line is within about 8 deg of
  vertical), `v = n x u`. Returns `(C, rad, u, v, W, S)`. Because `u` points up, `psi = 0` is the
  elbow-up arm of `solve6()`.
- **`solve(p, R, side, psi=0.0, seed_q=None, _all_branches=False, both_shoulders=False)`** - the
  seven-joint IK. Returns `[q1, q2, q2b, q3, q4, q5, q6]`.
  1. The elbow is the point `C + rad (cos psi u + sin psi v)`.
  2. `j1`, `j2` aim the upper arm at it: with `ua` the unit vector from shoulder to elbow,
     `q1 = atan2(ua_y, ua_x)`, `q2 = -asin(ua_z)`. With
     `both_shoulders=True` the second solution `(q1 + pi, pi - q2)` is also tried. Why: `asin()` only
     returns `|q2| <= 90 deg`, but the parked pose tips the upper arm back over the shoulder
     (`j2 = -114 deg`), so the nearest solution the solver had for the parked hand was 147 deg of joint
     travel away. That is why the arms had always reached and left parked by blind joint-space jumps,
     one of which swept a bottle over (STORY §11). It is offered only on request, so plans that do not
     ask are unchanged.
  3. `j3` and `j2b` from the forearm direction in the upper arm's frame,
     `[cos q3, sin q2b sin q3, -cos q2b sin q3]`: `q3 = acos(f_x / L2)` (non-negative),
     `q2b = atan2(f_y, -f_z)` (0 when the elbow is straight). If `|q2b|` exceeds 175 deg the equivalent
     `(q2b -/+ pi, -q3)` is tried. Why: with `q3` always non-negative, an ordinary planar arm whose
     elbow bends the far way comes out at exactly `q2b = +/-180 deg`, and the 175 deg stop rejected a
     reachable pose with "shoulder roll -180 deg beyond limit".
  4. `j4..j6` from the residual rotation, X-Y-X, both wrist candidates kept if inside the limits.
  Of all valid arms it returns: every one if `_all_branches`; with `seed_q`, the one whose largest
  *raw* joint difference from the seed is smallest (not modulo 360 deg, because every joint stops
  short of +/-180 deg, so an arm near the seed only across the wrap is really the far one); otherwise
  the first. Why the seed: taking whichever wrist branch came first flipped the wrist 180 deg for no
  kinematic reason, a 163 deg step in `j4` between two waypoints 4 mm apart. A check run for this
  guide over 300 random downward poses that `solve6()` solves: `solve(psi=0)` returns the same joints
  (with `j2b = 0`) in 284; 5 differ only in writing `j4` as -180 deg instead of +180 deg; the other 11
  are elbow-up answers with the upper arm pitched past vertical, which `solve()` returns only with
  `both_shoulders=True`.
- **`solve_branches(p, R, side, psi, both_shoulders=False)`** - every valid arm for one hand pose and
  swivel: up to two wrist branches, times two shoulder solutions when asked, so up to four. Returns
  `[]` instead of raising. Why it exists: the second X-Y-X solution flips the palm over, pointing the
  fingers and suction cups the other way round the object, so the two branches have different
  clearances. Choosing a branch for continuity and only then measuring hid half the options and cost
  8 self-collisions that a joint search over both avoids (DESIGN_7DOF, "Built and measured").
  `collision._arm_options` is its main caller.
- **`fk(q, side)`** - seven-joint forward kinematics: `Ru = Rz(q1) Ry(q2)`, elbow `S + L1 Ru x`,
  `Ra = Ru Rx(q2b) Ry(q3)`, wrist centre `E + L2 Ra x`, `R = Ra Rx(q4) Ry(q5) Rx(q6)`, grasp point
  `W + LG * approach`. Used by `motion.parked_pair()`, by `node_base` to turn measured joints into hand
  positions for its checks, and by every suite. `test_collision_model_agrees_with_the_ik` asserts on
  200 random arms that `collision.link_frames()` walks the same chain to 1e-9 m.
- **`reachable(p, R, side, psi=0.0)`** - `True` if `solve()` succeeds. It gained `psi` in this
  generation; nothing in the current code calls it.

#### `collision.py` - the robot's body, the world, and the whole-cycle path planner

The module the planner is validated against and plans with. Every arm link is one or more
**capsules** (a segment plus a radius) that enclose the real box or cylinder, so the check can report a
collision the true geometry would just miss but never miss a real one. Distances are **signed**:
positive is a gap, negative interpenetration. The world is the floor plane, the base as an upright
cylinder, the mast as two rods, and **obstacles** - capsules, exact boxes (fixtures, cuboid objects)
and exact cylinders (bottles, cans). On top of the model sits `solve_path()`, which chooses, for every
waypoint of a whole cycle, the elbow swivel, wrist branch and shoulder solution of both arms by
dynamic programming.

*Why it exists, and how it grew.* The earliest suites treated a gripper as a point: the two grasp
points had to be reachable and more than 50 mm apart. The forearms passing through each other, the
fingers going under the floor and an arm sweeping through the base all happened in simulation while
54 point checks passed (module docstring). Capsules replaced the point model. On 23 September the
model itself turned out to be the problem: the self-collision calculation had been written inline
four times with different conventions, three of them wrong, and circular capsules round flat links
over-reported by up to 20 mm, so every figure was a bracket (STORY §8). Then came the swivel choice
as a path problem and two more model bugs (STORY §9), joint travel measured without wrapping, the
world as obstacles and a summed objective (STORY §11), and exact boxes and cylinders (STORY §12).

*Changes from the 6-DOF generation* (`reorient-new/.../collision.py`, 23 defs): `link_frames()` gained
the `j2b` yoke; the forearm thin dimension went from 28 to 20 mm in both `LINK_CAPSULES` and
`BOX_LINKS`; `THIN_HALF` was corrected; `check_pose()` moved from `arm_capsules()` to
`arm_capsules_fine()`; `check_waypoints()` now plans the whole path with `solve_path()` instead of
solving each waypoint with `ik.solve()`. Everything from `_seg_dist()` to `_solid_gap()`, and from
`obstacle_clearance()` to `nearest_objects()`, is new: 32 of the 55 top-level functions.

**Robot dimensions.** They mirror `robot.urdf.xacro`, `arm.xacro` and `base.xacro`.
- `BASE_RADIUS = 0.1775` m, `DECK_TOP_Z = 0.140` m - the base cylinder. `BASE_BODY_TOP = 0.125` is
  defined and used nowhere.
- `SHOULDER_X/Y/Z`, `L1`, `L2`, `LG` - copied from `ik`, so there is one source.
- `MAST_X = -0.100`, `MAST_Y = 0.099`, `MAST_R = 0.030`, `MAST_TOP = 0.695` m (follows `lidar_z = 0.68`).
  The mast is two rods at `y = +/-0.099`; modelling one central cylinder left the real posts invisible.

**Link capsules** (`LINK_CAPSULES`, each in its link's own frame as `(name, p0, p1, radius)`):

| link | capsule | segment | radius |
|---|---|---|---|
| `shoulder` | `riser` | 0 to 0.10 m up z | 20 mm |
| `upper_arm` | `upper` | 0 to `L1` along x | 27.6 mm (half-diagonal of 45 x 32 mm) |
| `forearm` | `fore` | 0 to `L2` along x | 21.5 mm (half-diagonal of 38 x 20 mm) |
| `wrist_roll`, `wrist_pitch` | `wroll`, `wpitch` | zero length (joint markers) | 20 mm |
| `palm` | `palm_hub` | 0 to 30 mm along x | 18 mm |
| `palm` | `palm_plate` | at x = 32 mm, y from -70 to +70 mm | 22.8 mm (22 x 40 mm) |

The palm plate is wide across the finger-travel axis, so its capsule runs along local y; getting that
axis wrong is what made an earlier hand analysis come out wrong. `FINGER_CAPSULE` runs from 30 to
110 mm along the palm's x, radius 16.2 mm (half-diagonal of 12 x 30 mm), and is placed at
`+/-finger_pos` along the palm's y.
- `FINGERTIP_X = 0.110` m - how far the proximal finger plate reaches past the wrist centre. Was
  0.085 m; lengthened so the fingers straddle the object's equator instead of pinching above it (E29).
- `DISTAL_L = 0.022` m - the hinged distal phalanx, which extends the finger when the hand is open,
  exactly when it descends onto a floor-lying object. A 30 mm segment put the tip at floor level while
  the suite still reported 13.8 mm of floor clearance, because this module measured the plate alone
  (E2 by a new route). `test_the_fingertips_clear_the_floor_with_the_hand_OPEN` reads the segment's
  length from `arm.xacro` and requires the two to agree.

Functions:
- **`_half_diag(a, b)`** - radius of the capsule enclosing an `a x b` rectangle, `hypot(a/2, b/2)`.
- **`finger_reach(curl=0.0)`** - fingertip reach past the wrist centre for a distal curl:
  `FINGERTIP_X + DISTAL_L cos(curl)`, 0.132 m open and 0.128 m at `CURL_CLOSED` = 0.637 rad. The comment
  after it (tips 0.040 m past the grasp point, objects no lower than 0.037 m) predates the distal
  segment; with the segment straight the tips are 0.062 m past the grasp point (`motion.TIP_PAST_GRASP`).
- **`_add`, `_sub`, `_scale`, `_dot`, `_norm`** - 3-vector helpers on tuples.
- **`_apply(T, p)`** - applies an `(R, t)` transform to a point.
- **`_compose(A, B)`** - `A` then `B` expressed in `A`'s frame: `(RA RB, A(tB))`.

*Segment distance and pruning* (all new in this generation except `segment_distance`):
- **`segment_distance(p0, p1, q0, q1)`** - shortest distance between two 3-D segments, with the
  degenerate cases handled (either or both a point, parallel), because several arm capsules are
  zero-length markers. Closest-point parameters are clamped to [0, 1] with one clamped re-solve of `s`.
- **`_seg_dist(p0, p1, q0, q1)`** - the same algorithm with the vector helpers inlined. The planner calls
  it millions of times and the helper calls were most of its cost.
- **`_sphere(cap_)`** - bounding sphere of a capsule: its midpoint, half-length plus radius.
- **`_min_gap(caps_a, caps_b, cap, skip=None)`** - smallest capsule-to-capsule gap between two lists,
  exact below `cap`. A pair whose bounding spheres are already `cap` apart, or further apart than the
  best gap so far, cannot lower a minimum below `cap` and is skipped. `skip(i, j)` excludes pairs.
- **`_SELF_PAIRS`** (dict) and **`_self_min(real, cap)`** - the self-clearance of `self_clearance(...,
  optimistic=False)`, exact below `cap` with far pairs skipped. Which pairs count (bodies two or more
  apart in `BODY_CHAIN`) depends only on the capsule names, which are the same for every arm state, so
  the pair list is cached per name tuple.
- **`_pose_clearance_capped(caps, other, floor_z, obstacles, cap)`** - `pose_clearance()` for the path
  search: exact below `cap` and `cap` otherwise. The search's penalty is zero above `CLEAR_TARGET`, so
  every value above it is the same to it, which lets every plainly distant pair be skipped. It takes the
  minimum of `cap`, `_self_min()` over the non-zero-length capsules, the exact floor, base and mast
  clearances, arm-arm by `_min_gap()` against `other` (the other arm's capsules, if given), and every
  obstacle less its margin: `_solid_gap()` for a box or cylinder, `_min_gap()` against a one-capsule
  list for a capsule obstacle, each restricted to the capsules whose names start with the entry's
  `links`. Reporting and the tests use the exact `pose_clearance()`. Together with the 10 deg swivel
  grid this made planning about 4x faster: ~2.5 s per object from 10.6 s where DESIGN_7DOF measured
  it, while the test laptop, sharing its CPU with Gazebo, had taken 43 s (DESIGN_7DOF, 27 September
  round 2).
  - **`shoulders(i, j)`** (nested) - true for a shoulder-against-shoulder pair, which `_min_gap` skips:
    the shoulders are bolted 240 mm apart.

*Solid obstacles - boxes and cylinders.* Until 28 September the world was the floor plane and objects
as capsules. A shelf is neither: a plane at its height would cut through the robot's own shoulders at
0.24 m, and a capsule round it overstates it by a whole radius. An obstacle entry is `(shape, links)`
or `(shape, links, margin)`; a shape is a capsule `(p0, p1, radius)`, a box or a cylinder. Objects keep
`OBJECT_MARGIN`; a fixture is normally given 0 because, like the floor, it is where the hands are meant
to go close.
- **`box_obstacle(centre, yaw, size)`** - `('box', centre, (cos yaw, sin yaw), half-sizes)`. `size` is
  the full extent along the box's own axes, written the way an SDF `<box>` is, so the config can be
  checked against the world file.
- **`cylinder_obstacle(centre, axis, length, radius)`** - `('cyl', centre, unit axis, half-length,
  radius)`: a solid cylinder with flat ends, for a bottle or a can.
- **`is_box(obs)`, `is_cylinder(obs)`, `is_solid(obs)`** - tell the shapes apart by tag and length;
  `is_solid` is a box or a cylinder as opposed to a capsule.
- **`_entries(obstacles)`** - normalises entries to `(shape, links, margin)`, defaulting the margin to
  `OBJECT_MARGIN`.
- **`_in_box(p, box)`** - a point in the box's frame (translation and yaw only; boxes do not tilt).
- **`_box_sdf(u, h)`** - signed distance from a box-frame point to a box of half-sizes `h`, negative
  inside.
- **`segment_box_distance(p0, p1, box)`** - exact signed distance between a segment and a box. Outside
  the box the squared distance along the segment is a sum of three piecewise quadratics whose pieces
  change only where the segment crosses a face plane, so the segment is split at those crossings and
  each piece minimised in closed form. If the segment reaches the box, the signed distance is convex
  along it, and a 40-step ternary search finds the deepest point.
  - **`sd(t)`** (nested) - `_box_sdf` at parameter `t` along the segment.
- **`_cyl_sdf(p, cyl)`** - signed distance from a point to a flat-ended solid cylinder, negative inside.
- **`_GOLD`** - the golden-section ratio, `(sqrt 5 - 1) / 2`.
- **`segment_cylinder_distance(p0, p1, cyl)`** - signed distance between a segment and a cylinder. The
  cylinder is convex, so its signed distance is convex along the segment; a 30-step golden-section
  search finds the minimum to well under a micron, and the ends are checked too.
  - **`f(t)`** (nested) - `_cyl_sdf` at parameter `t` along the segment.
- **`solid_sdf(p, obs)`**, **`segment_solid_distance(p0, p1, obs)`** - dispatch to the box or cylinder
  version. `test_solid_obstacles_are_exact` checks both against a 2001-point brute force on 300 random
  shapes and segments.
- **`_solid_gap(caps, obs, cap)`** - smallest capsule-to-solid gap, exact below `cap`; a capsule whose
  bounding sphere is already `cap` clear is skipped.

*Arm geometry:*
- **`link_frames(q, side)`** - world transforms of every link frame, following `arm.xacro`: `shoulder`
  (yaw `q1` at the deck top, 0.140 m), `upper_yoke` (pitch `q2` 0.10 m higher, at the shoulder point),
  `upper_arm` (roll `q2b` about the yoke's x), `forearm` (`q3` at `L1`), `wrist_roll` (`q4` at `L2`),
  `wrist_pitch` (`q5`), `palm` (`q6`). The palm frame's x is the approach and its y the finger-travel
  direction, matching `ik.frame()`. The yoke carries no capsule: it is a 22 mm cylinder wholly inside
  the riser's envelope, so a capsule would only add a pair that adjacency skips.
- **`arm_capsules(q, side, finger_pos=0.0)`** - the coarse model: one world-frame capsule per entry of
  `LINK_CAPSULES` plus the two fingers, as `[(name, p0, p1, radius), ...]` with names such as
  `'upper_arm/upper'`, `'fingerL'`, `'fingerR'`. 9 capsules per arm. Kept for the node's
  `SELF-COLLISION` report and for guards that compare the two models.
- **`object_capsule(centre, axis_angle, length, radius, theta=0.0)`** - a held object as one capsule,
  its axis horizontal at `theta = 0` and vertical at `theta = pi/2`. Only `check_pose()`'s `obj` argument
  takes it; no node calls it now.

*Fine geometry - flat links represented as flat.* Every link is a box, and one circular capsule
enclosing a box over-reports badly in the thin axis. That slop is what made every self-collision and
arm-arm figure a bracket, and several dead ends were the model rather than the robot (STORY §8).
- `BOX_LINKS` - link: `(thin, wide, wide axis)`: `upper_arm` (32, 45 mm, y), `forearm` (20, 38 mm, y).
  The forearm was 28 mm thick; at 28 mm the hand pressed 2.0 mm into its own forearm through the whole
  descent and the swivel cannot move a forearm out of the way of a hand on its own end, so the last
  two millimetres had to come from the link (MASS_BUDGET_7DOF §6a, which also makes a metal forearm a
  requirement at 20 mm). `test_the_seventh_axis_is_necessary_and_so_is_the_thinner_forearm` restores
  28 mm and requires the cycle to self-collide.
- `FINGER_BOX = (12 mm, 40 mm, 'z')` - thin across the closing axis, wide along the object.
- `PALM_BOX = (22 mm, 40 mm, 'z')`. The row axis is z because the plate's capsule already runs along
  y; filling it along y stretched the 140 mm plate to 258 mm and invented a -1.8 mm base collision on
  the descent (STORY §9).
- **`_row(a, b, thin, wide, axis, n=3)`** - `n` parallel capsules along `a..b`, radius `thin/2`, their
  centres spread over `wide - thin` along local y or z so they stay inside the box.
- **`arm_capsules_fine(q, side, finger_pos=0.0)`** - like `arm_capsules()`, but the upper arm, forearm,
  palm plate and both fingers become rows of three, which follow the box to a fraction of a millimetre
  in the thin direction. 19 capsules per arm. Everything the planner and the tests measure uses this.

*Self-collision, and the arm against the fixed robot.* Self-collision "was got wrong four times"
(STORY §8): the zero-length wrist capsules were included (a constant -43 mm in every pose, parked
included); bodies were ranked by a list containing those markers, making forearm and palm
non-adjacent (-41.6 mm); the finger radius was looked up as `THIN['fingerL']` when the key is
`'finger'`, silently taking a 0.02 default (every figure 14 mm too pessimistic); and `palm_hub` was
compared against the forearm it is bolted to (every waypoint blocked). One `self_clearance()` here
replaced the four copies.
- `BODY_CHAIN = ('shoulder', 'upper_arm', 'forearm', 'palm', 'finger')` - the chain of real bodies,
  in which the palm attaches directly to the forearm.
- `THIN_HALF` - the real half-thickness of each body in its thin axis: shoulder 18, upper arm 16,
  forearm 10, palm 11, finger 6 mm. In the 6-DOF generation it held half the *wide* axis for the upper
  arm and forearm (22.5 and 19 mm), making the "optimistic" bound more pessimistic than the fine model
  it was meant to bracket (STORY §9).
- **`_body_rank(name)`** - the position of a capsule's body in `BODY_CHAIN`, -1 for anything else (the
  wrist markers).
- **`self_clearance(caps, optimistic=True)`** - worst gap between non-adjacent bodies (rank difference
  2 or more) of one arm, and the pair responsible, dropping zero-length capsules. `optimistic=True`
  replaces each radius by `THIN_HALF` (key taken from the name with `L`/`R` stripped), the thinnest a
  flat plate can present, so the figure can only overstate the gap; `optimistic=False` uses the
  enclosing capsule radii, so it can only understate it. A collision is certain only where the
  optimistic figure is negative. The planner and the tests use the fine model with `optimistic=False`;
  the node's `SELF-COLLISION` log line uses the coarse model with `optimistic=True`.
- **`arm_arm_clearance(caps_left, caps_right, ignore_shoulders=True)`** - worst gap between the two
  arms and the pair; shoulder-to-shoulder pairs are skipped because they are mounted 240 mm apart.
- **`floor_clearance(caps, floor_z=0.0)`** - lowest capsule end minus its radius minus `floor_z`, and
  which capsule.
- **`base_clearance(caps, radius=BASE_RADIUS, top_z=DECK_TOP_Z)`** - the base as an upright cylinder
  from the floor to the deck top. Tests each capsule's two end points: a point more than its radius
  above the deck is clear; otherwise the gap is its horizontal distance from the base axis less both
  radii. Shoulder capsules are skipped (bolted to the deck).
- **`mast_clearance(caps)`** - worst gap to either mast rod, from the deck top to `MAST_TOP`.

*Choosing the swivel - the constants.* The seventh axis makes every hand pose a circle of arms;
clearance wants the roomiest elbow and continuity wants no jumps, and the two conflict.
- `PSI_MARGIN = 0.008` m - the bar of the first scheme described in the comment block above it (every
  `psi` that clears 8 mm, nearest the seed). DESIGN_7DOF records that scheme failing with 8
  self-collisions, because it never walks toward where the flip needs the elbow. Nothing uses the
  constant now.
- `PSI_STEP_DEG = 10` - the swivel grid, 36 values. Was 5 deg; at 10 deg object and floor clearances
  were identical, self-clearance within 0.7 mm, and planning took half the time.
- `JOINT_MAX_STEP = 45 deg` - the most any joint may move between two waypoints. The cap is on the
  joint vector, not on `psi`: capping `psi` let a 30 deg swivel step through as a 160 deg lurch in
  `j2b`. The value was calibrated against the confirmed 6-DOF run (left arm up to 14.5 deg between
  waypoints, the right 81 deg in the handover withdrawal that no longer exists) and refuses a branch
  flip, which is 180 deg.
- `ARM_LINKS = ('shoulder', 'upper_arm', 'forearm')` - the links that are an arm rather than a hand.
  A hand about to take hold of an object, or just let go of it, is next to it by design and its path
  is fixed by the choreography, so an object the hands work on is an obstacle to these links only.
- `OBJECT_MARGIN = 0.020` m - see `pose_clearance()`.

*Objects and the clearance of one pose:*
- **`obstacle_clearance(caps, obstacle, links=None)`** - worst gap between an arm's capsules and one
  obstacle (capsule, box or cylinder), restricted to capsules whose name starts with one of `links`
  (`None` for all). Returns `1e9` if no capsule qualifies.
- **`object_capsules(centre, axis, length, half_width, round_=True)`** - an object as exact obstacle
  shapes, despite the name: a round object is one solid cylinder; a cuboid is a box if its axis is
  horizontal or vertical (lying or standing, the only ways an object is left) and otherwise the
  enclosing cylinder of radius `half_width * sqrt 2`. Why: a cylinder used to be one capsule over its
  whole length, its round ends 45 mm past each flat face. Nothing noticed on the floor. On a 0.10 m
  table the retreat is capped by reach, and a finger passing through that phantom above the bottle
  read -12 mm where the truth was a miss (STORY §12). Every task node builds its world model with it.
- **`pose_clearance(caps, other=None, floor_z=0.0, obstacles=())`** - the exact worst of every
  clearance for one arm: self (capsule radii), floor, base, mast, arm-arm if `other` is given, and every
  obstacle less its margin. Objects keep `OBJECT_MARGIN` because the search's worst value is set by the
  arm's own geometry (+2 mm of hand against forearm at the top of the flip), and two millimetres from
  a bottle is a knock once tracking lag is added. Until 27 September there were no obstacles at all,
  and the planner backed the right hand into the box lying beside the bottle and swung an arm through
  the bottle it had just stood up (STORY §11).

*Joint travel:*
- **`_joint_step(q, seed)`** - the largest raw joint difference between two arm states. Raw, not modulo
  360 deg: every joint stops short of +/-180 deg and must go the long way round. It used
  `math.remainder()`, which scored -3.02 to +2.58 rad as a 39 deg step; the joint travels 321 deg. In
  Gazebo that was the right upper arm spinning almost a full turn on the last retreat waypoint
  (`right_j2b off 4.865`), sweeping the bottle it had just stood up onto the floor (STORY §11).
  `test_no_planned_joint_move_spins_the_long_way` asserts the -3.02/+2.58 case directly.
- `CONFIG_JOINTS = (2, 4, 5, 6)` - `j2b`, `j4`, `j5`, `j6`, the redundant joints that carry the
  configuration rather than the hand position. Between parked and a leg's first waypoint `j1..j3`
  legitimately move a long way; capping all seven there rejected the parked-to-approach move outright.
- `SEED_MAX_STEP = 120 deg` - how far the configuration joints may differ from the seed at a chain's
  first waypoint. Measured, not guessed: the largest legitimate change from parked is 80 deg, the
  planner with no seed chases clearance to 145 deg, and a wrist branch flip is 180 deg by construction
  (seen in Gazebo as `right_j4 off 87.7 deg` with the hand spinning through the bottle).
- **`_config_step(q, seed)`** - raw travel on `CONFIG_JOINTS` only.

*The options at one waypoint:*
- **`_arm_options(p, R, side, other, finger_pos, floor_z, obstacles=(), both_shoulders=False)`** -
  every arm available at one hand pose, as `(q, clearance)`: `psi` over 0..350 deg in `PSI_STEP_DEG`
  steps times `ik.solve_branches()`, scored with `_pose_clearance_capped()` on the fine capsules. Up to
  72 arms per waypoint, 144 with both shoulders. The attribution test replaces this function with one
  that pins `psi = 0` to prove the seventh axis is needed.

*The move home - joint-space lines the planner does not plan.* The block comment above these
describes the 27 September design, when the arms went home in one joint-space move after the last
waypoint and the planner chose the end state whose straight joint line home kept `HOME_MARGIN` from
everything; the default end state had put the right hand's fingers up to 50 mm into the standing
object (DESIGN_7DOF, 27 September §3). The round-2 redesign made the trips to and from parked planned,
pinned legs (see `motion.py`), so no current code reads `HOME_MARGIN`. The functions remain, for
checking any joint-space move before it is sent.
- `HOME_MARGIN = 0.030` m (unused now), `HOME_SAMPLES = 16` (the default sample count below).
- **`line_capsules(q0, q1, side, finger_pos=0.0, n=HOME_SAMPLES)`** - fine capsules at `n + 1` evenly
  spaced points of the straight joint line `q0 -> q1`.
- **`home_line_clearance(q, q_home, side, finger_pos=0.0, other_line=None, obstacles=(), n=HOME_SAMPLES)`** -
  worst floor, base, mast, arm-arm (against `other_line`, the other arm's simultaneous line, sample by
  sample) and obstacle clearance along the line, all links, no margin.
- **`home_move_report(ql, qr, home_l, home_r, finger_pos=0.0, obstacles=(), n=HOME_SAMPLES)`** - a dict
  with `'left'` and `'right'` hard clearances (the right one includes arm-arm against the left's line)
  and `'self_left'`/`'self_right'`, which are reported only. Self-clearance is not required because the
  left wrist, unrolling from the flip orientation to parked, brushes its own forearm by about 10 mm for
  every end state available, and Gazebo does not simulate self-contact for this model. Perceive's and
  navigate's `sense_task._look_move()` use it to report the move to the look pose.

*The objective, and the dynamic programme.* The search used to maximise the worst clearance along
the path (maximin). Once one waypoint is unavoidably tight every path shares that worst value and the
search stops caring about anything else: planning the move home put the left wrist's ~11 mm unroll
past its own forearm into the path, and the settle then drifted from 15 mm off the floor to -0.2 mm
(STORY §11). It now minimises a penalty summed over every waypoint.
- `CLEAR_TARGET = 0.020` m - below it a waypoint costs the square of the shortfall.
- `OVERLAP_BUFFER = 0.003` m, `OVERLAP_WEIGHT = 400.0` - anything within 3 mm of contact costs 400
  times more, so contact is never traded for many shallow gains. Measured: at a weight of 20 the
  hand-to-forearm clearance through the carry settled at -0.5 mm; at 400 it is +1.9/+1.8 mm with no
  other change.
- `STEP_WEIGHT = 3e-3` per rad^2 of the largest joint step. The controller moves in joint space
  between waypoints, which the search checks only at the waypoints; a 42 deg elbow swing between two of
  them carried the forearm 4.5 mm past the box just put down, between waypoints that each cleared it by
  24 mm. With this cost the tightest point on the way out went from 4.5 to 18.6 mm and the largest step
  from 45 to 41 deg. (Worked out: a 40 deg step costs 1.5e-3; a waypoint at exactly 0 mm costs 4.0e-4
  of shortfall plus 3.6e-3 of overlap. The comment's "about as much as four waypoints at zero
  clearance" matches the shortfall term alone.)
- `_INF` - `float('inf')`, the cost of an unreachable node.
- **`_penalty(g)`** - `max(0, CLEAR_TARGET - g)^2 + OVERLAP_WEIGHT * max(0, OVERLAP_BUFFER - g)^2`.
- **`_best_chain(options, seed_q=None)`** - one arm per waypoint: the chain with the smallest summed
  penalty plus step cost, among chains whose every raw joint step is inside `JOINT_MAX_STEP`. A shortest
  path over a layered graph: one layer per waypoint, one node per `(psi, wrist branch, shoulder)`, an
  edge wherever the raw step is inside the cap, cost carried forward additively, so the dynamic
  programme is exact. At the first layer the seed constrains configuration, not position: a node costs
  infinity if its `_config_step()` from the seed exceeds `SEED_MAX_STEP`. Predecessors are visited in
  order of cost, and the scan stops once a predecessor's cost alone is no better than the best total
  found (the step cost is never negative); the joint comparison exits early on the first joint over the
  cap. Raises `ik.IKError` if a waypoint has no arm, if waypoint 0 has no arm in the seed's
  configuration, if two consecutive layers cannot be joined inside the cap, or if no chain exists; then
  walks back from the cheapest end node. Why a path problem: three schemes failed first -
  nearest-seed never walked to where the flip needs the elbow, widen-until-it-clears leapt 120 deg and
  put a 163 deg lurch in `j4`, and greedy hill-climbing stuck in a local maximum with 5-9
  self-collisions whatever the step cap, because the fault was the horizon, not the cap (STORY §9;
  DESIGN_7DOF, "Built and measured").
- **`solve_path(pairs, finger_pos=0.0, floor_z=0.0, seed_l=None, seed_r=None, obstacles=None, pin_start=False, pin_end=None, wide=None)`** -
  joint solutions for a whole waypoint list, `pairs = [((p_left, R_left), (p_right, R_right)), ...]`,
  returning `(left_chain, right_chain)`. The left arm is planned first on its own constraints; the
  right is then planned against the left's *actual* chosen fine capsules at every waypoint, so arm-arm
  is enforced on the pair that will really be commanded. Per-waypoint lists: `finger_pos` (a scalar or
  one per waypoint - hands are open while travelling and closed while carrying, and a closed hand
  checked at the parked pose reads 1.5 mm into its own forearm when the real, open one clears it -
  by 3.0 mm at reorient's 0.065 m opening, measured for this guide), `obstacles` (a list of entries
  per waypoint, each enforced with its own margin) and `wide` (search both shoulder solutions there;
  it doubles the work, so only the legs to and from parked ask).
  `pin_start` fixes the first waypoint to the seeds and `pin_end = (q_left, q_right)` fixes the last;
  that is how a cycle is planned parked to parked, leaving and returning to the exact parked joint
  vector with no unseen jump at either end. Why one call for the whole cycle: planning each leg
  unseeded let a leg boundary take the other wrist branch (179.8 deg measured, `right_j4 off 1.531` in
  Gazebo); seeding each leg from the last fixed the branch but could not reach the configuration the
  flip needs (-15.7 mm self-collision); one plan for the cycle got 44.7 deg worst step and +2.0 mm
  (DESIGN_7DOF, first Gazebo run §2).
  - **`options(i, p, R, side, other, fixed)`** (nested) - a pinned waypoint's single arm scored with
    `_pose_clearance_capped()`, or `_arm_options()` otherwise.
  - **`pinned(i, seed, end)`** (nested) - the seed at waypoint 0 when `pin_start`, the pinned end at
    the last waypoint when `pin_end` is given, else `None`.

*Reports:*
- **`nearest_objects(ql, qr, finger_pos, named_obstacles, waypoints=None)`** - for each named object
  (`{name: [(shape, links), ...]}`), the real gap (without the planner's margin) the planned arms come
  to it, over the waypoints listed in `waypoints[name]` or all of them, as `(clearance, index, side)`.
  `node_base.report_clearance()` turns this into the `CLEARANCE [...]: <object> +N mm` lines. An
  object with an empty shape list makes the internal `min()` raise, which is how an object navigate
  had not yet seen crashed the shared stand-up (STORY §14); `flip_task.plan_cycle()` now leaves such
  objects out.
- **`check_pose(ql, qr, finger_pos=0.0, obj=None, floor_z=0.0)`** - a full named report for one instant
  of both arms: arm-arm, floor, base and mast clearances with the responsible link or pair, plus
  `worst` and `worst_name`. With `obj` (a capsule from `object_capsule()`) it also reports the held
  object's floor clearance and its clearance to every link except the palms, fingers and wrists, which
  hold it. It uses the fine model: the coarse one reported +3.7 mm of arm-arm clearance at a pose the
  box model measures at +22.7 mm. It includes no self-clearance and no obstacles; the suites run it
  over every planned waypoint (reorient's `test_no_body_collides_anywhere_in_the_cycle`, for one).
- **`check_waypoints(pairs, finger_pos=0.0, obj_of=None, floor_z=0.0)`** - plans the whole list with
  `solve_path()` (no seeds, no obstacles) and runs `check_pose()` at every waypoint; returns
  `(worst, detail at that waypoint, index)`, or `(1e9, None, -1)` if the plan fails (reachability is a
  separate test). It used to solve each waypoint on its own with the default swivel, which measures the
  six-DOF elbow-up arm - precisely the configuration that collides - rather than the arms that will be
  sent. Pick-place's suite and `crosscheck.py` use it.

#### `arm_commander.py` - joint trajectories from waypoint pairs

Turns `((p_left, R_left), (p_right, R_right))` waypoint pairs into two time-matched
`trajectory_msgs/JointTrajectory` messages, and holds the joint names and gripper constants every
node uses. `node_base` sends every leg through `joint_traj()` or `pair_trajs()` and every protective
stop through `hold()`; `flip_task.plan_cycle()` and pick-place's `plan_half()` call `solve_pairs()` for
the whole-cycle plan; `sense_task` builds the look-pose moves with `joint_traj()`.

*Why velocities are set here (E7).* `joint_trajectory_controller` interpolates linearly between
position-only points: constant speed within a segment and a velocity step at every waypoint, which is
the jerking once seen at pickup and while placing. Given a velocity per point it fits a cubic spline,
continuous in velocity through the interior and at rest at both ends. Phases had also begun at poses
the arm was not standing on and were only two waypoints long; phases are now continuous and densely
sampled.

*Changes from the 6-DOF generation:* the joint lists went from six to seven entries, built from
`ik.ARM_JOINT_SUFFIX`; `pair_trajs()` and `solve_pairs()` used to call `ik.solve()` independently per
waypoint (elbow up, first wrist branch) and now go through `collision.solve_path()` with seeds and the
planner's options; the `CURL_CLOSED` comment was corrected (the value, 0.637, was already there).

Key constants:
- `ARM_JOINT_SUFFIX` (from `ik`), `LEFT_JOINTS = ['left_j1', 'left_j2', 'left_j2b', 'left_j3', ...]`,
  `RIGHT_JOINTS` likewise - the order `ik.solve()` returns and `arm.xacro` builds.
- `FINGER_JOINTS` - `left_finger_l_joint`, `left_finger_r_joint`, `right_finger_l_joint`,
  `right_finger_r_joint`; the contact and stall logic slices `[:2]` and `[2:]` per hand.
- `TIP_JOINTS` - the four distal joints in the same order. The gripper controller takes all eight in
  one array, closures first then curls; `node_base.grippers()` builds that array by position, and
  nothing references `TIP_JOINTS` itself.
- `CURL_CLOSED = 0.637` rad (36.5 deg) - distal curl with the hand shut, commanded in step with the
  closure (the comment points to `_curl_for()` in `task_node.py`; it is now in `node_base.py`). 0.80 rad
  was a design error: the tip reach was bounded from below (it must get under the equator) but never
  from above, and the tips sat 5.9 mm inside the object, levering it off the flat pads onto two line
  contacts. 0.709 was tried next; at 0.637 the tip bites 2.0 mm, 32.7 mm below the equator, and pad and
  tip bear together (STORY §5, §8).
- `CLOSE_REF = 0.048` m - the closure at which the curl is complete; must match `close` in `objects.yaml`.
- `SUCTION_KPA = 60.0`, `CUP_RADIUS = 0.015` m, `CUPS_PER_HAND = 2` - one 30 mm bellows cup per finger,
  four in all: `F = P A` = 42.4 N per cup. Only the holding hand's two are counted (84.8 N) because the
  supporting hand is deliberately weak and may slide; against a 4.41 N object that is a large margin,
  and unlike a pinch it does not depend on where the cup lands (STORY §5). The node prints its
  `SUCTION` line from these.

Functions:
- **`_duration(t)`** - seconds as a `builtin_interfaces/Duration` (whole seconds and nanoseconds).
- **`_velocities(q_list, dt)`** - central-difference joint velocities `(q[i+1] - q[i-1]) / 2dt`, zero at
  the first and last point (and for a one-point list). Zero ends matter: a trajectory ending with
  non-zero velocity leaves the controller ramping into whatever comes next, a lurch at a phase
  boundary. The estimate is exact for a constant-speed straight leg, which most legs are.
- **`joint_traj(names, q_list, dt, t0=1.0, with_velocities=True)`** - one `JointTrajectory`: point `i` at
  `t0 + i dt` seconds, with velocities unless told otherwise.
- **`pair_trajs(waypoint_pairs, dt, t0=1.0, seed_l=None, seed_r=None, finger_pos=0.0, **home)`** -
  solves both arms with `solve_pairs()` and returns the left and right trajectories. Raises
  `ik.IKError` if any waypoint fails, so a partially valid motion is never sent; a half-executed flip
  would drop the object. The seeds are where the arms already are (the last joint vector commanded).
  Without them the planner was continuous only within one list, and a cycle sends about nine, so at a
  phase boundary it could take the other wrist branch: `right_j4 off 1.531` (87.7 deg) in Gazebo, the
  right hand spinning through the bottle it held until the slip stop tripped at 15 mm. `node_base.move()`
  uses it only for a leg it cannot find in the whole-cycle plan (logging `PLAN MISS` when a plan
  exists), with `wide=True` at every waypoint so a leg that starts or ends parked can still be solved.
- **`solve_pairs(waypoint_pairs, seed_l=None, seed_r=None, finger_pos=0.0, **home)`** - the joint
  solutions without messages: a thin pass-through to `collision.solve_path()` (imported inside the
  function), `home` carrying `obstacles`, per-waypoint `finger_pos`, `wide`, `pin_start` and `pin_end`.
  Solving waypoints independently would reintroduce the joint snap the seventh axis was added to remove.
- **`final_positions(traj)`** - `{joint name: position}` at the last point; `send_pair()` uses it as the
  target to wait for.
- **`total_time(traj)`** - the last point's `time_from_start` in seconds; `send_pair()` bases its
  deadline on it.
- **`hold(joints, current, dt=0.25)`** - a one-point trajectory at time 0 commanding the joints to stay
  where they are (`current` is the latest joint-state dict). Used by the protective stop and the slip
  stop. Ceasing to publish does not stop an arm: the controller keeps driving toward the last goal,
  which is the one that was pressing on something.

#### `wall_ref.py` - absolute pose from two LiDAR walls

ROS-free localisation for the fixed-base sections. The base only rotates in place, targets are world
azimuths, and turning on odometry alone drifted about 29 deg over a run (39 deg once) as the wheels
slipped through the ~530 deg of turning one run needs: the first grasp was clean, later ones a few
millimetres off, and placed objects overhung the shelf (E13). A flat wall gives an absolute reference:
the normal of a line fitted to its returns is the heading, however far the robot has turned. Heading
alone was not enough because slip also translates the base, so a second, perpendicular wall makes the
full pose observable (E14). A line fit uses every beam that hits the wall, so it tolerates dropped
returns and the mast's occlusion; picking the wall's ends would depend on the least reliable beams.

It was written for pick-place (section A) and ported unchanged to reorient when that section gained
wall localisation (catalogue, "Section B rebuilt"). The 6-DOF copy is identical except for the two
wall constants (STORY §10). Users: `node_base.fit_pose()` calls `pose_from_scan()` with the configured
band `[0.15, 1.60]` m and `wall_max_rms` 0.03 m; `node_base.aim()` calls `aim_target()`; navigate
overrides `fit_pose()` with its own four-wall `room_ref`, which reuses `scan_points()`, `fit_line()` and
`wall_fit_quality()`; the harnesses and suites drive the fit with `synth_scan()`. Stale text: the
docstring still says the LiDAR sits at 0.46 m, so the wall is the only thing it can see. The LiDAR was
moved to 0.68 m because at 0.46 m it was scanning the robot's own wrists, 0.26 m away, and fits came
back at 105 mm rms; with the LiDAR at 0.68 m and the walls at 0.90 m the fit reached 1 mm rms
(STORY §2).

Conventions: beam `i` is at `angle_min + i * angle_increment` from the robot's +x; the LiDAR is mounted
without rotation, so its bearings are the base's, and its translation does not change any line's
direction, which is why the mount offset appears only in the final position.

Key constants:
- `WALL_NORMAL_AZIMUTH = 0.0` - wall A's inward normal in the world (+x).
- `WALL_A_X = WALL_B_Y = 0.45` m - wall A is the plane `x = -0.45` (normal +x), wall B the plane
  `y = -0.45` (normal +y); together an L-corner. These are the faces the beams hit. Both walls are
  20 mm boxes centred at -0.46, and the constants used to be 0.46, the centres, so every fix put the
  base 10 mm too far back in x and y and every grasp was aimed (+10, +10) mm off: 7.1 mm across the
  bottle's closing axis and 12-14 mm along both objects, against a pad window of about +/-3 mm - the
  one-pad-buried, one-flush grip in the operator's photos. It survived because the harness's fake
  LiDAR scanned walls placed at the same constants (STORY §10). `test_the_wall_constants_are_the_faces_in_the_world`
  now derives both faces from the SDF.

Functions:
- **`scan_points(ranges, angle_min, angle_increment, range_min, range_max, band=None)`** - valid returns
  as `(x, y, bearing, range)` in the LiDAR frame: drops `None`, non-finite and out-of-limit ranges, and,
  with `band = (lo, hi)`, anything outside that range window, which is how the walls are separated from
  anything else.
- **`fit_line(points)`** - total-least-squares line fit, `(normal bearing, distance)`, or `None` below 8
  points. The normal is the eigenvector of the 2x2 scatter matrix for its smaller eigenvalue, turned to
  point from the line back towards the origin. An eigenvector, not a fit of `y = mx + c`, because that
  blows up for a wall parallel to the y axis, which is exactly how this wall lies when the robot faces
  it squarely.
- **`wall_fit_quality(points, normal_bearing, distance)`** - rms distance of the points from the line, in
  metres (`inf` for no points). A curved or cluttered return set fits badly, so this is what to gate on.
- **`heading_from_scan(ranges, angle_min, angle_increment, range_min, range_max, band=None, max_rms=0.02, min_beams=12, max_spread=150 deg)`** -
  absolute heading from wall A alone, `(heading, info)` or `(None, info)` with `info['reject']`. Rejects
  too few beams, a bearing spread over 150 deg (not one wall; a set wrapping round +/-pi is measured by
  its largest gap), a failed fit, or rms above `max_rms`. The wall's normal is world azimuth 0, seen from
  a robot at heading `h` at bearing `-h`, so `h = -normal_bearing`. Only pick-place's suite calls it now;
  the nodes use `pose_from_scan()`.
- **`_fit_rms(points)`** - `fit_line()` plus its rms: `(bearing, distance, rms)` or `None`.
- **`pose_from_scan(ranges, angle_min, angle_increment, range_min, range_max, lidar_offset=(-0.10, 0.0), band=None, max_rms=0.02, min_beams=24, min_each=10, expect_heading=0.0)`** -
  the full base pose `(x, y, heading)` from both walls, or `None` with a reason. The walls are separated
  by the heading prior, not by searching for the corner: the first version swept every split of the
  bearing-ordered returns and failed nine attempts in ten in simulation ("could not separate two
  perpendicular walls"), because a real scan has mast occlusion, dropouts and extra surfaces. Odometry is
  wrong by tens of degrees but never ninety, which is enough to assign each return to whichever wall
  direction it is nearer. Those directions are where the walls *are*, opposite their inward normals
  (`pi - h` for A, `-pi/2 - h` for B); centring the sectors on the normals put every point in the wrong
  group (E16). Two refinement passes then reassign each point to whichever fitted line it is closer to,
  because points near the corner land in the wrong group, and a few strays badly corrupt the short wall
  B's fit. Each wall is fitted alone and must pass `max_rms` and lie within 60 deg of its expected
  normal. Heading is `-(wall A's normal)`; the LiDAR's position is `(dist_a - WALL_A_X, dist_b - WALL_B_Y)`,
  and the rotated `lidar_offset` (the LiDAR is on the mast at x = -0.10 m) is subtracted to give the base.
  There is deliberately no partial result: an earlier version returned `(x, None, heading)` when wall B
  was missing and the first caller did arithmetic on the `None` and crashed before touching an object
  (E18). Wall B is 0.56 m long and E15 records intermittent wall-B fit failures as still open, which fall
  back to the nominal aim.
  - **`angdiff(x, y)`** (nested) - absolute angle difference wrapped to [0, pi].
- **`aim_target(pose_fix, azimuth, radius, nominal_reach, nominal_axis=pi/2)`** - where to aim in the base
  frame, `(x, y, axis, corrected)`. No fix returns the nominal `(nominal_reach, 0, nominal_axis, False)`;
  a fix that is not a complete `(x, y, heading)` raises `ValueError`; otherwise the world point
  `radius (cos azimuth, sin azimuth)` in the base frame and the tangential direction at that azimuth in
  the base frame, `azimuth + pi/2 - heading` (`node_base.aim()` discards the axis and keeps the
  point). Kept pure because both runtime failures in this logic were invisible to a geometry test: a
  stale fix reused because the guard asked "is it None" rather than "is it fresh", aiming with a pose
  measured 60 deg earlier (E17), and the partial fix above (E18).
- **`world_to_base(point, pose)`** - a world `(x, y)` in the base frame of a robot at `pose`.
- **`synth_scan(true_heading, wall_x, half_width, lidar_xy=(-0.10, 0.0), n=360, range_min=0.12, range_max=8.0, noise=0.0, seed=0, base_xy=(0.0, 0.0), wall_b_y=None, wall_b_span=None)`** -
  a synthetic 360-beam scan (from `-pi`, step `2 pi / n`) of wall A (`x = -wall_x`, `|y| <= half_width`)
  and optionally wall B (`y = -wall_b_y` over `wall_b_span`), nearest hit per beam, `inf` for a miss,
  optional seeded Gaussian noise. Returns `(ranges, angle_min, angle_increment)`. The reorient,
  pick-place and perceive harnesses now call it with wall faces read from the SDF
  (`world_wall_faces()`) rather than with this module's constants, which is what hid the 0.46 m fault
  (STORY §10). Navigate's harness scans its room with `room_ref`'s own `synth_scan`.

#### `motion.py` - the parked pose, the planned trips to and from it, and the grip geometry

The geometry every section's choreography places the hands by. New in this generation (28 September,
STORY §12): it gathers what the 6-DOF `choreography.py` held - the travel pose, `HOVER_DZ`, `GRIP_DZ`,
`END_CLEAR`, `_rot_about`, `grip_half_separation`, `left_sign` - together with the new planned transits
to and from parked and the release geometry, so that reorient's and pick-place's choreographies cannot
hold two similar versions that drift apart. Heights are measured from the surface an object lies on;
the floor is the surface at 0. Both choreography files import the parked pose, `HOVER_DZ`, `GRIP_DZ`,
`END_CLEAR`, `PARK_SAMPLES`, `grip_half_separation`, `left_sign`, `parked_pair` and `transit_waypoints`;
reorient's (shared with perceive and navigate) also takes `TIP_PAST_GRASP`, `TIP_CLEAR`, `HAND_HALF_H`,
`HAND_GAP`, `rot_about` and `slerp`, and pick-place's takes `rise_clear`. `node_base` takes the parked
pose, `HOVER_DZ` and `fixture_obstacles`; pick-place's task node takes `release_closure`. The
docstring still says it is shared by two sections; it is now in all four.

*To and from parked - planned, not jumped.* The parked pose used to be reached by one joint-space move
from wherever the cycle ended, and left the same way. A straight line in joint angles knows nothing about
the world, and it swept an arm through the bottle just stood up. Both trips are now ordinary legs - hand
position in a straight line, orientation by slerp - planned and collision-checked like everything else
and pinned to the exact parked joint vector at their ends, so the arm cannot finish in another elbow or
wrist configuration and snap to it (STORY §11). This needed `ik.solve()`'s second shoulder solution.

Key constants:
- `TRAVEL_LEFT = [-0.6202, -1.9871, 0.0000, 1.6451, 0.0000, 1.9129, -2.1910]`,
  `TRAVEL_RIGHT = [0.6202, -1.9871, 0.0000, 1.6451, 0.0000, 1.9129, -0.9505]` - the parked (travel)
  pose, in which the arms rest and pass between objects. An earlier travel pose put the two palm plates
  45.7 mm inside each other (hands 64 mm apart, plates 140 mm across) and the old test never checked
  body clearance (E8). `j2b` was inserted at index 2 at zero, which is the old planar arm exactly, so the
  pose is geometrically unchanged. That matters because these are also the URDF `initial_value` of every
  joint: arms loading at 0.0 (straight out) whipped on the first command and threw the bottle 3.153 m
  (STORY §3). The comment's figures (hands at (0.15, +/-0.07, 0.37), +92.8 mm) come from the 6-DOF
  choreography; `ik.fk()` today puts the hands at (0.159, +/-0.064, 0.395) m, 0.171 m from the base axis
  (inside the 0.1775 m base radius), approach straight down, and `collision.check_pose()` gives +87.5 mm
  palm plate to palm plate. `j2 = -114 deg` here is the upper arm tipped back over the shoulder.
- `HOVER_DZ = 0.10` m - above the object before descending.
- `GRIP_DZ = 0.025` m - grasp this far off the object's axis so the palm clears its top; grasping on the
  axis of a 90 mm object put the palm plate 18 mm inside it (E6).
- `END_CLEAR = 0.035` m - object left beyond each hand, along its axis.
- `TIP_PAST_GRASP = FINGERTIP_X + DISTAL_L - LG` = 0.062 m - the open, straight fingertip past the grasp
  point along the approach.
- `TIP_CLEAR = 0.060` m - how far a hand's fingertips end from an object it has just let go of before it
  moves anywhere else; the clearance the retreat guard has always required.
- `PAD_HALF = 0.006` m - the finger's half-thickness: the pad face sits this far inside the commanded
  finger position (mirrors the pad box in `arm.xacro`; checked by the suites).
- `HAND_HALF_H = 0.020` m, `HAND_GAP = 0.030` m - the hands' plates reach 20 mm above and below their
  grasp points, and one hand must never come within 30 mm of the other while both slide along an object.
- `PARK_SAMPLES = 8` - waypoints in each transit leg.

Functions:
- **`rot_about(axis, theta)`** - rotation matrix about a unit axis (Rodrigues). The choreography rotates
  hand poses with the object by it.
- **`grip_half_separation(length, end_clear=END_CLEAR)`** - half the distance between the hands,
  `length/2 - end_clear` (0.085 m for a 0.24 m bottle, so the hands are 170 mm apart). `end_clear` must
  exceed the palm's 0.020 m half-extent along the axis or the palm hangs off the end; at 0.035 m there is
  15 mm of object beyond each palm and the hands sit about 15% in from the ends, a long enough moment arm
  that the object cannot pivot in the grip.
- **`left_sign(axis_angle)`** - which end the left arm grips, decided once from the pick yaw: +1 (the end
  at `centre + s * axis`) when `sin(axis_angle) >= 0`, so each arm starts on its own side of the
  centreline, then carried unchanged through every phase. Re-deciding by y mid-motion flipped when the two
  ends passed through equal y at the top of the flip, and the arms traded ends in one waypoint, a 170 mm
  jump (E19).
- **`rise_clear(half_width, grip_dz=GRIP_DZ)`** - how far open hands rise off the top of a lying object
  before going anywhere: `TIP_PAST_GRASP + (half_width - grip_dz) + TIP_CLEAR` (0.142 m for a 90 mm
  object), so the tips climb past the grasp point, past the object's top, and then `TIP_CLEAR` more.
  Derived, so another object or finger changes it. The first version subtracted the first term and left
  the tips 20 mm over the object instead of 60; the suite's check of where the tips end caught it. Used by
  pick-place's choreography.
- **`release_closure(half_width, gap=0.004)`** - a finger command that stands each pad `gap` off the
  object's surface: `half_width + PAD_HALF + gap` (0.055 m for a 90 mm object; reorient's `objects.yaml`
  opens to 0.065 m). Opening fully swings the fingertips out 20 mm on each side, into whatever is next to
  the object; a shelf's anti-roll barrier sits 11 mm outside a placed object.
- **`parked_pair()`** - both hands' `(p, R)` at the parked joint vectors, from `ik.fk()`. The
  choreography starts the `unpark` leg with it (so `pin_start` pins it) and ends the `park` leg on it.
- **`slerp(R0, R1, f)`** - the rotation a fraction `f` of the way from `R0` to `R1` about the single axis
  between them. The relative rotation's angle comes from its trace; near 0 it returns `R1`; near pi the
  axis is taken from the diagonal; otherwise from the skew-symmetric part. Returns `R0 rot_about(axis, f angle)`.
- **`transit_waypoints(start, end, n=PARK_SAMPLES)`** - both hands from `start` to `end`, positions
  linear and orientations slerped, `n` waypoints excluding the start pose, like every other leg.
- **`fixture_obstacles(fixtures, to_base, heading)`** - world-frame fixtures
  (`{name: (centre_xyz, yaw_rad, size_xyz)}`, written as an SDF `<box>` is) as base-frame
  `collision.box_obstacle()`s: `to_base` maps a world (x, y) into the base frame, the yaw becomes
  `yaw - heading`, and z is unchanged because `base_link` sits on the ground. `node_base.fixture_boxes()`
  calls it with the current pose fix, which is how shelves, tables and walls reach the planner.

### The identical copies in the other three sections

`pick-place-7dof/src/pnp_behavior/pnp_behavior/`, `perceive-7dof/src/perceive_behavior/perceive_behavior/`
and `navigate-7dof/src/navigate_behavior/navigate_behavior/` each hold byte-identical copies of the five
modules above (same sha256 as the manifest, same md5 across all four sections), documented once, here.
Their defs, for finding them:
- `ik.py`: `IKError`, `mat_mul`, `mat_vec`, `transpose`, `rot_x`, `rot_y`, `rot_z`, `cross`, `frame`,
  `_unit`, `tool_down_fingers_along`, `shoulder`, `solve6`, `fk6`, `elbow_circle`, `solve`,
  `solve_branches`, `fk`, `reachable`.
- `collision.py`: `_half_diag`, `finger_reach`, `_add`, `_sub`, `_scale`, `_dot`, `_norm`, `_apply`,
  `_compose`, `segment_distance`, `_seg_dist`, `_sphere`, `_min_gap`, `_self_min`,
  `_pose_clearance_capped` (nested `shoulders`), `box_obstacle`, `cylinder_obstacle`, `is_box`,
  `is_cylinder`, `is_solid`, `_entries`, `_in_box`, `_box_sdf`, `segment_box_distance` (nested `sd`),
  `_cyl_sdf`, `segment_cylinder_distance` (nested `f`), `solid_sdf`, `segment_solid_distance`,
  `_solid_gap`, `link_frames`, `arm_capsules`, `object_capsule`, `_row`, `arm_capsules_fine`,
  `_body_rank`, `self_clearance`, `arm_arm_clearance`, `floor_clearance`, `base_clearance`,
  `mast_clearance`, `obstacle_clearance`, `object_capsules`, `pose_clearance`, `_joint_step`,
  `_config_step`, `_arm_options`, `line_capsules`, `home_line_clearance`, `home_move_report`,
  `_penalty`, `_best_chain`, `solve_path` (nested `options`, `pinned`), `nearest_objects`,
  `check_pose`, `check_waypoints`.
- `arm_commander.py`: `_duration`, `_velocities`, `joint_traj`, `pair_trajs`, `solve_pairs`,
  `final_positions`, `total_time`, `hold`.
- `wall_ref.py`: `scan_points`, `fit_line`, `wall_fit_quality`, `heading_from_scan`, `_fit_rms`,
  `pose_from_scan` (nested `angdiff`), `aim_target`, `world_to_base`, `synth_scan`.
- `motion.py`: `rot_about`, `grip_half_separation`, `left_sign`, `rise_clear`, `release_closure`,
  `parked_pair`, `slerp`, `transit_waypoints`, `fixture_obstacles`.

### Before editing the shared core: stale text and open items

Stale comments found while writing this part (the code is right; the words are old):
- `ik.py`: headed "the 6-DOF arms"; `D_MIN`'s comment gives the 0.160 m-link values; it points to a
  `collision.best_psi()` and a `test_psi_zero_matches_six_dof` that do not exist.
- `collision.py`: the docstring's "two 160 mm links"; the note after `finger_reach()` ignores the distal
  segment; `PSI_MARGIN` and `HOME_MARGIN` describe superseded schemes and are unused; the `STEP_WEIGHT`
  comparison counts only the shortfall term.
- `arm_commander.py`: `_curl_for()` is in `node_base.py`, not `task_node.py`.
- `wall_ref.py`: the LiDAR is at 0.68 m, not 0.46 m; the "base never translates" premise no longer holds
  for navigate, which uses `room_ref` instead.
- `motion.py`: shared by four sections, not two; the parked hand position and palm clearance quoted are
  from the 6-DOF comment.
- The reorient suite's four-and-five-DOF test indexes the seven-joint vector as if it had six joints.

Open items recorded for this core:
- +2.0 mm of hand against its own forearm during the flip is the tightest clearance in the design,
  stable to about 0.2 mm under 3, 5 and 7 capsules per row (DESIGN_7DOF, "Still open").
- After release the left wrist's unroll to parked passes its open finger about 9-12 mm into its own
  forearm, for every elbow and wrist solution; it is visual only because the model has no
  `self_collide` (`test_the_arm_never_intersects_itself_anywhere_in_the_cycle` bounds it at 15 mm).
- The 20 mm forearm must be metal, and `j2b` needs a calibration procedure: an uncalibrated roll shows up
  as a lateral grasp offset (MASS_BUDGET_7DOF §6a, Part 2).
- E15: wall B fits still fail intermittently; a failed fix falls back to the nominal aim.
- The changes of 27-28 September to these files (whole-cycle parked-to-parked plans, obstacles, exact
  solids, the summed objective) are verified offline and in the harnesses; the section READMEs and
  DESIGN_7DOF record them as not yet run in Gazebo.

---

## Part 5 — Generation 3 — the shared task layer: node_base, the stand-up and the verification

In the 7-DOF generation the four sections - `reorient-7dof`, `pick-place-7dof`, `perceive-7dof`
and `navigate-7dof` - are one robot, and since 28 September they are one body of task code as
well. Until then pick-place carried its own copy of every task primitive, and the copy had
drifted: it still waited on the wall clock with a 2 s grace, closed its fingers without letting
the arms settle, curled its fingertips into the flat box, had no ground truth for its own pose
and swung home by a blind joint-space jump - all of it already fixed in reorient. The operator
saw the result as the fingers closing at the top of the blue box, holding nothing (STORY §12;
the `node_base.py` docstring). The fix was structural: everything a cycle is built from moved
into files shared byte for byte, and each section's `task_node.py` now holds only what makes it
that section.

This part documents the task half of that shared code:

* `node_base.py` - class `TaskBase`, every primitive every section is built from: parameters,
  simulated time, the grippers and the distal curl, the suction grasp and its release, every
  runtime check, the protective stop and slip recovery, planning and sending a leg, facing,
  localising, aiming, recentring and the run loop;
* `flip_task.py` - class `FlipTask`, the collaborative stand-up (`stand_up`) and its checks;
* `choreography.py` - the stand-up's waypoint legs, the one definition of the sequence;
* `verify_node.py` - the end-of-run verification against Gazebo ground truth.

The geometry half of the shared code - `ik.py`, `collision.py`, `arm_commander.py`,
`wall_ref.py` and `motion.py` - is documented in its own part of this guide. Here those modules
are referred to by name only (`collision.solve_path`, `motion.TRAVEL_LEFT`,
`wall_ref.pose_from_scan` and so on). Read this part with
`~/Desktop/project/reorient-7dof/src/reorient_behavior/reorient_behavior/` open: that folder
is the source of truth for the shared files.

### Where the files live, and which copies are identical

Each section root holds `SHARED_FILES.sha256`, a manifest that is itself identical in every
section. It sorts the shared files into three groups: **all** (every section), **flip** (the
sections that stand objects up: reorient, perceive and navigate) and **sense** (the sections
that look: perceive and navigate). The four files in this part were checked with `md5` for
this guide, and the SHA-256 of the reorient copies matches the manifest.

| file | group | byte-identical copies (md5) |
|---|---|---|
| `node_base.py` | all | `reorient-7dof/src/reorient_behavior/reorient_behavior/`, `pick-place-7dof/src/pnp_behavior/pnp_behavior/`, `perceive-7dof/src/perceive_behavior/perceive_behavior/`, `navigate-7dof/src/navigate_behavior/navigate_behavior/` - all `15dc1286e98f105f2145bdc49eb3ae80` |
| `flip_task.py` | flip | reorient, perceive, navigate - all `54c2c1487985bb4283c9152480c5d4db` |
| `choreography.py` | flip | reorient, perceive, navigate - all `2f283d0f312ceaed0e39f688c7f10394` |
| `verify_node.py` | flip | reorient, perceive, navigate - all `aa7d14701fdffac39138efd9000609d5` |

`pick-place-7dof/src/pnp_behavior/pnp_behavior/choreography.py` (md5 `e40f897f...`) and
`verify_node.py` (md5 `c11fa07a...`) share only a file name with the flip group. They hold the
pick-and-place legs and the shelf verification, and are documented with that section.

The copies in perceive-7dof and navigate-7dof of `node_base.py`, `flip_task.py`,
`choreography.py` and `verify_node.py`, and the copy in pick-place-7dof of `node_base.py`, are
identical to the reorient copies documented below, and hold the same defs:

* `node_base.py`: `norm_ang`, `_as_bool`, `TaskBase` (`__init__`, `param`, `object_params`,
  `fixture_params`, `fixture_boxes`, `start`, `_on_odom`, `_on_js`, `_now`, `_sleep`, `log`,
  `_curl_for`, `grippers`, `_on_robot_truth`, `check_localisation`, `_on_truth`, `_axis_vec`,
  `_tilt_deg`, `_on_imu`, `overload`, `check_base_level`, `check_wrist_load`, `check_grip`,
  `check_lifted`, `check_yaw`, `_on_contact`, `touching`, `_obj_in_base`, `_obj_in_left_hand`,
  `capture_grasp_reference`, `slip_mm`, `report_self_collision`, `report_abnormal_digest`,
  `check_grasp_centring`, `friction_margin`, `check_slip`, `regrasp`, `engage_grasp`,
  `carry_closure`, `release_grasp`, `weld_rescue_now`, `hand_contact`,
  `check_both_hands_holding`, `release_all`, `base_frame_yaw`, `heading_now`, `set_grasp`,
  `send_pair`, `settle_arms`, `_wp_key`, `move`, `travel_pose`, `face`, `_to_base`,
  `_to_world`, `fit_pose`, `relocalise`, `aim`, `stop_base`, `drive`, `averaged_fix`,
  `recentre`, `report_clearance` (with nested `leg_of`), `_safe_run`, `return_home`,
  `before_cycles`, `run_cycle`, `cycles`, `run`), `spin`.
* `flip_task.py`: `FlipTask` (`__init__`, `object_params`, `check_flip_progress`,
  `check_upright`, `check_stands`, `plan_cycle`, `stand_up`).
* `choreography.py`: `_ends`, `_leg`, `approach_waypoints`, `lift_waypoints`, `yaw_waypoints`,
  `flip_waypoints`, `_upright`, `lower_waypoints`, `settle_waypoints`, `backout_distance`,
  `release_waypoints`, `clear_waypoints`, `_tool_at`, `retreat_waypoints`,
  `slide_off_distance`, `withdraw_waypoints`, `flip_height`, `cycle_legs`, `full_cycle`,
  `left_ends_on_top`, `is_continuous`, `plan_inputs`.
* `verify_node.py`: `axis_from_quat`, `_matches`, `VerifyNode` (`__init__` with nested `p`,
  `_on_model_pose`, `pose_of`, `_first_check`, `_on_poses`, `report`), `main`.

Every section's offline suite has `test_shared_files_match_the_manifest`, which fails when a
copy in a group the section belongs to no longer matches. To change a shared file: edit it in
`reorient-7dof`, copy it to every section in its group, and regenerate its line with
`shasum -a 256 <file>` (`sha256sum` on Linux) in every section's manifest.

### How the sections are built on it: the class hierarchy

```
rclpy.node.Node
└── TaskBase          node_base.py                every section
    ├── TaskNode      pick-place-7dof/.../pnp_behavior/task_node.py
    └── FlipTask      flip_task.py                reorient, perceive, navigate
        ├── TaskNode  reorient-7dof/.../reorient_behavior/task_node.py
        └── SenseTask sense_task.py               perceive, navigate ('sense' group)
            ├── TaskNode  perceive-7dof/.../perceive_behavior/task_node.py
            └── TaskNode  navigate-7dof/.../navigate_behavior/task_node.py
```

What each layer adds, and what the layer below it must supply:

* **`TaskBase`** is the ROS node (named `task_node`). A subclass calls `super().__init__()`,
  reads its own parameters, extends `object_params()` with its own per-object keys, sets the
  class attribute `ROBOT_MODEL` to its Gazebo model name, implements `cycle(name)` (return
  `True` if the cycle ran to its end), and calls `self.start()` as the last line of its own
  `__init__` - `start()` launches the task thread, so everything the thread reads must exist
  first.
* **`FlipTask(TaskBase)`** adds the stand-up: its parameters, its checks, the whole-cycle plan
  and `stand_up()`. A subclass supplies `_object_capsules(name, standing_at=None)` - its world
  model, the object as obstacle shapes in the base frame - and a `cycle(name)` that finds the
  object and ends in `stand_up()`.
* **`SenseTask(FlipTask)`** (`sense_task.py`, perceive and navigate; documented in
  Part 6) adds the cameras, the look pose and a world model built from what was seen;
  its `_object_capsules` returns nothing for an object not yet seen.
* **reorient `TaskNode(FlipTask)`** (`ROBOT_MODEL = 'reorient_bimanual'`) adds `azimuth` to
  each object, builds `_object_capsules` from the config, and its `cycle()` is step 1/9:
  `travel_pose`, `recentre`, `face(azimuth)`, `aim`, `check_localisation`, then
  `psi_pick = base_frame_yaw(axis_yaw)` resolved after the turn and the fix, and `stand_up()`.
* **perceive `TaskNode(SenseTask)`** (`'perceive_bimanual'`) adds `look_azimuth` and surveys
  the room in `before_cycles()`.
* **navigate `TaskNode(SenseTask)`** (`'navigate_bimanual'`) overrides the pose fit, the
  frame conversions, the object loop, the per-object guard and the trip home (below).
* **pick-place `TaskNode(TaskBase)`** (`'pnp_bimanual'`) uses no stand-up. It has its own
  choreography (`pick_legs`, `place_legs`), plans each half with its own `plan_half()` into the
  same `self._plan` that `move()` reads, and adds `check_placed()`.

The hooks the task layer offers, and who overrides them:

| hook | what the task layer does | overridden by |
|---|---|---|
| `object_params(n)` | the shared per-object keys | every layer extends it: `FlipTask` adds `upright_cz`; reorient `azimuth`; perceive `look_azimuth`; pick-place the pick and place keys |
| `cycle(name)` | not defined - required | every section |
| `_object_capsules(name, standing_at)` | not defined - required by `FlipTask.plan_cycle` | reorient (from the config), `SenseTask` (from what was seen) |
| `before_cycles()` | nothing | perceive: the SURVEY of every object before the arms touch any |
| `cycles()` | every object in `order` through `run_cycle()` | navigate: scan rounds, nearest lying object first |
| `run_cycle(n)` | the guarded cycle, releasing on failure | navigate: calls it, then backs up if the parked hands are within 0.10 m of an object |
| `return_home()` | park the arms, `face(0.0)` | navigate: drive back to the scan point |
| `fit_pose(sc, prior)` | the two-wall L of `wall_ref` | navigate: the room's four walls (`room_ref`) |
| `_to_base`, `_to_world` | wall fix, else odometry | navigate: wall fix, else the last fix carried forward by odometry |
| `ROBOT_MODEL` | `'robot'` | every section |

Why this shape: STORY §12 (the drifted pick-place copy), §13 (perceive stands its objects up
with reorient's own `stand_up()`, moved into `flip_task.py`; reorient's harness output was
byte-identical before and after the move) and §14 (navigate is built from the other three
sections, and `node_base` gained two hooks for it: the pose fit and the object loop).
`before_cycles()` was added for perceive (DESIGN_7DOF.md, "28 September, later").

### One run, from launch to the verification table

1. The section's `main()` calls `spin(TaskNode)`. The launch file starts the node with
   `use_sim_time: True`, which is what makes `_now()` read simulation time.
2. `TaskBase.__init__` reads the shared parameters and creates every publisher and
   subscription; `FlipTask.__init__` and the section's `__init__` add theirs; the section calls
   `start()`, which (unless `autostart` is false) runs `_safe_run()` → `run()` on a daemon
   thread while `rclpy.spin` services the callbacks.
3. `run()` waits for `/odom` and for all 18 joints (7 + 7 arm joints and 4 finger joints) on
   `/joint_states`, then 2 s; detaches every object (`set_grasp(n, False)`), opens the hands,
   parks the arms (`travel_pose()`), and calls `before_cycles()`.
4. `cycles()` calls `run_cycle(n)` for each object. `run_cycle()` calls the section's
   `cycle(n)`, catching `ik.IKError` and every other exception, stopping the base, and calling
   `release_all(n)` if the cycle did not return `True`.
5. In the flip sections `cycle(n)` does step 1/9 (find the object, face it, measure the pose)
   and hands over to `FlipTask.stand_up()`, which runs steps 2/9 to 9/9 (table below).
6. Back in `run()`: every object is released (`release_grasp`), the hands open,
   `return_home()` parks the arms and turns the base back to its starting heading, and the
   node prints `TASK COMPLETE: bottle=ok, box=ok` and a `SLIP SUMMARY`.
7. After 2 s `run()` publishes `/verify/run`. `verify_node` answers with the verification
   table - is each object upright, on its surface, where it started - from Gazebo's own poses.

`ok` in `TASK COMPLETE` means the cycle **ran to its end**, not that the object stands.
`stand_up()` returns `True` after step 9/9 whatever its checks reported; it returns `False`
only on its two aborts (an unsafe descent, a grasp not confirmed), and reorient's `cycle()`
only on its two (heading not confirmed, no position fix). The judge is `verify_node`.

The stand-up, as `stand_up()` runs it:

| step | legs sent | what happens, and the log lines |
|---|---|---|
| 1/9 | (section) | reorient: `travel_pose`, `recentre`, `face`, `aim`, `LOCALISATION CHECK`. Then `stand_up()` builds the legs, plans the whole cycle (`PLAN:`, `CLEARANCE` per object) and prints the section's grasp-frame note |
| 2/9 | `unpark`, `approach` | hands open; parked to hover; `ARMS SETTLED (the hover)`; descend; on a lagging descent `overload()` decides abort or continue; `ARMS SETTLED (the grasp pose)` |
| 3/9 | - | `JAW` (curl engaged or disabled); fingers close; `GRIP CHECK`, `CENTRING`, `LOAD CHECK (closed on it)`, `BASE CHECK (at grasp)`, `GRASP QUALITY`; `engage_grasp` (`SUCTION` line, fingers ease to the carry closure, cup attaches) |
| 4/9 | `lift` | both hands lift it to the flip height; `LIFT CHECK` |
| 5/9 | `yaw` | both hands orbit its centre to the canonical axis; `YAW CHECK` |
| 6/9 | `flip1`, `flip2`, `flip3` | 30 deg each; after each, `FLIP PROGRESS` and `SELF-COLLISION`; then `BIMANUAL CHECK (upright)` |
| 7/9 | `lower` | both hands lower it to 10 mm above its surface; `BIMANUAL CHECK (lowered)` |
| 8/9 | `settle` | fingers squeeze, suction releases, 0.3 s; the last 10 mm with fingers shut; `FLIP CHECK`; both hands open; `BASE CHECK (after release)`; `STAND CHECK (at release)`, `STAND CHECK (after settling)`, `DRIFT CHECK`; the object is recorded in `placed` |
| 9/9 | `release`, `clear`, `retreat`, `withdraw`, `park` | slide up, lower hand backs out, both rise, upper hand slides off the top, planned path to parked; `DIGEST`; `[name] done` |

### Reading a run log

The log is how a run is debugged, and the task layer is written so that it can be. Every line
goes through `TaskBase.log()`. A line that reports something abnormal contains `***`, and
`log()` records every such line with the current `phase` label (`'1/9'` ... `'9/9'`, or a
section's own, such as perceive's `'survey'` or navigate's `'backup'`). At the end of the
stand-up `report_abnormal_digest()` replays them in order as the `DIGEST`. The order matters
because it tells you which failure was causal: on the box, 19 N on a wrist, 0/2 pads touching
and a slip stop were three lines far apart and one fault (the `report_abnormal_digest`
docstring). Each section's `cycle()` empties the list at its start, so each object's digest
holds only its own events.

| line | printed by | normal verdict | abnormal (starred) verdict |
|---|---|---|---|
| `wall fix: true pose (...); odometry says (...)` | `relocalise` | position and heading drift, beams, rms | `WARN no wall fix (...); pose discarded` (not starred) |
| `facing +N deg: pass k, measured, residual` | `face` | residual under 0.6 deg ends the loop | `could not confirm the heading on pass k; retrying` |
| `recentring: N mm off` / `inside the 25 mm deadband` / `recentre residual` | `recentre` | - | `WARN cannot recentre without a wall fix` |
| `aim: target at base-frame (x, y)` | `aim` | - | `WARN no pose fix - cannot aim`; `aim radius ... clamping` |
| `LOCALISATION CHECK` | `check_localisation` | `accurate` (3 mm, 0.3 deg) | `THE WALL FIX IS OFF` |
| `PLAN: N waypoints solved as one continuous path` | `FlipTask.plan_cycle` | - | `PLAN: whole-cycle plan failed (...)` (not starred) |
| `CLEARANCE [name]: <object> +N mm at the closest (arm, leg)` | `report_clearance` | `clear` (10 mm or more) | `WITHIN 10 mm - the arm may touch it` |
| `* PLAN MISS: ...*` | `move` | - | single stars, so it is not in the digest - but the harness fails on any |
| `ARMS SETTLED [name]: worst joint X rad from <where>` | `settle_arms` | `settled` (0.004 rad) | `STILL MOVING` |
| `WARN arms did not converge - <joint> off <rad>` | `send_pair` | - | not starred; the three worst joints |
| `JAW [name]` | `stand_up` | curl `engaged` (round) or `DISABLED` (flat) | - |
| `GRIP CHECK [name]: left n/2 touching, stall mm \| right ...` | `check_grip` | `both hands in contact` | `A HAND IS NOT TOUCHING THE OBJECT`; `<-- SENSOR/STALL DISAGREE` per hand |
| `CENTRING [name]: +x mm ACROSS ..., y mm along` | `check_grasp_centring` | `centred` (4 mm) | `OFF CENTRE ... expect 1/2 touching` |
| `LOAD CHECK` | `check_wrist_load` | `normal` (15 N) | `PRESSING ON SOMETHING` |
| `BASE CHECK` | `check_base_level` | `flat` (1.5 deg) | `THE ROBOT IS TIPPING` |
| `GRASP QUALITY` | `friction_margin` | `sufficient` (2.0x) | `BELOW THE 2.0x MINIMUM` |
| `SUCTION [name]: 2 cups x 30 mm at -60 kPa = 84.8 N against ...` | `engage_grasp` | the suction margin | - |
| `LIFT CHECK` | `check_lifted` | `lifted` (50 mm) | `NOT LIFTED - the grasp did not hold` |
| `YAW CHECK` | `check_yaw` | `aligned` (10 deg) | `NOT ALIGNED - it slipped in the grip` |
| `FLIP PROGRESS` | `check_flip_progress` | `tracking` (8 deg) | `NOT FOLLOWING` |
| `SELF-COLLISION [name] at N deg` | `report_self_collision` | `clear` | `INTERSECTING - known open fault, see DESIGN.txt` |
| `BIMANUAL CHECK` / `BOTH HANDS HOLDING ... not measurable in suction mode` | `check_both_hands_holding` | `both hands carrying it (right takes N%)` | `ONE HAND HAS LET GO`; `THE RIGHT HAND IS ONLY RESTING ON IT` |
| `SLIP WARNING [name]: N mm - easing off the pace` | `send_pair` | not starred | - |
| `SLIP STOP`, `recovery attempt`, `REGRASP`, `REGRASP HELD`, `WELD RESCUE` | `send_pair`, `regrasp`, `weld_rescue_now` | - | `SLIP STOP` and `WELD RESCUE` are starred |
| `PROTECTIVE STOP: <reason> - holding position (carrying)` / `- empty-handed, retreating` | `send_pair` | - | starred |
| `FLIP CHECK`, `STAND CHECK (at release)`, `STAND CHECK (after settling)` | `check_upright`, `check_stands` | `upright` (8 deg) | `NOT UPRIGHT` |
| `DRIFT CHECK` | `check_stands` | `in place` (30 mm) | `DRAGGED` |
| `DIGEST [name]: n abnormal event(s), in order:` | `report_abnormal_digest` | `nothing abnormal reported this cycle` | each event, stars stripped, `[step 6/9]` |
| `TASK COMPLETE`, `SLIP SUMMARY` | `run` | - | - |
| `VERIFICATION ... RESULT: n/m objects standing upright` | `verify_node` | `PASS` per object | `FAIL` with the reason, or `NO POSE RECEIVED` |

What to read first, as DESIGN_7DOF.md recommends after the 27 September fixes:
`LOCALISATION CHECK` (within about 1-2 mm), `ARMS SETTLED` (both settled), `CENTRING` (inside
the ±3 mm window), `GRIP CHECK` (2/2 per hand), the `CLEARANCE` lines, `LIFT CHECK` and
`FLIP PROGRESS` tracking, then the stand and drift checks after 8/9 - and no `arms did not
converge` lines. In suction mode `GRIP CHECK` is still meaningful because it is taken before
the cup attaches; after the attach the contact sensors go quiet (DESIGN.txt, 23 Sep).

### The task layer modules (`reorient_behavior/reorient_behavior/`)

#### `node_base.py` - `TaskBase`, every primitive a cycle is built from

The module every section's task node is built on, shared byte for byte by all four sections
(group **all**). It holds time, the grippers, the grasp and its release, every runtime check,
localisation, facing, recentring, planning and sending a leg, the protective stop, the slip
monitor and the run loop. Almost all of it began as the 6-DOF reorient task node
(`reorient-new/.../task_node.py`, one 1559-line class with the cycle inline); `stop_base`,
`drive`, `averaged_fix` and `recentre` came from the 6-DOF pick-place node, which reorient
lacked (reorient has recentred since 28 September, DESIGN_7DOF.md). What the 7-DOF generation
added or changed is marked on each bullet below.

**Node interface** (ROS node `task_node`, `automatically_declare_parameters_from_overrides=True`):

* Subscribes: `/odom` (`nav_msgs/Odometry`); `/joint_states` (`sensor_msgs/JointState`);
  `/imu` (`sensor_msgs/Imu`); `/ft/left`, `/ft/right` (`geometry_msgs/Wrench`, stored as force
  magnitude); `/contact/left_finger_l`, `/contact/left_finger_r`, `/contact/right_finger_l`,
  `/contact/right_finger_r` (`ros_gz_interfaces/Contacts`); `/scan` (`sensor_msgs/LaserScan`);
  `/model/<robot_model>/pose` (`geometry_msgs/PoseStamped`, the robot's ground truth); and per
  object `n` in `order`: `/model/<n>/pose` (`PoseStamped`) and `/grasp/<n>/state`
  (`std_msgs/String`, the DetachableJoint's state).
* Publishes: `/cmd_vel` (`Twist`); `/left_arm_controller/joint_trajectory` and
  `/right_arm_controller/joint_trajectory` (`JointTrajectory`); `/gripper_controller/commands`
  (`Float64MultiArray`, eight values: the four finger closures, then the four distal curls);
  `/verify/run` (`std_msgs/Empty`); per object `/grasp/<n>/attach` and `/grasp/<n>/detach`
  (`Empty`).
* Parameters (default in brackets): `reach` (0.30), `reach_max` (1.0, i.e. no clamp),
  `hover_dz` (`motion.HOVER_DZ` = 0.10), `open_pos` (0.065), `rotate_speed` (0.30 rad/s),
  `settle_tol` (0.08 rad), `grasp_mode` (`'suction'`; also `'weld'`, `'friction'`),
  `weld_rescue` (false), `slip_warn_mm` (5.0), `slip_abort_mm` (15.0), `regrasp_attempts` (2),
  `regrasp_deeper` (0.004), `dt_travel` (1.5 s per waypoint), `place_drop` (0.010),
  `wall_band` ([0.15, 1.60] m), `wall_max_rms` (0.03), `heading_tol` (0.004 rad),
  `position_deadband` (0.025 m), `drive_speed` (0.08 m/s), `tilt_warn_deg` (1.5),
  `tilt_abort_deg` (4.0), `force_warn_n` (15.0), `force_abort_n` (30.0), `order`
  (`['bottle', 'box']`), `robot_model` (the class's `ROBOT_MODEL`), `autostart` (true),
  `fixtures` (list of names) with `<f>.centre`, `<f>.size`, `<f>.yaw` (deg); per object
  `<n>.length` (0.24), `<n>.axis_yaw` (90 deg), `<n>.close` (0.048), `<n>.half_width`
  (0.045), `<n>.round` (true), `<n>.cz` (0.045), `<n>.surface_z` (0.0), `<n>.mass` (0.45 kg).
  Reorient's `objects.yaml` overrides some of these (for example `rotate_speed: 0.45`).

**Key constants**

* `ALL_JOINTS` - `LEFT_JOINTS + RIGHT_JOINTS + FINGER_JOINTS`, 18 joints; `run()` waits for
  all of them (it was 16 at 6 DOF).
* `LATERAL = pi/2` - an object's axis in the base frame once faced: across the reach. The
  flip always runs at this axis.
* `FINGER_SENSORS` - the four finger contact sensors, left hand first; the checks slice
  `[:2]` and `[2:]` per hand.
* `MIN_LOAD_SHARE = 0.25` - the smallest share of the wrist load the right hand may carry and
  still count as holding. The 2026-09-20 run measured 1.7 N against 6.1 N, a 22% share, while
  both hands read 2/2 fingers in contact.
* `FINGER_EFFORT_LEFT_N = 6.0`, `FINGER_EFFORT_RIGHT_N = 1.5` - the asymmetric grip: the left
  hand grips, the right only supports and slides before it can fight the left. This capped the
  closed-chain fight: peak wrist load fell from 19.5 N to 8.1 N (STORY §3, DESIGN.txt).
* `PAD_HALF_LEN = 0.020` - half the pad length along the object axis. Its user,
  `report_single_hand_torque`, went with the handover; it is now only compared with the URDF
  by `test_the_reported_constants_match_the_hardware`.
* `PAD_MU = 2.2`, `OBJECT_MU = 1.5`, `FRICTION_MU = min(PAD_MU, OBJECT_MU)` = 1.5 - Gazebo
  combines two surfaces by taking the minimum, so reporting the pad's 2.2 would overstate every
  `GRASP QUALITY` line by 47%. (The comment block above these constants still quotes an older
  budget - pad 1.8, 12 N normal, 18 N friction; the code computes 15 N and 22.5 N.)
* `FRICTION_MARGIN_MIN = 2.0` - the friction margin below which `GRASP QUALITY` is starred.
* `CONTACT_FRESH_S = 0.4` - a finger counts as touching only if it reported contact in the
  last 0.4 s (see `_on_contact`).
* `SETTLE_TOL = 0.004` rad and `SETTLE_TIMEOUT = 5.0` s - see `settle_arms`.
* `CARRY_EASE = 0.0035` m - see `engage_grasp`.
* `TaskBase.ROBOT_MODEL = 'robot'` - replaced by each section with its Gazebo model name.

**Functions**

* **`norm_ang(a)`** - wraps an angle into [-pi, pi] by adding or subtracting 2 pi. Unchanged
  from 6 DOF.
* **`_as_bool(v, default=True)`** - parses a config boolean. Accepts `false/no/0/off/''` and
  `true/yes/1/on` in any case, a real `bool`, or `None` (the default). Why: YAML read by a
  plain text parser hands back the string `'false'`, and `bool('false')` is `True`, so a
  cuboid declared `round: false` still curled its fingertips into its face. The harness caught
  it by reporting "round cross-section" for a cuboid (STORY §8; DESIGN.txt 23 Sep (2)). Used
  for `round`, `weld_rescue` and `autostart` (the 6-DOF node still used `bool()` for the last
  two).
* **`spin(node_cls, args=None)`** - the entry point every section's `main()` calls:
  `rclpy.init`, construct the node, `rclpy.spin`, then `destroy_node` and `try_shutdown`.
  `KeyboardInterrupt` and `ExternalShutdownException` end quietly; a `RuntimeError` is
  swallowed only if ROS has already shut down (Ctrl-C under `ros2 launch` makes
  `take_message()` raise "Unable to convert call argument") and re-raised otherwise. Replaces
  the 6-DOF `main()`, which caught only `KeyboardInterrupt` ("exit cleanly on Ctrl-C",
  DESIGN_7DOF.md 27 Sep round 2).
* **`class TaskBase(Node)`** - what every section's task node is made of.

  *Construction and configuration*

  - **`__init__()`** - creates the node and reads every shared parameter (listed above) into
    attributes, then creates the publishers and subscriptions. Initial state worth knowing:
    `last_cmd_l`/`last_cmd_r` start at `motion.TRAVEL_LEFT`/`TRAVEL_RIGHT` (the arms load
    parked, and these are the planner's seeds); `plan_finger_pos = 0.0` (open);
    `_plan = {}` ("not planned yet", so `move()` falls back to planning each leg);
    `plan_misses = 0`; `abnormal = []` and `phase = 'startup'` for the digest; `placed = {}`
    (world positions of objects this node has stood up); `pose_fix = None` and
    `heading_bias = 0.0`; `truth = {}`, `robot_truth = None`; `contact_at` all 0.0;
    `obj = {n: object_params(n)}`; `fixtures = fixture_params()`. `place_drop` is assigned
    here with a comment: it was once read and never assigned, because the patch that added it
    anchored on a default that did not match - the E22/E23 class, guarded by
    `test_the_node_assigns_every_attribute_it_reads`. The wrist-force subscriptions store
    `sqrt(fx^2 + fy^2 + fz^2)` directly in `wrist_force`; the `/scan` and `/grasp/<n>/state`
    callbacks are lambdas that store the message (the state lower-cased). New since 6 DOF: the
    robot's own ground-truth subscription, the fixtures, the planner seeds and plan, `placed`,
    `reach_max`, and the recentring parameters.
  - **`param(name, default)`** - a parameter's value, or `default` if it is unset or `None`.
    Replaces the 6-DOF closure `p()` inside `__init__`, so subclasses can read their own.
  - **`object_params(n)`** - the per-object keys every section reads: `length` (the grip
    separation is derived from it, not hand-tuned), `axis_yaw` (the axis in the WORLD frame, in
    radians; the grasp angle is this minus the measured heading, so heading drift cancels -
    E13), `close`, `half_width` (what the trip home must clear and the surface the fingers ease
    back to in suction), `round` (whether the distal phalanx curls), `cz` (centre height ABOVE
    its surface while lying), `surface_z` (the height of what it lies on: 0 for the floor, a
    shelf's top otherwise) and `mass`. Heights are measured from the surface, so nothing in the
    cycle assumes the floor (STORY §12). A section extends the dict via `super()`. At 6 DOF the
    dict was built inline in `__init__` with no `mass`, `half_width` or `surface_z`, so every
    `GRASP QUALITY` line used the 0.45 kg default whatever the object.
  - **`fixture_params()`** - the static world as `{name: (centre_xyz, yaw_rad, size_xyz)}` in
    the WORLD frame, read from `fixtures` and `<f>.centre/.size/.yaw`, written the way an SDF
    `<box>` is (centre, yaw, full size) so the config can be checked against the world file
    (`test_the_fixtures_are_the_world`). A single string is accepted as a one-name list. In
    reorient these are the two LiDAR reference walls; a shelf or table is declared the same
    way (added 28 September, STORY §12).
  - **`fixture_boxes(skip=())`** - every fixture except those in `skip`, as a planner box
    obstacle in the BASE frame at the current pose, via `motion.fixture_obstacles` with
    `_to_base` and `heading_now()`.
  - **`start()`** - launches `_safe_run()` on a daemon thread unless `autostart` is false (then
    logs `autostart=false: task idle`). Call it last in a section's `__init__`, after the section
    has read its own parameters, because the thread starts using them at once. At 6 DOF there
    were no subclasses and the thread was started inline at the end of `TaskNode.__init__`.

  *Callbacks, time and the log*

  - **`_on_odom(msg)`, `_on_js(msg)`** - store the odometry as `(x, y, yaw)` and the joint
    positions by name.
  - **`_on_robot_truth(msg)`** - stores the robot's Gazebo pose as `(x, y, heading)` in
    `robot_truth`. For checks only; nothing is aimed from it. Added on 27 September with the
    robot's PosePublisher, after the wall-constant fault (see `check_localisation`).
  - **`_on_truth(name, msg)`** - stores an object's Gazebo pose as `((x, y, z), (qx, qy, qz,
    qw))` in `truth[name]`: the ground truth behind every runtime check. Without it the node
    commanded a pose and assumed it happened, and a grasp on air was found only by watching the
    video.
  - **`_on_imu(msg)`** - base roll and pitch from the IMU, combined into one angle from level,
    `hypot(roll, pitch)` in degrees, in `base_tilt`. Tipping onto the casters is what "the
    robot lifted off" means, and either sign is the same fault.
  - **`_on_contact(key, msg)`** - stamps the wall-clock time at which a finger last reported a
    non-empty contact list. Why a stamp and not a boolean: the old flag self-cleared only if
    Gazebo published an empty message when contact ceased, and across every run every report
    read "2/2 touching", including a run where the right gripper was seen losing the object.
    The flag latched high after the first touch. A stamp is right either way (see `touching`).
  - **`_now()`** - simulation time in seconds from the node's clock once `/clock` is running,
    wall time before that (or if the clock read fails).
  - **`_sleep(dt)`** - waits `dt` seconds of SIMULATION time, polling every 20 ms at most.
    Why: every wait used to be on `time.time()` while the controllers ran on simulation time,
    on a laptop that simulates below real time, so each move was abandoned unfinished and the
    next began early - every flip segment gave up exactly at its trajectory time plus 5 s. This
    was almost certainly the long-standing E26 "arms do not converge" (STORY §11). Guarded by
    `test_every_wait_is_on_simulation_time`, which inspects `send_pair`, `settle_arms`,
    `grippers`, `set_grasp`, `check_stands` and `check_grip`.
  - **`log(s)`** - writes to the ROS logger and, if the line contains `***`, appends
    `(phase, line)` to `abnormal` for the digest.

  *The grippers*

  - **`_curl_for(closure)`** - the distal-phalanx curl for a finger closure command: 0 when
    open, `arm_commander.CURL_CLOSED` (0.637 rad) at `arm_commander.CLOSE_REF` (0.048), linear
    in between, so the tips sweep inward as the hand closes and finish wrapped under the
    object's equator - which the rigid plate cannot reach (STORY §3). Returns 0 whatever the
    closure when `curl_this_object` is false: a flat face does not narrow with depth, and
    curling drove the tip 16.1 mm into the box against the 2.0 mm intended, putting 19 N on its
    wrist and holding the pads off it (STORY §8; `test_the_curl_is_disabled_for_flat_sided_objects`).
  - **`grippers(val, settle=1.0, ramp=0.8, steps=16, straight=False)`** - commands both hands'
    fingers to `val`, RAMPED from the current mean finger position in 16 steps over 0.8 s of
    simulated time, with the curl following `_curl_for` at each step, then holds for `settle`
    s. Why ramped: the controller forwards the command straight through, so a 17 mm jump is an
    impulse no effort limit can soften - the jerk at every grasp and release (E5).
    `straight=True` ramps the curl to zero whatever the closure, so a hand opened only part way
    (pick-place's `motion.release_closure`) does not leave its tips under a round object's
    equator and lift it as the hand rises. New since 6 DOF: simulated-time waits and
    `straight`. The 6-DOF `grippers_side()`, which moved one hand's fingers for the handover,
    is gone: both hands now open together.

  *Ground-truth helpers*

  - **`_axis_vec(q)`** (static) - an object's long axis (its local +z) as a world vector, the
    third column of the rotation matrix of quaternion `(x, y, z, w)`.
  - **`_tilt_deg(name)`** - the angle between an object's axis and vertical, in degrees, from
    ground truth.
  - **`touching(sensor)`** - true if that finger reported contact within `CONTACT_FRESH_S`
    (0.4 s): touching now, not ever having touched.
  - **`hand_contact(side)`** - how many of one hand's two fingers are touching right now.
  - **`_obj_in_base(name)`** - the object's true centre in the BASE frame, converted with the
    wall fix `pose_fix`, or `None` without ground truth or a fix. The object is converted
    rather than the hands, so the hand positions stay exact from forward kinematics.
  - **`_obj_in_left_hand(name)`** - the object's centre in the LEFT HAND's own frame:
    `R^T (obj - p_left)` with `ik.fk` of the measured left-arm joints. Why a rotating frame: the
    first slip monitor compared the object's centre with the midpoint of the two grasp points
    in the base frame, but both grasp points sit `grip_dz` off the axis along the object's own
    up, so that offset turns with the object and shows as apparent movement
    `2 * grip_dz * sin(theta/2)` - 6.5 mm at 15 deg and 15.0 mm at 34.9 deg. It aborted every
    flip at 35 deg in both grasp modes, and a welded object reported 15.0 mm of "slip". A held
    object is stationary in the hand's frame, so what remains is slip (STORY §3;
    `test_slip_is_measured_in_a_frame_that_rotates_with_the_object`).

  *Runtime checks* - each logs one line and returns `True` when it passes or cannot measure

  - **`check_localisation(name, tol_mm=3.0, tol_deg=0.3)`** - compares the wall fix with the
    robot's ground-truth pose and logs dx, dy and heading error. Why: both LiDAR walls are 20 mm
    boxes centred at -0.46 m, so their faces are at -0.45, and `wall_ref` used 0.46 - every
    fix was 10 mm out in x and y, every grasp inherited it, and nothing could say so because
    everything was measured in that same frame. The harness's fake LiDAR scanned walls placed
    at the same constant, so localisation was only ever checked against itself (STORY §10).
    Logs a plain note if either the truth or the fix is missing.
  - **`overload()`** - the protective-stop test: returns a reason if the base tilt exceeds
    `tilt_abort_deg` (4 deg) or either wrist exceeds `force_abort_n` (30 N), else `None`. Why:
    a position controller drives to its command whatever is in the way, which is how the palm
    ended 18 mm inside an object, a finger 25 mm into the floor and an object pressed against a
    barrier, each time levering the base up off its wheels. Normal running is under about 5 N
    per wrist; about 56 N would tip the chassis. The thresholds are derived, not measured.
  - **`check_base_level(name, label='BASE CHECK')`** - logs the base tilt against
    `tilt_warn_deg` (1.5 deg): the lift-off fault as a number.
  - **`check_wrist_load(name, label='LOAD CHECK')`** - logs both wrist forces against
    `force_warn_n` (15 N). A grasp that holds shows a steady few newtons; pressing on the floor,
    a barrier or the object's top shows far more - the signature of every lift-off in the
    project.
  - **`check_grip(name, close)`** - after 0.4 s of simulated settling, reports per hand how many
    fingers touch and the stall: the largest amount by which a finger joint rests above its
    command. Commanded past the surface, a finger on the object stalls above the command; one
    reading almost exactly its command closed on air. The contact sensor leads and the stall
    (over 1 mm) cross-checks; a disagreement is flagged, because a touch without stall is too
    light to stop the finger and a stall without touch is a finger jammed on something else.
    Returns whether both hands have contact. Reported per hand because the failure that matters
    is one hand on the object and the other beside it.
  - **`check_lifted(name, want_z, tol=0.05)`** - is the object's true centre within 50 mm of
    the lift height, or is it still lying where it was?
  - **`check_yaw(name, want_world_deg, tol=10.0)`** - did the yaw leg turn the object, or did
    it slip in the grip? Compares the true axis direction with the wanted world angle, both
    folded to 0-180 deg. In reorient an axis error becomes final tilt one for one; in pick-place
    the object meets its shelf slot crosswise.
  - **`check_grasp_centring(name, psi, tol=0.004)`** - how far the object sits off the line
    between the pads, across the closing axis. Takes the midpoint of the two hands by forward
    kinematics, lifts it into the WORLD with the robot's ground-truth pose (else the wall fix,
    else odometry), and splits the object-minus-midpoint error into along the axis (harmless)
    and across it (decides whether both pads reach). Why: the log kept saying `left 1/2
    touching, right 1/2 touching` and Gazebo showed the same-side finger of each hand
    overlapping the bottle; the axis and reach checks cannot see a lateral offset. The flat
    pad's face sits 42 mm from the hand centre against a 45 mm radius, so the capture window
    is about ±3 mm. Its first version compared a base-frame midpoint with a world-frame object
    and put the box 185 mm off; measuring in the wall-fit frame, the next version, was blind to
    the 10 mm wall bias - hence ground truth first (DESIGN_7DOF.md 24 and 27 Sep).
  - **`friction_margin(name, label='GRASP QUALITY')`** - the friction budget, derived from the
    model rather than measured: normal force `2 x 6.0 + 2 x 1.5` = 15 N, friction
    `FRICTION_MU x 15` = 22.5 N, against the object's weight (4.41 N for the 0.45 kg bottle,
    5.1x; 4.91 N for the 0.50 kg box, 4.6x). Starred below 2.0x. A real cell verifies a grasp
    before trusting it with the part; this used to weld and assume.
  - **`check_both_hands_holding(name, label='BIMANUAL CHECK')`** - are both hands still on the
    object during the carry? Needs contact on both hands AND the right wrist carrying at least
    `MIN_LOAD_SHARE` of the total wrist load (share taken as 0 if the total is 0.5 N or less).
    Why both: the sensors were fitted and publishing but consulted only at the grasp and after
    release, so the right hand could leave the object unnoticed for a whole run; and counting
    contacts alone passed on "left 2/2 (6.1 N) | right 2/2 (1.7 N)", a hand touching while
    carrying 22%. When `contacts_are_filtered` is set (suction attached) it logs `BOTH HANDS
    HOLDING [<held object>]: not measurable in suction mode` and returns `True`: attaching
    pulls the object into the robot's tree, Gazebo stops reporting finger-object contacts, and
    a contact count taken there was what made an earlier version of this check vacuous
    (STORY §3, §5).
  - **`report_self_collision(name, deg)`** - does the left arm intersect itself at this point
    of the flip? Uses `collision.self_clearance(collision.arm_capsules(q, +1), optimistic=True)`
    on the measured left-arm joints (the `last_left_q` it would prefer is initialised to `None`
    and never assigned), and stars a negative optimistic bound. Why: `collision.py` once checked
    arm against arm, floor, base and mast but never an arm against itself, so the finger
    pressing on its own forearm went unseen while plainly visible on screen. It calls the ONE
    implementation in `collision.py` because computing it inline is how three wrong versions
    came to exist (STORY §8). The "known open fault, see DESIGN.txt" wording dates from 6 DOF,
    when the flip measured -21.4 mm at 90 deg (DESIGN.txt); at 7 DOF the planned flip measures
    about +2 mm (DESIGN_7DOF.md). Errors are logged as "not evaluated" rather than raised.
  - **`report_abnormal_digest(name)`** - prints every starred line recorded since the section's
    `cycle()` cleared the list, numbered and tagged `[step <phase>]`, with the stars stripped so
    the summary does not count every event twice.
  - **`report_clearance(name, legs, ql, qr, fingers, named, where)`** - logs, for each named
    obstacle, the closest the planned arms come to it, which arm and which leg: `CLEARANCE
    [name]: <obstacle> +N mm at the closest (<side> arm, <leg> leg)`, starred within 10 mm.
    `named` and `where` are passed to `collision.nearest_objects()`, which reports the real gap
    without the planner's margin. Printed every cycle so that when something is touched the log
    says what, by how much and where (added 27 September round 2, when an arm struck the box
    lying beside the bottle).
    - **`leg_of(i)`** (nested) - the name of the leg that waypoint index `i` belongs to, or `?`.

  *Grasp, slip and release*

  - **`capture_grasp_reference(name)`** - records the object's position in the left hand's
    frame immediately after the grasp, so slip is measured against the pose the grip achieved
    rather than the one commanded. Without a reference it logs `WARN [name] no grasp reference
    - slip cannot be measured`.
  - **`slip_mm(name)`** - how far the object has moved in the grip since the reference, in
    METRES despite the name, or `None` when it cannot be measured - which is reported as such,
    because a slip monitor that silently reads zero is worse than none.
  - **`check_slip(name, label='SLIP CHECK')`** - logs the slip against `slip_warn` (5 mm) and
    `slip_abort` (15 mm) and returns whether it is inside the abort limit. No section's cycle
    calls it at present; the live slip checking is done inside `send_pair`.
  - **`regrasp(name)`** - what a gripper does on slip: opens 6 mm (at most to `open_pos`),
    closes `regrasp_deeper` (4 mm) deeper than the current command (never below 0.010) - the
    fingers stall at the effort limit, so closing further raises the normal force up to that
    limit, and opening first lets the object reseat instead of being dragged - then re-captures
    the reference and returns whether it could.
  - **`engage_grasp(name)`** - takes hold, by the configured `grasp_mode`. Sets `holding` (which
    arms the slip monitor) and the object's current finger command. **Suction** (the default,
    and the mode that stood both objects up in Gazebo): logs the suction margin - two 30 mm
    cups at -60 kPa on the holding hand, `60 kPa x pi (0.015 m)^2 x 2` = 84.8 N, 19.2x for the
    bottle - sets `contacts_are_filtered` (never cleared afterwards), eases the fingers to
    `carry_closure()` BEFORE attaching, attaches (`set_grasp`), records the object in `welded`
    and captures the reference. Why the ease: `close` puts each pad 3 mm inside the surface on
    purpose, so the fingers stall on it (what `GRIP CHECK` measures, and what holds the object
    during the settle); once the cup attaches Gazebo stops computing finger contact and the
    fingers would sink to the full command and sit visibly 3 mm inside the object for the whole
    carry (DESIGN_7DOF.md 27 Sep; `test_the_suction_carry_keeps_the_fingers_out_of_the_object`).
    **Weld**: attaches the DetachableJoint as a rigid joint and captures the reference.
    **Friction**: logs that it holds by friction alone and captures the reference. Suction is
    honest about what the DetachableJoint models - a suction gripper genuinely is a detachable
    attachment - where the old weld mode stood in for a grasp the hardware could not achieve
    (DESIGN.txt 23 Sep). The carry ease is new since 6 DOF.
  - **`carry_closure(name)`** - the finger command just outside the surface for a suction
    carry: `close + CARRY_EASE` (3.5 mm), at most `open_pos`. With `close` 3 mm inside, that
    leaves the pad about 0.5 mm outside.
  - **`release_grasp(name)`** - lets go. Clears `holding`; in suction mode with the object
    attached the fingers squeeze back to `close` FIRST, while the cup still holds, so the
    moment it releases the object is gripped by all four fingers and the settle leg can carry
    it the last millimetres instead of dropping it; then detaches if it was attached (or, in
    weld mode, detaches anyway). The squeeze is new since 6 DOF.
  - **`weld_rescue_now(name, why)`** - last resort after a failed friction regrasp: engages the
    rigid joint so the object is not dropped, and says so in a starred line ("THIS RUN IS NOT A
    FRICTION-ONLY RESULT"). Does nothing unless `weld_rescue` is true, and it is false by
    default and in the config: a rescue converts a failed friction grasp into a reported pass
    and blinds the contact sensors (DESIGN.txt 23 Sep (2)).
  - **`set_grasp(name, attach, tries=6)`** - publishes `/grasp/<n>/attach` or `/detach` and
    waits up to 0.6 s of simulated time for `/grasp/<n>/state` to read `attached` or
    `detached`, up to six times; logs `WARN [name] grasp "<state>" not confirmed` and returns
    `False` if it never does. The state is the DetachableJoint's own, which is what the
    harness's fake robot was corrected to report (DESIGN_7DOF.md 24 Sep). Simulated time is
    new since 6 DOF.
  - **`release_all(name=None)`** - detaches the named object, or every object, with two tries
    each, and opens the hands; every step is wrapped so it is safe to call at any time. Why: a
    cycle that died holding an object used to leave it welded to the palm, and the next cycle
    grasped a second object with the first still attached.

  *Frames*

  - **`base_frame_yaw(world_yaw)`** - a world angle in the base frame, `world_yaw - heading`,
    using the wall-fix heading, else bias-corrected odometry. This is what stops the assumed
    grasp angle drifting as the base turns and slips (E13). It must be called with the heading
    the robot has when the hands are placed; computing `psi_pick` before the turn put the box's
    hands 53.3 deg across its axis (STORY §3; `test_the_grasp_frame_is_resolved_after_the_turn`).
  - **`heading_now()`** - the best heading available: the wall fix, else `odom - heading_bias`.
  - **`_to_base(wx, wy)`** - a world point in the base frame, `((x, y), heading)`, from the wall
    fix, else odometry and `heading_now()`. New in 7 DOF; overridden by navigate.
  - **`_to_world(bx, by)`** - the inverse: a base-frame point in the world, from the same pose.

  *Sending motion*

  - **`send_pair(tl, tr, extra_wait=5.0)`** - publishes the left and right trajectories and
    waits, in simulated time, until every joint is within `settle_tol` (0.08 rad) of its final
    value or until the longer trajectory's duration plus 5 s. Returns `True` on convergence,
    `False` otherwise, logging the three worst joints on a timeout. Inside the wait loop, every
    cycle:
    1. **Protective stop.** If `overload()` gives a reason, both arms are sent `hold()` at their
       present joints - ceasing to publish does not stop an arm, the controller keeps driving
       to the goal that was pressing on something. Then it depends on whether anything is
       attached: CARRYING, freeze - the object's pose is slaved to the palm, so moving is how
       it gets crushed or dropped; EMPTY-HANDED, retreat to the parked pose over 2.5 s, because
       on 2026-09-20 a freeze left both arms fully extended at r = 0.52 m and the base then
       turned with them out, sweeping the objects across the room. Returns `False`.
    2. **Slip-reactive control**, while `holding` is set. Past `slip_abort` (15 mm): records a
       slip event, logs `SLIP STOP`, holds both arms, and tries `regrasp()` up to
       `regrasp_attempts` times, logging `REGRASP HELD` and returning `False` when the slip is
       back inside the limit; if none holds, calls `weld_rescue_now()` and returns `False`. Past
       `slip_warn` (5 mm), once per call: records a warning, logs `SLIP WARNING` and pauses
       0.5 s so the grip can recover. Checked inside the wait because a grasp fails during a
       motion. `regrasp()` and `weld_rescue_now()` were once written and never called, so the
       first friction run reported "no weld rescue needed" when no rescue could have fired.

    Two things a reader should know about the recovery as written: the slip measured after
    `regrasp()` is against the reference `regrasp()` has just re-captured, so it reads close to
    zero and `REGRASP HELD` will almost always print - the pattern STORY §3 lists among the
    "checks that could not fail"; and although the comment says the caller re-issues the
    motion, no current caller does - each leg is sent once and the cycle goes on to the next.
    The 5 s grace is deliberate: cut to 2 s, phases quiet for twenty runs began reporting "arms
    did not converge". New since 6 DOF: simulated time and `motion.TRAVEL_*` for the retreat.
  - **`settle_arms(name, where='the grasp pose', tol=SETTLE_TOL, timeout=SETTLE_TIMEOUT)`** -
    waits, in simulated time, until every arm joint is within 0.004 rad of the last commanded
    leg's final value (`last_cmd_l/r`), for at most 5 s, stopping early if `overload()` fires;
    logs `ARMS SETTLED`. Called at the hover and at the grasp. Why: `send_pair` returns at
    0.08 rad, 34 mm of hand position at the shoulder's 0.43 m lever, and at gain 1.9 the arm is
    a 0.53 s first-order lag, so the first finger met the object while the hand was still
    travelling and pushed it - a lying bottle rolls - and the suction then froze that offset
    for the whole cycle. 0.004 rad is under 2 mm at the hand (DESIGN_7DOF.md 27 Sep;
    `test_the_arms_settle_before_the_fingers_close`). New in 7 DOF.
  - **`_wp_key(pair)`** (static) - a hashable key for a waypoint pair: both positions rounded to
    9 decimals plus the first column (the approach axis) of each rotation. Waypoints come from
    pure functions, so rebuilding a leg gives bit-identical numbers and finds its planned joints
    again; the rounding is belt and braces.
  - **`move(pairs, dt, t0=1.5)`** - plans and sends one leg. If a whole-cycle plan exists and
    contains every waypoint of the leg, the joints are looked up in it; otherwise (logging a
    `PLAN MISS` and counting it in `plan_misses` if a plan exists but lacks the leg) the leg is
    solved on its own by `arm_commander.pair_trajs`, SEEDED from `last_cmd_l/r` (where the arms
    already are), with the planning finger closure and both shoulder solutions allowed
    (`wide`) - a leg that starts or ends parked cannot be solved otherwise. Records the leg's
    final joints as the next seed and returns `send_pair()`'s result. Why: at 6 DOF this was one
    line, `send_pair(*ac.pair_trajs(pairs, dt, t0=1.5))`, planned from scratch per leg, so at a
    leg boundary the solver was free to take the other wrist branch - same hand pose,
    (q4+pi, -q5, q6+pi) - and Gazebo showed `right_j4 off 1.531` (87.7 deg) with the right hand
    spinning through the bottle it held (DESIGN_7DOF.md 24 Sep). The harness fails on any
    `PLAN MISS`.
  - **`travel_pose()`** - commands the parked joint vectors directly (2.0 s) and resets the
    planner seeds to them and the planning finger closure to open - it bypasses the planner, so
    the seed must follow or the next planned leg would be seeded from where the arms were
    before parking. In the stand-up the plan already ends parked, so this is a guarantee rather
    than a move.

  *The base: facing, localising, aiming, recentring*

  - **`face(azimuth, tol=None, max_turns=4)`** - rotates until the MEASURED heading matches
    `azimuth`, iterating up to four passes: relocalise, turn on odometry corrected by the bias
    (proportional 1.5 x error, capped at `rotate_speed`, with a floor of 0.10 rad/s that drops
    to 0.035 rad/s inside 0.05 rad so it creeps rather than hunts), stop, wait 0.4 s, relocalise
    with the commanded heading as the prior, and return `True` once the residual is under
    0.6 deg. Why a loop: the wall fit needs a prior good to about 50 deg to tell the walls apart,
    so one measure-then-turn servoes to a stale target and stops short - pick-place landed 14-20
    deg off that way (E19b). A failed fix no longer abandons the loop, which once left
    pick-place 23 deg off. Unchanged from 6 DOF apart from the simulated-time pause.
  - **`fit_pose(sc, prior)`** - one scan's pose fit, `(pose, info)`, via
    `wall_ref.pose_from_scan` with `wall_band`, `wall_max_rms` and the prior heading (else
    `odom - heading_bias`). The hook a section in a different world overrides (navigate's room),
    and nothing else - every fix goes through `relocalise()`, so facing, aiming, recentring and
    every check use whatever this measures (STORY §14). New in 7 DOF; at 6 DOF the call was
    inline in `relocalise`.
  - **`relocalise(tries=8, prior=None)`** - measures the true pose off the walls: up to eight
    fits of the latest scan, 0.25 s apart. On success sets `pose_fix`, updates
    `heading_bias = odom_heading - true_heading`, and logs the true pose, odometry's pose, the
    position and heading drift, and the beam count and rms. On failure DISCARDS `pose_fix` and
    logs `WARN no wall fix`. Why: the base turns to face each object and the wheels slip, so
    odometry drifts - about 29 deg over a run (E13, E14); the walls cannot drift. `prior` should
    be the heading just commanded, because the default is stale by the whole turn - measured
    once as a 61 deg prior error that locked onto the wrong wall. Discarding matters because a
    pose kept after a failed fit and reused after a 60 deg turn once aimed the arms behind the
    robot (E17). New since 6 DOF: the `fit_pose` hook and the logged position drift.
  - **`aim(azimuth, radius)`** - relocalises with `azimuth` as the prior, then converts the
    target at `radius` along `azimuth` in the world into the frame the base is actually in
    (`wall_ref.aim_target`), returning `((x, y), corrected)`. Without a fix it returns the
    nominal `(reach, 0)` and `corrected = False`, logged as a warning. Why measured: the base is
    only commanded to rotate, but slip that rotates also shifts. The flag is returned rather than
    swallowed, because silently falling back to the nominal point is how a measured-position
    design degrades into the open-loop one it replaced. New in 7 DOF: the radius is clamped to
    `reach_max` (pick-place configures 0.315 m), because a correction pushed far enough out
    makes the target unreachable and the cycle dies on IK - worse than placing a few mm short.
  - **`stop_base()`** - publishes a zero `Twist`.
  - **`drive(dist)`** - drives straight by `dist` metres at `drive_speed`, closed on the wall
    fix rather than odometry: relocalises (two tries) every loop and stops when the fix has
    moved `|dist| - 4 mm`, when the fix is lost, or after 12 s of simulated time; then stops
    and waits 0.3 s. Returns `False` only if there was no fix to start from. From the 6-DOF
    pick-place node.
  - **`averaged_fix(n=5, need=3)`** - the mean (x, y) over five wall fixes, or `None` if fewer
    than three succeed. One fix is good to a few millimetres, fine for deciding where the robot
    is but not for the direction of a correction of similar size, which is `atan2` of two noisy
    small numbers.
  - **`recentre()`** - drives the base back to the world origin if it has drifted: up to three
    passes of averaged fix, then nothing if within `position_deadband` (25 mm), else face the
    origin and drive the distance; finally relocalises and logs the residual. Why a base that is
    never commanded to translate moves: wheel slip that rotates also shifts, and the arm's aim
    correction absorbs only about 20 mm before a target passes the reach limit. The deadband and
    averaged direction answer E20, where recentring chased a 10-25 mm error whose direction was
    noise and spun the base to arbitrary headings.

  *Top level*

  - **`_safe_run()`** - runs `run()` and, on any exception, logs `task aborted: <exc>` as an
    error and stops the base.
  - **`return_home()`** - parks the arms, then `face(0.0)`, the heading the robot had when the
    world loaded; logs a warning and returns `False` if the heading cannot be confirmed. Arms
    first, then the turn: turning with the arms out is how the 2026-09-20 run swept its objects
    across the room. Why at all: the robot used to finish pointing at the last object (-55 deg
    for the box), so the run looked unfinished and two runs started from different places.
    Overridden by navigate.
  - **`before_cycles()`** - a hook, run once before the first object; does nothing here.
    Perceive's survey lives in it.
  - **`run_cycle(n)`** - one object's `cycle(n)`, guarded: logs `[n] IK failure: ...` for
    `ik.IKError` and `[n] FAILED: ...` for anything else, always stops the base, and calls
    `release_all(n)` unless the cycle returned `True` - a failed cycle must not carry an attached
    object into the next. Returns what the cycle returned. Split out of the 6-DOF run loop in
    7 DOF so navigate can wrap it.
  - **`cycles()`** - `{name: run_cycle(name)}` over `order`. The object-loop hook; navigate
    replaces it with its scan rounds (STORY §14).
  - **`run()`** - the whole task, as in "One run" above: wait for odometry and all joints,
    2 s, detach everything explicitly (`arm.xacro` sets `<suppress_initial_attach>`, E1, so
    this only states the intended start), open, park, `before_cycles()`, `cycles()`, release
    everything BEFORE turning (turning while holding would carry the object round), open,
    `return_home()`, `TASK COMPLETE`, `SLIP SUMMARY` (warnings, stops, worst slip, any weld
    rescue, or "no slip detected at any point"), 2 s, then publish `/verify/run`.

#### `flip_task.py` - `FlipTask`, the collaborative stand-up

The stand-up every section that stands objects up runs, shared by reorient, perceive and
navigate (group **flip**). Reorient finds an object from its config, perceive and navigate with
a camera; what happens once it is found is the same motion, so it is the same code. It came out
of reorient's `task_node.py` on 28 September as a pure refactor - the harness's entire output,
every node log line on the floor and on tables, was byte-identical before and after
(DESIGN_7DOF.md, "28 September, later"; STORY §13). Its `stand_up()` is the 6-DOF `cycle()`
without the finding, and without the handover.

**Parameters** (in addition to `TaskBase`'s): `flip_z` (`choreography.FLIP_Z` = 0.24 m, the
object's centre height for the rotation), `dt_grasp` (2.0 s per waypoint, empty-handed moves),
`dt_flip` (2.5 s per waypoint, loaded moves), `tilt_tol_deg` (8.0), `move_tol` (0.030 m),
`settle_recheck_s` (2.0 s), per object `<n>.upright_cz` (0.10 m). `flip_handover_deg` is read
only to say it is ignored.

* **`class FlipTask(TaskBase)`** - `TaskBase` plus the stand-up: the flip's parameters, its
  checks and the cycle.
  - **`__init__()`** - reads the parameters above. If `flip_handover_deg` is present in the
    config it logs that it is IGNORED because the flip is always fully bimanual to 90 deg. Why
    not simply obey it: the 6-DOF node wrote the configured angle into `ch.FLIP_HANDOVER`, while
    the switch that decided whether the handover ran was computed from the module's own value at
    import, so a config of 70 would have flipped to 70 and then skipped the handover, leaving a
    20 deg jump.
  - **`object_params(n)`** - the shared keys plus `upright_cz`, the centre height above the
    surface once standing (half the length).
  - **`check_flip_progress(name, commanded_deg)`** - part-way through the flip, is the object
    actually turning? Expected tilt from vertical is `90 - commanded`; compares the true tilt and
    logs `FLIP PROGRESS`, starred beyond `tilt_tol_deg`. Why: during the rotation the only
    instrument was the slip monitor, which measures the grip, so a failed flip reported one line
    - "axis 90.0 deg from vertical, NOT UPRIGHT" - which is also the pose it started in: it
    never turned, turned and came back, or was dropped at an unknown moment. Sampling makes it a
    sequence (STORY §5). Unchanged from 6 DOF.
  - **`check_upright(name, label='FLIP CHECK')`** - the section's central claim: is the axis
    within `tilt_tol_deg` (8 deg) of vertical? The tolerance was 20 deg while the grasp angle was
    assumed rather than measured, because axis error became tilt one for one (E13; catalogue,
    "Section B rebuilt").
  - **`check_stands(name, start_xy, settle=2.0)`** - upright at release AND after `settle`
    simulated seconds (`STAND CHECK (at release)`, `STAND CHECK (after settling)`), and not
    dragged: `DRIFT CHECK` compares the true position with `start_xy` against `move_tol`
    (30 mm). Why twice: a 0.24 m object on a 0.09 m base, aspect 2.7, can pass at the instant of
    release and topple a second later. Only the wait moved to simulated time since 6 DOF.
  - **`plan_cycle(name, legs, xy)`** - plans the WHOLE cycle, parked to parked, in one call,
    and stores it in `_plan` keyed by `_wp_key`, so that `move()` sends each leg from it.
    Builds the obstacle inputs with `choreography.plan_inputs()` from the object lying
    (`_object_capsules(name)`), the object standing where it lies (`standing_at` = `xy` in the
    world), every OTHER object the section knows (an object with no shapes - one not yet seen -
    is left out rather than handed on empty) and every fixture box; then calls
    `arm_commander.solve_pairs` over all waypoints seeded from `last_cmd_l/r`, with
    `pin_start=True`, `pin_end=(TRAVEL_LEFT, TRAVEL_RIGHT)` and the per-waypoint `wide` flags.
    Logs `PLAN: N waypoints solved as one continuous path, parked to parked` (92 for the
    config's objects), then the `CLEARANCE` report for each other object (all links, whole
    cycle), `<name> as it stands` (arm links, the leaving legs), `<name> on the way home` (all
    links, the home legs) and each fixture by its arms (the hands work on a surface by design).
    On a solver exception it logs `PLAN: whole-cycle plan failed (...)`, empties `_plan` and
    returns `False`, so each leg is planned as it is sent - allowed but reported, because a
    silent fallback would hide the divergence this exists to prevent. Why one plan: planning
    each leg alone let the solver take the other wrist branch at the boundary (179.8 deg
    measured, `right_j4 off 87.7 deg` in Gazebo); seeding each leg from the last fixed the
    branch but left -15.7 mm of self-collision because a leg tied to where the last one ended
    cannot reach what the flip needs; one plan measured 44.7 deg worst step and +2.0 mm
    (DESIGN_7DOF.md 24 Sep). The world was added on 27 September after the lower hand backed
    into the box lying beside the bottle (STORY §11), and the empty-model exclusion after an
    unseen object crashed navigate's stand-up (STORY §14). Guarded by
    `test_the_planner_is_given_the_world`.
  - **`stand_up(name, xy, psi_pick, start_xy, yaw_world_deg, note)`** - stands one object up
    where it lies, both hands on it from the grasp to its surface. `xy` is its centre and
    `psi_pick` its axis in the base frame, however the section found them; `start_xy` its true
    position before it is touched (for the drift check); `yaw_world_deg` the world angle its
    axis should have after the yaw leg; `note` the section's grasp-frame line. It sets the
    planning finger closure to `close`, builds the legs with `choreography.cycle_legs()` from the
    object's heights above `surface_z`, computes the flip height with
    `choreography.flip_height()`, calls `plan_cycle()`, logs the note, and runs steps 2/9 to 9/9
    as in the table under "One run", setting `phase` for each. The load-bearing choices, each
    with its history:
    - **2/9 the hover is its own leg**, and the arms settle there before descending: parked to
      hover is up to 76 deg of joint travel and used to run straight into the descent, so the
      hands came down still swinging into line (`right_j4 off 0.788`, DESIGN_7DOF.md 27 Sep
      round 2).
    - **a lagging descent is not an abort**: at gain 1.9 every phase misses its tolerance for a
      while, and what justified the 2026-09-19 abort was 4.02 deg of base tilt with fingers in
      the floor. So the gate is `overload()`: unsafe → log `ABORT: descend is unsafe`,
      `release_all`, park, return `False`; else log that it lagged and continue.
    - **3/9 close first, then attach** - attaching first freezes whatever gap exists and the
      grasp only looks like one (E3). The curl is set from `round` before closing (`JAW`), the
      grip is checked and centred, and `friction_margin` is logged before `engage_grasp`; a
      grasp not confirmed opens the hands, parks and returns `False`.
    - **5/9 yaw to the canonical axis before flipping**: the flip envelope is one-sided -
      axis lines above 90 deg are unreachable at the top of the rotation, because the upper
      wrist sits 95 mm along the object's axis - while the grasp is symmetric over ±20 deg, so
      the variability is absorbed here and the flip always runs in the verified frame.
    - **6/9 three segments** (`choreography.FLIP_SEGMENTS`) with `check_flip_progress` and
      `report_self_collision` after each; a segment that does not converge sets a warning but
      the flip continues. Three short moves also cut convergence errors from 0.621 rad to
      0.099 (STORY §5).
    - **7/9 both hands lower it.** This used to be the left alone: the right was sent to a
      parked pose at the first lowering waypoint with its fingers still closed round the bottom
      of the object, and on screen the set-down looked exactly like the old 70 deg handover.
      The lower hand is not trapped: stood up, its grasp point is 35 mm above the surface and
      its lowest plate 15 mm clear (STORY §10).
    - **8/9 release just above the surface**: lowering an attached object onto a rigid surface
      drives a rigid body into it and the reaction lifts the base, so the suction releases
      `place_drop` (10 mm) up, the fingers - squeezed again by `release_grasp` - guide it the
      last 10 mm, and only then do both hands open together (the reorient analogue of E12b).
      The object's world position goes into `placed`, so it is an obstacle to every later
      cycle.
    - **9/9 leave by a sequence safe whatever is around** - release, clear, retreat, withdraw,
      then the planned `park` leg; `travel_pose()` afterwards is a no-op kept as a guarantee.
      Then `DIGEST` and `[name] done`, and it returns `True`.

    A protective stop inside any leg other than the approach ends that leg only; `stand_up`
    goes on to the next leg.

#### `choreography.py` - the stand-up's waypoint legs

Pure geometry, no ROS: where both hands must be, waypoint by waypoint, from parked to parked.
Shared by reorient, perceive and navigate (group **flip**). A waypoint is a pair
`((p_left, R_left), (p_right, R_right))` in the base frame, `R`'s first column being the tool's
approach axis; every leg excludes its start pose, so legs chain without repeating a point.
`cycle_legs()` is the ONLY place the sequence is written down: `FlipTask.stand_up()` plans and
sends it leg by leg, and the offline suite and the harness validate the same list. Two copies
of the sequence - one the tests checked (`full_cycle`) and one the robot ran (`cycle()`) - is
the fault that let a removed handover keep running in Gazebo for a session (DESIGN_7DOF.md
24 Sep; `test_the_cycle_has_one_definition`).

What "bimanual" has to mean here, from the module docstring: both hands take hold of the lying
object, lift it, yaw it, rotate it 90 deg, lower it to the surface it lay on, and let go; there
is no point where one hand carries it while the other is parked. That was not true until
27 September, in two stages: at 6 DOF the flip handed over at 70 deg because the coaxial upright
pose made the arms collide, and at 7 DOF the set-down still parked the right hand and let the
left lower it alone (STORY §9, §10).

The parked pose, the planned transits and the grip geometry are in `motion.py` (shared with
pick-place) and are imported here: `TRAVEL_LEFT`, `TRAVEL_RIGHT`, `HOVER_DZ` (0.10), `GRIP_DZ`
(0.025), `END_CLEAR` (0.035), `TIP_PAST_GRASP` (0.062), `TIP_CLEAR` (0.060), `HAND_HALF_H`
(0.020), `HAND_GAP` (0.030), `PARK_SAMPLES` (8), `grip_half_separation`, `left_sign`,
`parked_pair`, `transit_waypoints`, and `rot_about`/`slerp` as `_rot_about`/`_slerp`. At
6 DOF `_rot_about`, `grip_half_separation`, `left_sign`, the travel pose, `HOVER_DZ` and
`GRIP_DZ` lived in this file.

**The cycle, as `cycle_legs()` builds it** (counts for the config's objects, which lie 15 deg off
the canonical axis):

| leg | waypoints | both hands | fingers planned | the handled object as an obstacle |
|---|---|---|---|---|
| `unpark` | 1 + 8 | parked → hover, straight in position, slerped in orientation | open | lying: all links |
| `approach` | 4 | hover → grasp, 0.10 m straight down | open | - |
| `lift` | 4 | grasp height → flip height | closed | - |
| `yaw` | ≥ 2 (4 here) | orbit the centre to the canonical axis | closed | - |
| `flip1`-`flip3` | 13 each | 30 deg of rotation each | closed | - |
| `lower` | 6 | flip height → 10 mm above the surface | closed | - |
| `settle` | 2 | the last 10 mm, suction released | closed | - |
| `release` | 4 | open; upper slides up off the top, lower up to clutter height | open | standing: arm links |
| `clear` | 4 | the lower hand backs out along its approach axis | open | standing: arm links |
| `retreat` | 4 | both rise | open | standing: arm links |
| `withdraw` | 4 | the upper hand slides along its fingers off the top | open | standing: all links |
| `park` | 8 | → parked, straight and slerped | open | standing: all links |

92 waypoints in all. Every leg also has every fixture (no margin) and every other known object
(the planner's default margin) as obstacles for all links; `unpark` and `park` are planned
`wide`, with the second shoulder solution the parked pose needs (STORY §11).

**Key constants**

* `FLIP_Z = 0.24` m - the object's centre height for the rotation, chosen by sweeping reach and
  height against the collision checker; `FLIP_REACH = 0.30` m - the station's base-frame x,
  used only by `left_ends_on_top`.
* `PLACE_DROP = 0.010` m - the suction is released this far above the surface (the node reads
  `place_drop`, same default).
* `LOWER_CLEAR = 0.08` m - how far the upper hand slides up off the top in `release`.
* `CLEAR_OUT = 0.15` m - the 6-DOF sideways withdrawal of the lower hand; nothing uses it now.
* `SAMPLES_PER_LEG = 4`, `FLIP_SAMPLES = 13` (per flip segment), `LOWER_SAMPLES = 6` (the
  set-down is about 110 mm, so about 18 mm a step), `RETREAT_RISE = 4`, `WITHDRAW_SAMPLES = 4`.
* `FLIP_DIR = -1.0` - the rotation sense that takes the LEFT hand up. Only `left_palm_link`
  carries the DetachableJoint, so the hand that holds must end on top; getting this backwards
  trapped the load-bearing hand under the object at 6 DOF.
* `FLIP_ANGLE = radians(90)` - the whole rotation, with both hands. Not a tunable: at 6 DOF it
  stopped at 70 because the coaxial pose put -11.4 mm between the arms and -19.6 mm of the
  holding arm inside its own forearm; the seventh axis routes the elbows round opposite sides
  of that column (STORY §5, §9). The `flip_handover_deg` knob is gone so it cannot be turned
  back down.
* `FLIP_SEGMENTS = 3` - the flip is sent in thirds so the real tilt can be sampled.
* `CANONICAL_AXIS = pi/2` - the base-frame axis every flip runs at (lateral, across the reach).
* `CLUTTER_H = 0.110 + 0.020 + 0.010` = 0.14 m - how high above the SURFACE the lower hand
  climbs before it moves sideways: the widest surveyed object, a 2 L soda bottle, is 110 mm
  across, the plates reach 20 mm below the grasp point, and 10 mm is spare (STORY §7).
  `CLUTTER_Z` is the same height on the floor.
* `RETREAT_UP = 0.140` m above the object's top, capped at `RETREAT_Z_MAX = 0.40` m (the arm's
  reach at this radius, so absolute); the lower hand rises to `RETREAT_RIGHT_H = 0.25` m above
  the surface (`RETREAT_RIGHT_Z` on the floor), staying `HAND_GAP` below the upper.
* `FLIP_CLEAR = 0.030` m - how far the turning object's lowest point stays above a raised
  surface (see `flip_height`).
* `CARRY_LEGS = ('lift', 'yaw', 'flip1', 'flip2', 'flip3', 'lower', 'settle')` - both hands
  hold the object; `LEAVE_LEGS = ('release', 'clear', 'retreat')` - just let go, still beside
  it; `HOME_LEGS = ('withdraw', 'park')` - on the way home, clear of it by construction. All
  three are asserted by the suite and the harness.

**Functions**

* **`_ends(centre, axis_angle, s, R_tool, theta=0.0, sign_left=None, grip_dz=None)`** - the two
  hand poses gripping the object's ends with the object rotated by `theta` about the horizontal
  axis perpendicular to its long axis. Each grasp point is `centre + Rt (±s * axis + grip_dz *
  up)` and each hand's rotation `Rt R_tool`. Two decisions carry the project's history.
  **The assignment is fixed, not sorted:** an earlier version gave the left hand whichever end
  had the larger y, re-decided at every `theta`; standing the object up puts both ends on one
  vertical line, the comparison tipped, and the arms swapped targets in one waypoint - a
  170 mm jump (E19). The left end is now chosen once by `left_sign(axis_angle)`. **The grasp
  point is `grip_dz` off the axis in the object's own frame, so the offset rotates with it:**
  the palm plate sits 0.027 m behind the grasp point, so gripping on the axis of a 90 mm object
  put the palm 18 mm inside it and the arm pressed until the base lifted (E6). With the offset
  the palm sits 63 mm from the axis both lying and standing, and one `close` value serves the
  whole cycle. `s` may be a `(left, right)` pair; a scalar means symmetric. `grip_dz` defaults to
  `GRIP_DZ` at call time so sweeps can vary it. Unchanged from 6 DOF.
* **`_leg(start, end, n=SAMPLES_PER_LEG)`** - `n` positions interpolated between two pairs,
  excluding the start, orientation held at the end pair's value (every leg built with it is a
  pure translation).
* **`approach_waypoints(centre_xy, cz, axis_angle, s, hover_dz=HOVER_DZ)`** - the hover
  `hover_dz` above the lying object's grasp pose, then four waypoints down onto its two ends,
  tool pointing down with the fingers along the axis (`ik.tool_down_fingers_along`). In
  `cycle_legs` the hover ends `unpark` and the rest is `approach`.
* **`lift_waypoints(centre_xy, cz, axis_angle, s, flip_z=FLIP_Z)`** - four waypoints lifting the
  still-horizontal object from the grasp height to the flip height.
* **`yaw_waypoints(centre_xy, psi_from, psi_to, s, flip_z=FLIP_Z, step=radians(4.0))`** - rotates
  the held object about the vertical from its picked axis to the canonical one, at most 4 deg a
  step and at least two steps, both hands orbiting its centre, with the left end pinned from
  `psi_from`. Why: a sweep showed the flip envelope is one-sided - axis lines from about 65 to
  90 deg work and nothing above 90 does, because at the top of the flip the upper wrist is
  (LG + grip_dz) = 95 mm along the axis, pulled toward the robot when cos(psi) > 0 and pushed
  away when cos(psi) < 0 (0.340 m against a 0.320 m limit). Choosing `FLIP_DIR` per object does
  not help, and no station fixed it; the grasp is symmetric over ±20 deg, so the variability is
  absorbed here (catalogue, "Section B rebuilt"). Unchanged from 6 DOF.
* **`flip_waypoints(centre_xy, axis_angle, s, flip_z=FLIP_Z, n=FLIP_SAMPLES, upto=None, frm=0.0)`**
  - the collaborative flip: 13 waypoints rotating the object from `frm` to `upto` (default the
  full `FLIP_ANGLE`) in the `FLIP_DIR` sense, both hands tracking position and full orientation
  - the motion that needs a spherical wrist on each arm. `frm` exists so the flip can be sent in
  segments with the real tilt sampled between them. At 6 DOF the default end was
  `FLIP_HANDOVER`.
* **`_upright(centre_xy, axis_angle, s, cz)`** - both hand poses on the standing object (rotated
  `FLIP_DIR * pi/2`) with its centre at height `cz`. New in 7 DOF, for the two-handed set-down.
* **`lower_waypoints(centre_xy, axis_angle, s, upright_cz, flip_z=FLIP_Z, n=LOWER_SAMPLES)`** -
  BOTH hands lower the upright object from the flip height to `upright_cz` (the caller passes
  `upright_cz + drop`). At 6 DOF this moved the left hand alone while the right waited at
  `parked_right`; the two hands now keep the same grasp span as in the flip, which the suite
  and the harness assert from grasp to release.
* **`settle_waypoints(centre_xy, axis_angle, s, upright_cz, drop=PLACE_DROP, n=2)`** - the last
  `drop` onto the surface with both hands, after the suction lets go: the object is held by
  friction alone, so it settles instead of being forced into the surface by a position
  controller. Two waypoints. At 6 DOF only the left hand moved.
* **`backout_distance(half_width)`** - how far the lower hand backs out for its fingertips to
  clear the object: `TIP_PAST_GRASP - (GRIP_DZ - half_width) + TIP_CLEAR` - 0.142 m for a 45 mm
  half-width. Derived, so a different object or finger changes it.
* **`release_waypoints(centre_xy, axis_angle, s, upright_cz, clear=LOWER_CLEAR, n=SAMPLES_PER_LEG,
  surface_z=0.0)`** - both hands, open, slide straight UP along the object: the upper one
  `clear` (80 mm) off the top; the lower one to `surface_z + CLUTTER_H`, but never within
  `HAND_GAP` plus both plates' half-heights of the upper hand, and never down. Neither moves
  sideways yet - the open fingers straddle the object across the closing axis, so they slide
  freely along it. Why: the Gazebo run of 2026-09-27 showed the lower hand backing out sideways
  at floor height into the box lying beside the bottle; knowing where the box is does not fix
  that in a room of scattered objects, so the hands leave by a sequence safe by construction
  and the planner checks it against whatever is known (the comment above `CLUTTER_H`;
  STORY §11). At 6 DOF this leg lifted the left hand 80 mm while the right stayed parked.
* **`clear_waypoints(centre_xy, axis_angle, s, upright_cz, half_width=0.045, n=SAMPLES_PER_LEG,
  surface_z=0.0)`** - from the end of `release`, the lower hand backs straight out along its own
  approach axis by `backout_distance(half_width)`; the upper hand stays. It is the only way the
  lower hand can leave: the upper one is directly above it, so lifting the lower would drive it
  into the upper. The 6-DOF function of the same name was different: it withdrew the right
  hand 150 mm sideways to `parked_right` at the 70 deg handover.
* **`_tool_at(axis_angle, theta)`** - the tool rotation at flip angle `theta`. Kept from the
  6-DOF retreat; nothing in the 7-DOF sections calls it.
* **`retreat_waypoints(centre_xy, axis_angle, s, upright_cz, half_width=0.045, surface_z=0.0)`** -
  from the end of `clear`, both hands rise with their wrists still rolled: the upper to
  `RETREAT_UP` above the object's top (`2 * upright_cz - surface_z`), at least 20 mm above where
  it is and at most `RETREAT_Z_MAX`; the lower to `RETREAT_RIGHT_H` above the surface, but not
  within `HAND_GAP` of the upper and never down. Four waypoints. At 6 DOF the equivalent,
  `retreat_to_travel_waypoints`, lifted the left hand alone before one joint-space jump home -
  a straight line in joint angles that knows nothing about the object and was what swept it.
* **`slide_off_distance(half_width)`** - how far the upper hand slides along its own fingers for
  the tips to end `TIP_CLEAR` past the object's far side:
  `max(0, GRIP_DZ + half_width + TIP_CLEAR - TIP_PAST_GRASP)` - 0.068 m for a 45 mm half-width.
* **`withdraw_waypoints(start, half_width=0.045)`** - from the end of `retreat`, the upper (left)
  hand slides ON along its approach axis by `slide_off_distance`, towards its own side; the
  lower stays. Why: after the retreat the upper hand's fingers still reach across the object's
  top, and the trip home turns both wrists at once, which swings a fingertip down across the
  top - harmless on the floor, 140 mm up, but on a 0.10 m table the retreat is capped by reach
  and the finger passed 4 mm from the bottle. Backing the hand out is impossible (its wrist is
  0.338 m from the shoulder against a 0.36 m reach). Measured: table bottle +4 → +21 mm, box
  +23 → +24 mm, floor +52 → +59 mm (STORY §12). New on 28 September.
* **`flip_height(surface_z, upright_cz, half_width, flip_z=FLIP_Z)`** - the object's centre
  height for the flip: `max(flip_z, surface_z + hypot(upright_cz, half_width) + FLIP_CLEAR)`.
  The station stays tied to the shoulder (0.24 m, where the arm works best) unless the surface is
  high enough that the turning object - which sweeps down by up to `hypot(half_length,
  half_width)` below its centre - would come within 30 mm of it. For the bottle: 0.24 m on the
  floor, 0.258 m on a 0.10 m table.
* **`cycle_legs(centre_xy, cz, upright_cz, psi_pick, s, flip_z=None, hover_dz=HOVER_DZ, drop=None,
  half_width=0.045, surface_z=0.0)`** - THE CYCLE, parked to parked, as `[(leg_name, waypoints),
  ...]` in execution order (the table above). `cz` and `upright_cz` arrive as heights above the
  surface and are made absolute here; the flip height comes from `flip_height()`; `psi_pick` is
  the object's axis in the base frame as it lies, and everything from `yaw` on runs at
  `CANONICAL_AXIS`. `unpark` starts AT the parked pose, so the plan can be pinned to it; the hover
  is the end of `unpark`, its own leg, so the arms can settle there; `park` ends parked. Every
  leg moves both arms. Guarded by `test_the_cycle_has_one_definition`,
  `test_every_height_is_measured_from_the_surface` and
  `test_the_cycle_plans_on_a_raised_surface`.
* **`full_cycle(centre_xy, cz, upright_cz, psi_pick, s, flip_z=None, drop=None, hover_dz=HOVER_DZ,
  surface_z=0.0)`** - every waypoint of `cycle_legs()` flattened. At 6 DOF it was a separate
  concatenation of phases - the offline copy that diverged from what the robot ran. Now derived
  from `cycle_legs`; nothing in the 7-DOF sections calls it.
* **`left_ends_on_top(axis_angle, s, flip_z=FLIP_Z)`** - true if, at the end of the flip at the
  `FLIP_REACH` station, the left (holding) hand is above the right. Asserted by the suite
  (`test_the_welded_hand_ends_up_on_top`): if it were false the load-bearing hand would be
  trapped under the object.
* **`is_continuous(pairs, max_step=0.12)`** - true if no hand moves more than 0.12 m between
  consecutive waypoints; a jump reads as a lurch in simulation. Kept from 6 DOF; the current
  suite checks steps with its own helper and a tighter 0.08 m bound
  (`test_path_is_continuous`).
* **`plan_inputs(legs, close, open_pos, lying, standing, others=(), fixtures=())`** - the one
  statement of what the planner must keep clear of, and when, from the leg names: per waypoint,
  the finger closure (`close` in `CARRY_LEGS`, else `open_pos` - the hands are open except while
  carrying, and the collision model must be given the hand's real shape), the `wide` flag
  (`unpark`, `park`) and the obstacle list - every fixture box with zero margin (a surface is
  where the hands are meant to go close, like the floor) and every other object for all links,
  throughout; the handled object lying for all links during `unpark` only (from the hover on the
  hands go onto it by design); the object standing for the arm links only during `LEAVE_LEGS`
  (the hands' paths are fixed to clear it) and for all links during `HOME_LEGS`. Positions come
  from wherever the caller has them - the config in reorient, the cameras in perceive and
  navigate. Added on 27 September, when the planner knew the arms, floor, base and mast but no
  objects (DESIGN_7DOF.md round 2).

#### `verify_node.py` - the end-of-run verification

A separate ROS node, `verify_node`, that grades the run from Gazebo's ground truth, independent
of anything the task node believes. Shared by reorient, perceive and navigate (group **flip**):
all three are judged by the same question. Section A asked "is the object on the shelf?", a
position question; standing objects up asks "is it UPRIGHT?", an orientation question - plus
"is it on its surface?" and "was it left where it started?", because standing an object up by
throwing it would satisfy an orientation-only test. It evaluates when the task node publishes
`/verify/run`, and again on Ctrl-C so an interrupted run still reports.

**Node interface**

* Subscribes: `/model/<n>/pose` (`PoseStamped`) for each object - the PRIMARY source, one
  PosePublisher topic per object at 20 Hz; `pose_topic` (`tf2_msgs/TFMessage`, default
  `/world/reorient/pose/info`, set by each launch file to `/world/<world>/pose/info`) - the
  fallback scene-broadcaster stream; `/verify/run` (`Empty`).
* Publishes nothing; the report goes to the log.
* Parameters: `tilt_tol_deg` (default 20; reorient's config 8), `move_tol` (default 0.10 m;
  config 0.030), `z_tol` (0.020 m), `objects` (default `['bottle', 'can', 'box']`; config
  `[bottle, box]`), `title` (default `'VERIFICATION'`; reorient `SECTION B VERIFICATION`),
  per object `<n>.surface_z` (0.0) and `<n>.upright_cz` (0.10), `pose_topic`.

Why two sources in separate dicts: the scene-broadcaster stream delivered zero messages on
every run recorded when the comment was written, even with a well-formed bridge spec, and before that the node listened on `/model_poses`, which nothing
published - the launch remap had no effect because `ros_gz_bridge` names its ROS side after the
Gazebo topic - so every section reported `NO POSE RECEIVED` and every `TASK COMPLETE: ok` was
unverified (E25). An earlier merge with a "do not overwrite" priority rule could freeze a stale
value, which two dicts cannot. The module docstring and one line of `report()` still say
`/model_poses`; that name is stale, the node no longer subscribes to it.

* **`axis_from_quat(x, y, z, w)`** - an object's long axis in world coordinates: every object
  model has its long axis along its local z, so this is the third column of the rotation
  matrix.
* **`_matches(frame, name)`** - does a TF frame belong to the model `name`? Accepts `name`,
  `name/...` and `name::...`, because Gazebo scopes entity names differently by version and by
  model or link pose; matching only the bare name silently dropped them all and looked exactly
  like a broken bridge.
* **`class VerifyNode(Node)`** - the verifier.
  - **`__init__()`** - reads the parameters, computes each object's expected standing height
    `surface_z + upright_cz` (on a shelf, an object that fell off and landed upright on the
    floor is a fail), creates the two pose subscriptions and the `/verify/run` subscription,
    starts a 12 s one-shot timer for `_first_check`, and logs which sources and objects it is
    armed for.
    - **`p(name, default)`** (nested) - a parameter's value, or the default if unset or `None`.
  - **`_on_model_pose(name, msg)`** - primary source: stores the pose in `seen_primary`, and the
    first (x, y) ever received as the object's start - before the robot has touched anything.
  - **`pose_of(name)`** - the best pose and its source label: primary if any, else fallback,
    else `(None, None)`.
  - **`_first_check()`** - after 12 s, cancels its timer and logs whether ground truth is
    arriving and from which source, or an error naming the commands to check
    (`ros2 topic list | grep -e model -e pose/info`, the Gazebo console for PosePublisher
    errors). A silent bridge used to be discovered only in the final report, after a whole run.
  - **`_on_poses(msg)`** - fallback source: for every transform in the TF message, records the
    child frame name (for diagnostics) and, for frames matching an object, stores the pose in
    `seen_fallback` and its first (x, y) as the start.
  - **`report()`** - the verification table. For each object: `tilt` = angle between its axis
    and vertical, folded to 0-90 deg; `drift` = horizontal distance from its first reported
    position; `height` = its centre z. PASS needs tilt ≤ `tilt_tol`, drift ≤ `move_tol` and
    `|z - expected| ≤ z_tol`; FAIL lists every reason. An object with no pose prints `NO POSE
    RECEIVED`, and then up to 12 of the frames actually received are listed - empty means the
    bridge is not running, non-empty means the name match is wrong. Ends with `RESULT: n/m
    objects standing upright`.
* **`main(args=None)`** - `rclpy.init`, spin; on `KeyboardInterrupt` or
  `ExternalShutdownException` it calls `report()` before shutting down; a `RuntimeError` at
  shutdown is swallowed as in `node_base.spin`.

Compared with the 6-DOF verifier: the start used to be computed from the config
(`reach * cos/sin(azimuth)`, `reach` defaulting to 0.26 m), which perceive cannot supply because
its config holds no object positions - that is the point of perceiving them - so the start is
now where Gazebo first reports the object, in every section. The surface-height check, the
`title` parameter and the shutdown handling are also new.

### From the 6-DOF task node to this layer

The 6-DOF reorient section kept everything in `reorient-new/src/reorient_behavior/
reorient_behavior/task_node.py` (one `TaskNode(Node)` of 1559 lines, `cycle()` inline) and
`choreography.py`. Its cycle, in the order it moved and with the step labels its log used, was the **one-handed
handover**:

```
1/7 face -> 2/7 descend -> 3/7 close, then weld -> 4/7 lift -> 4b/8 yaw-align
-> 5/8 both hands flip to FLIP_HANDOVER (70 deg in the config), in 3 segments
-> 6/8 the right hand opens (grippers_side), HANDOVER CHECK, and withdraws 150 mm
       along the axis to parked_right (clear_waypoints)
-> 7/8 the left hand alone completes the rotation (finish_flip_waypoints), ONE-HAND TORQUE
-> 8/8 the left alone lowers, releases above the floor, settles, opens, lifts 80 mm
-> 9/9 the left rises (retreat_to_travel_waypoints), then one joint-space jump to parked
```

The handover was not a choice: at 90 deg the object's two ends, and the hands on them, lie on
one vertical line 170 mm apart, and with the shoulders 240 mm apart and a mirrored elbow the
arms met (-11.4 mm arm-arm at 90 deg; STORY §5). Six DOF samples the elbow's circle at two
points and each fails somewhere; the seventh axis gives the whole circle (STORY §8, §9;
DESIGN_7DOF.md §1). What changed, function by function:

| 6-DOF | now | why |
|---|---|---|
| `TaskNode(Node)`, cycle inline | `TaskBase` → `FlipTask` → section `TaskNode` | one robot, one set of reflexes; a drifted copy is one working copy and one going stale (STORY §12, §13) |
| inner `p()`, inline object dict | `param()`, `object_params()` | subclasses read their own; heights from the surface; `mass` actually read |
| `time.time()` waits | `_now()`, `_sleep()` | E26: moves abandoned on a laptop that simulates below real time (STORY §11) |
| `move()` unseeded, per leg | whole-cycle `plan_cycle()` + lookup in `move()`, seeds, `PLAN MISS` | wrist-branch flip of 179.8 deg at leg boundaries (DESIGN_7DOF.md 24 Sep) |
| no settle before closing | `settle_arms()`, hover as its own leg | the first finger pushed a rolling bottle before the suction froze the offset (27 Sep) |
| fingers 3 mm inside a suction-held object | `carry_closure()`, squeeze in `release_grasp()` | visible penetration for the whole carry (27 Sep) |
| no robot ground truth | `_on_robot_truth()`, `check_localisation()` | the 10 mm wall-constant error, invisible in its own frame (STORY §10) |
| - | `check_grasp_centring()` | `1/2 touching` on both hands, a lateral offset nothing measured (24 Sep) |
| no objects or fixtures for the planner | `fixture_params()`, `fixture_boxes()`, `plan_inputs()`, `report_clearance()` | the lower hand backed into the box; an arm knocked the bottle (STORY §11, §12) |
| `grippers_side()` | deleted | both hands open together |
| `check_handover()` | deleted | no handover; its first version could not fail - the object was welded to the other hand (STORY §3) |
| `report_single_hand_torque()` | deleted | no single-handed phase |
| `ch.FLIP_HANDOVER` from `flip_handover_deg` | `FLIP_ANGLE` = 90 deg, fixed; the parameter is reported as ignored | a configurable angle that the handover switch did not follow |
| `parked_right`, `_withdrawn`, `_hold_left_move_right`, `_hold_right_move_left`, `finish_flip_waypoints` | deleted; `_upright()`, two-handed `lower_`/`settle_waypoints()` | the one-handed set-down looked like the handover on screen (STORY §10) |
| old `clear_waypoints` (withdraw at 70 deg), `release_waypoints` (left only) | new `release_`, `clear_`, `retreat_`, `withdraw_waypoints()`, `backout_distance()`, `slide_off_distance()` | a retreat safe whatever is around; the fingertip over a table-top object (STORY §11, §12) |
| `retreat_to_travel_waypoints` + joint-space `travel_pose()` jump home | `park` leg, planned, pinned to the parked joint vector | a joint-space jump knows nothing about the object; the solver could not even reach parked until the second shoulder solution (STORY §11) |
| `full_cycle()` tested, `cycle()` run | `cycle_legs()`, the only definition | the removed handover kept running in Gazebo for a session (DESIGN_7DOF.md 24 Sep) |
| no `recentre` in reorient | `stop_base()`, `drive()`, `averaged_fix()`, `recentre()` from pick-place | slip that rotates also shifts; E20's deadband and averaged direction |
| run loop inline, no release on failure | `before_cycles()`, `cycles()`, `run_cycle()` with `release_all()` | perceive's survey, navigate's scan rounds (STORY §14); no state carried into the next cycle |
| `main()` | `spin()` | clean exit on Ctrl-C under `ros2 launch` (27 Sep round 2) |
| `_rot_about`, `grip_half_separation`, `left_sign`, travel pose, `HOVER_DZ`, `GRIP_DZ` in `choreography.py` | `motion.py`, re-exported | one parked pose and one grip geometry, shared with pick-place |

The primitives carried over unchanged are `norm_ang`, `_as_bool`, `_on_odom`, `_on_js`, `log`,
`_curl_for`, `_on_truth`, `_axis_vec`, `_tilt_deg`, `_on_imu`, `overload`, `check_base_level`,
`check_wrist_load`, `_on_contact`, `touching`, `_obj_in_base`, `_obj_in_left_hand`,
`capture_grasp_reference`, `slip_mm`, `report_self_collision`, `report_abnormal_digest`,
`friction_margin`, `check_slip`, `regrasp`, `weld_rescue_now`, `hand_contact`,
`check_flip_progress`, `check_upright`, `release_all`, `base_frame_yaw` and `heading_now`, and
in `choreography.py` `_ends`, `_leg`, `_tool_at`, `approach_waypoints`, `lift_waypoints`,
`yaw_waypoints`, `left_ends_on_top` and `is_continuous`; the others changed as noted on their
bullets.

---

## Part 6 — Generation 3 — seeing and driving: the sense group, perceive-7dof and navigate-7dof

The fixed-base 7-DOF sections are told where each object is. This part is about the two that are
not told. `perceive-7dof` (section C) turns in place and finds each object with the workspace
camera. It decides whether the object needs standing up and, if it does, stands it up where it
lies. `navigate-7dof` (section D) does the whole job in a 5 m room:
1. it scans for the objects with the mast camera;
2. it drives to each lying one and parks where the stand-up works;
3. it stands the object up and backs away;
4. it scans again, until all three stand.

Both sections sit on the shared layers: the IK, the planner and `wall_ref` (Part 4), and `node_base`
and the stand-up in `flip_task` (Part 5). The seeing is a third shared group, `sense`, which comes
first here. The 6-DOF sections these two replace, `perceive-new` and `navigate-new`, are Part 3.
The tests are Part 8. Both READMEs, dated 28 Sep, say **not yet run in Gazebo**. Everything below
has been proven offline only, by each section's suite and its headless harness:
- perceive-7dof: 26 checks, harness 38/38;
- navigate-7dof: 42 checks, harness 166 checks over three rooms.

The task node is built in layers, and every layer but the last is shared:

```
TaskBase (node_base.py)  ->  FlipTask (flip_task.py)  ->  SenseTask (sense_task.py)
                                                            |-- perceive TaskNode (survey, decide)
                                                            `-- navigate TaskNode (scan, drive, park, rescan)
```

### The two cameras, and why every approach has a blind stretch

Most of the numbers in this part come from these two cameras. Both run the same model and fit
(`vision.py`), which does not assume which camera it is, how far away the object is, or how steeply
the camera looks down.

| camera | mounted (base_link) | image in → detections out | sees an object WHOLE | used by |
|---|---|---|---|---|
| mast | (−0.075, 0, 0.42) m, pitched 15° down, 69° field of view, 640×480, 15 Hz | `/camera` → `/targets_far` | from `FAR_MIN` = 1.0 m out with the arms in the look pose; trusted to `FAR_MAX` = 2.4 m | navigate: the scan and the look point |
| workspace | (0.05, 0, 0.62) m on a boom, pitched 71° down, same lens | `/workspace_cam` → `/targets` | a lying object inside `NEAR_MAX` = 0.45 m, a standing one inside `NEAR_STANDING_MAX` = 0.35 m | perceive: every look. navigate: staging and parking |

**Why the mast camera's near limit is 1.0 m.**
- The parked hands sit between the workspace camera and the objects (see `looking.py`), so every
  look first moves the arms to a **look pose**, hands spread wide.
- The hands then cross the bottom of the mast camera's image. Below row 330 (`far_v_max`) that
  image shows arm.
- An arm is not any object's colour, so a blob that an arm cuts does not touch the image edge. It
  just comes out short, and so does its fitted pose. So `detect()` refuses as CLIPPED any blob
  that reaches past row 330.
- With that cut-off, an object is whole in the mast image only from 1.0 m out.
  `test_the_camera_ranges_are_what_the_approach_uses` proves two things with the look-pose arms
  modelled. Every object is whole at 1.0 m, at bearings of −20°, 0° and +20°, lying at any axis or
  standing. And at 0.8 m it is not always whole, so the limit is not over-cautious.
- By the camera model, the row-330 ray meets the floor about 0.79 m from the base centre.
- Parking the arms instead would not help. The parked arms fill the middle of the mast camera's
  view (`test_the_look_pose_clears_the_mast_camera_above_far_v_max`), which is why the scan also
  looks with the arms out.

**Why the far limit is 2.4 m.** Past 2.4 m the margin between the lying and the standing fit gets
thin. The measured error is:
- under 5 mm and 2.5° out to 1.6 m;
- 11 mm and 5° at 2.2 m;
- 22 mm and 7° at 2.4 m.

These are from `test_the_mast_camera_measures_across_the_room`; the numbers are quoted in
`_far_tol()`.

**Why the workspace camera's limit is 0.45 m.** Its view ends there.
- A lying object is whole at 0.45 m and not always whole at 0.55 m.
- A standing object is whole at 0.35 m, and the tallest one is not whole at 0.42 m.

**The handover.** Between 0.45 m and 1.0 m neither camera sees the object whole. So a navigate
approach runs in four stages (`navigation.py`):

```
LOOK   stop LOOK_REACH = 1.15 m out, square to the object's side: the mast camera's last clear view
BLIND  drive to STAGE_REACH = 0.42 m on the LiDAR wall fix alone - 0.73 m without seeing it
STAGE  the workspace camera measures it precisely
PARK   the last 0.12 m to REACH = 0.30 m, then measure and correct until it is in the window
```

The same test fixes the margins:
- `FAR_MIN + 0.1 ≤ LOOK_REACH ≤ FAR_MAX`, so the look point is inside the far view;
- `REACH < STAGE_REACH ≤ NEAR_MAX − 0.02`, so staging is inside the near view;
- `NEAR_MAX < FAR_MIN`, so the blind stretch really exists.

A refused view is never measured from. If the workspace camera still cannot see the object whole
from 0.42 m, the robot drives 60 mm closer and looks again.

Driving blind is safe because the room localisation (`room_ref.py`) does not depend on the camera.
The harness's odometry is wrong by 3 % on turns and 2 % on distance, with sideways creep on top,
and across the three rooms it ends 128–231 mm out. The README records that, even so, every arrival
is within 1 mm by the wall fix, and every true park is within 1.2 mm of reach, 2.4 mm of the
centreline and 0.6° of square. STORY §14 gives the same result for one run: odometry 146 mm out by
the end, and every arrival from the walls within a few millimetres.

### The `sense` group — shared by perceive-7dof and navigate-7dof

These five files are shared byte for byte (the `sense` group in `SHARED_FILES.sha256`).
- `vision.py`: the camera model and the fit;
- `detect.py`: the image pipeline;
- `looking.py`: the look pose;
- `perception_node.py`: the ROS node;
- `sense_task.py`: the seeing half of a task node.

The source of truth is `perceive-7dof/src/perceive_behavior/perceive_behavior/`. Seeing moved out
of perceive's task node into `sense_task.py` when navigate needed it too. Perceive's harness output
was byte-identical before and after the move (perceive README). Two things came back from navigate:
- `detect()` refuses a blob that touches another object's blob from behind;
- `flip_task` no longer fails when an object has not been seen (Part 5).

md5 confirms that navigate's copies are identical to perceive's.

#### `vision.py` — the camera model and the silhouette fit

This module is ROS-free, so the suite can run it offline. It turns a blob outline into the **grasp
target contract** that the told sections read from their config: the centre (x, y) in `base_link`,
the axis angle, and whether the object is upright or lying. `detect.detect()` calls `fit()`. The
suite and the harness call `observe()`.

It replaces `perceive-new`'s `vision.measure()` (Part 3). That version took `cv2.minAreaRect` of
the blob and treated it as a flat rectangle at the object's mid-height. For a lying object that is
nearly right, since its silhouette really is close to a length × width rectangle. For a standing
one it is badly wrong. The workspace camera looks down at 71°, not straight down, so it sees the top
and the near side of a solid. A 0.24 m bottle seen 25° off vertical is a blob 1.7 times longer than
it is wide, pointing at the camera. The old code measured it as LYING, 59 mm too far away, with its
axis pointing straight at the robot, and then rejected it as ungraspable (STORY §13).

So nothing here assumes a shape for the blob. For each hypothesis (lying at some axis, or standing):
1. the object's true silhouette is predicted by projecting the solid through the camera;
2. its pose is fitted until the predicted silhouette lands on the observed one;
3. the hypothesis whose silhouette then also matches in size wins.

A blob is described by its **area moments**, not by a minimum-area rectangle. A standing cylinder
seen at an angle is a rounded "stadium". Its minimum rectangle flips between orientations under a
single pixel of quantisation, and its centre moves 13 px when it does. Moments are smooth for any
shape. They are computed the same way for the observed outline and the predicted one, so the node
never depends on cv2's version-dependent `minAreaRect` angle convention.

The README gives the offline result: error 0.1–0.7 mm and 0.2°, with the right resting state
winning by 17–130 px.

**Conventions.**
- Gazebo's camera frame is +x along the optical axis, +y to the left, +z up.
- Image u increases to the right, along −y. Image v increases downward, along −z.
- The camera link is the base frame pitched about +y, so a positive pitch tips the axis down.

- **`class CameraModel(position, pitch, fx, fy, cu, cv, width=640, height=480)`** — a pinhole camera
  fixed to the base and pitched down about +y. It carries the image size, so it can tell whether a
  projection is inside the frame. The 6-DOF model had no image size.
  - **`__init__(...)`** — stores the pose, the pitch, the intrinsics and the image size.
  - **`from_fov(position, pitch, horizontal_fov, width, height)`** (classmethod) — builds the camera
    from the SDF's `<horizontal_fov>`.
    - It sets fx = width / (2 tan(fov/2)) and **fy = fx**, with the principal point at the image
      centre. Gazebo derives both focal lengths from the horizontal field of view, so computing fy
      from the height would give a different camera from the one being simulated.
    - For 640 px and 1.204 rad, fx ≈ 465.7 px.
  - **`ray(u, v)`** — the ray through a pixel, in base coordinates. The camera-frame direction
    (1, −(u−cu)/fx, −(v−cv)/fy) is rotated by the pitch about +y.
  - **`to_plane(u, v, plane_z)`** — where that ray meets the horizontal plane z = plane_z. `None` if
    the ray does not point downward.
  - **`to_pixel(point)`** — projects a base-frame point to pixels; the inverse of `to_plane`. `None`
    for a point at or behind the image plane.
  - **`in_frame(px, margin=2.0)`** — whether a pixel is inside the image, at least `margin` px from
    its edge.
  - **`metres_per_pixel(plane_z)`** — the scale on a plane, from a 10 px step at the image centre;
    for sanity checks and error budgets. It is about 1.4 mm/px on the floor for the workspace
    camera.
- **`convex_hull(points)`** — the 2-D convex hull, counter-clockwise, by Andrew's monotone chain.
  Duplicate points are removed first, and two or fewer points come back as they are.
  - **`cross(o, a, b)`** (nested) — the z of the cross product (a−o) × (b−o), used to test the turn
    direction.
- **`moments(points)`** — the area moments of the points' convex hull:
  `(u, v, spread_long, spread_short, deg)`.
  - The centroid and the second central moments come from the standard polygon (Green's theorem)
    sums.
  - The two spreads are the square roots of the covariance's eigenvalues. For a rectangle they are
    side/√12, for an ellipse semi-axis/2.
  - The principal direction is ½·atan2(2sxy, sxx − syy), in degrees, folded to [0, 180).
  - A hull of fewer than 3 points returns its mean and zeros.
- **`_frame(axis_angle, upright)`** — orthonormal (along, across, third) axes of the object.
  - Lying: along its axis in the horizontal plane, with a cuboid's flat face down.
  - Standing: along +z. `axis_angle` is then a cuboid's face yaw, which does not matter for a round
    object.
- **`outline_points(centre, axis_angle, upright, length, half_width, round_, n=32)`** — 3-D points
  whose projections have the object's silhouette as their convex hull. A convex solid's silhouette
  is the convex hull of its projected outline, so a cylinder needs its two end circles (n points
  each) and a cuboid its eight corners. The cuboid is square in section, with `half_width` in both
  cross directions.
- **`silhouette(camera, centre, axis_angle, upright, length, half_width, round_)`** — projects the
  outline and takes its hull. Returns `(hull pixels, fully in frame?)`, or `None` if any point is
  behind the camera.
- **`centre_height(surface_z, upright, length, half_width)`** — the object's centre height:
  `surface_z` + length/2 standing, or + half_width lying. Heights are measured from the surface,
  as everywhere in generation 3 (STORY §12).
- **`_solve(J, r)`** — one least-squares step of a small Gauss-Newton: it solves the normal
  equations (JᵀJ)dx = −Jᵀr. It adds 1e-9 to the diagonal and uses Gaussian elimination with
  partial pivoting, for at most 3 unknowns. A singular system returns a zero step.
- **`_angle_px(a_deg, b_deg, spread)`** — the difference of two line directions, folded to ±90°,
  turned into a pixel displacement at two spreads out along the axis. An angle residual then
  weighs the same as a centroid residual.
- **`fit(outline, length, half_width, round_, camera, surface_z=0.0, iters=10)`** — turns an
  observed blob outline (any order; only its convex hull matters) into the contract.
  - First the observed moments (uc, vc, lo, sh, ang) are computed.
  - **Lying:** the axis is the principal direction. The start axis is found by projecting two
    points, 20 px either side of the centroid along that direction, onto the lying plane.
  - **Standing, round:** a cylinder has no direction to find, so it is fitted once at yaw 0.
  - **Standing, cuboid:** the face yaw cannot be read from the principal direction, because every
    standing silhouette is stretched radially, towards the camera.
    - The yaw is searched over a quarter turn, since a square section repeats every 90°. The coarse
      search runs 0° to 75° in 15° steps.
    - A golden-section search (12 iterations) then runs over ±7.5° round the best coarse yaw.
    - The better of the coarse best and the fine result is kept.
  - The candidate with the lowest score wins. `alt_px` is the best score of the other resting state
    (infinite if none): a small `fit_px` and a large `alt_px` mean a confident decision.
  - It returns `found`, `x`, `y` (m, base frame), `axis`, `upright`, `fit_px`, `alt_px` and `cz`.
    `axis` is the long axis lying, or a standing cuboid's face yaw, wrapped by `remainder` to
    [−π/2, π/2]. `cz` is the centre height used. If no hypothesis can be fitted, it returns
    `{'found': False}`.
  - **`pose(upright, a0)`** (nested) — fits one hypothesis and scores it.
    - The centre height comes from the surface. (x, y) starts where the ray through the observed
      centroid meets that plane.
    - Gauss-Newton runs for up to `iters` steps. The Jacobian is by forward differences of 1e-3 m
      and 1e-3 rad, and the loop stops when a step is under 1e-7.
    - Standing, only (x, y) is free. Lying, the axis is free too.
    - Score = 2·(|Δspread_long| + |Δspread_short|) + Σ|residual|, in px. The spreads are about a
      third of the silhouette's sides, so ×2 puts the size mismatch in units comparable with the
      blob's size.
    - It returns `(score, upright, x, y, a, cz)`, or `None` if the predicted silhouette leaves the
      camera.
  - **`residual(x_, y_, a_)`** (nested) — predicts the silhouette at a trial pose. It returns the
    centroid mismatch (u, v) plus, when lying, the principal-direction mismatch in px (via
    `_angle_px`), together with the predicted spreads.
- **`observe(camera, centre, axis_angle, upright, length, half_width, round_, quantise=True)`** — a
  synthetic observation of a known pose, for the suite and the harness. The silhouette is projected
  from the solid and snapped to whole pixels, as a real contour is. Returns
  `(outline_pixels, fully_in_frame)`, or `None` if the object is not in front of the camera.
  - STORY §13's lesson: a test that generates its input from the model it is testing can only ever
    agree with it. perceive-new's suite made its inputs from the same flat rectangle its code
    assumed. So the suite also runs the whole pipeline on ray-cast images (Part 8), not only on
    `observe()`.

#### `detect.py` — colour blobs to detections

This module is the image-processing half of perception, and it is ROS-free. The node only moves
messages; everything that can go wrong lives here and in `vision.py`, where the suite can feed it a
synthetic image instead of Gazebo.

The first version kept this code inside the node, where nothing could test it. It read a key it
never loaded, so the node died on the first frame that contained an object, and the task reported
every object as NOT SEEN (STORY §13). That is the same class of fault as E22: a value read that
was never set.

- **`object_specs(names, param)`** — builds each object's colour window and model from the node's
  parameters. **Every key the measurement needs is loaded here**, and
  `test_the_perception_node_loads_every_key_it_uses` checks that this function reads everything
  `detect()` uses.
  - Per object it reads `hsv_lo` and `hsv_hi` as uint8 arrays. An object without both is skipped.
  - It also reads `length` (default 0.20), `half_width` (0.045), `surface_z` (0.0) and `round`
    (default true). For `round`, the strings "false", "0" and "no" mean false.
- **Key constants.**
  - `KERNEL`: a 7×7 elliptical element for the morphological close.
  - `TOUCH`: a 9×9 elliptical element that sets how near another object's blob counts as touching.
    The one or two antialiased pixels at a boundary belong to neither colour window, and this
    reaches across them.
- **`detect(img, encoding, specs, camera, min_area=250, edge=3, v_max=None)`** — finds every
  configured object in one image and returns `{name: detection}`. A detection is `fit()`'s dict
  plus `area_px`, `touching`, `clipped` and `behind`. An object not in view is `{'found': False}`.
  1. Convert to HSV (from RGB or BGR, by `encoding`). Threshold each object's window, then run a
     morphological close twice with `KERNEL`. Shading can split a blob, and the largest fragment
     would then misreport both the centre and the axis.
  2. Take the largest external contour, with every boundary point kept (`CHAIN_APPROX_NONE`). It
     must cover at least `min_area` px.
  3. **CLIPPED at the edge.** Any contour point within `edge` = 3 px of the left, top or right edge
     marks the blob clipped. So does one past the bottom limit: row h−1−edge, or
     min(h−1, v_max)−edge when `v_max` is given. Part of the object is then out of view, so its
     silhouette, and its fitted pose, is not the whole object's.
     - **`v_max`** is the lowest row in which the camera sees the world. On the mast camera, with
       the arms in the look pose, it is row 330. An arm cuts a blob short without touching the
       edge, so a blob past `v_max` is clipped exactly as an edge blob is.
       (`test_a_blob_into_the_arm_band_is_clipped`)
  4. **Touching.** The filled blob is dilated with `TOUCH` and tested against every other object's
     mask. The names it overlaps are listed in `touching`.
  5. Fit the blob with `vision.fit()`, and record its **foot**, the lowest pixel row it reaches.
  6. **Behind.** Seen across a room, one object can stand partly behind another. The part that
     shows then fits to a pose nowhere near the object: a standing box behind a bottle measured
     288 mm out (STORY §14). The edge of the hidden part is the other object's outline, so the two
     blobs touch.
     - On one floor, seen from above, the nearer object reaches lower in the image, and anything
       hidden behind it is hidden above its foot.
     - So a blob is `behind` any touching object whose foot is not at least 2 px higher than its
       own. It is also behind a touching colour that produced no accepted blob of its own.
     - `behind` blobs are clipped. When two feet are too close to call, both are refused; the one
       in front is kept, whole.
       (`test_an_object_partly_behind_another_is_refused_and_the_front_one_kept`)

#### `looking.py` — the look pose

This file holds three constants and no functions. It is ROS-free, so the suite can check that the
pose clears the camera's view. `sense_task` imports it.

**Why it exists.** Parked, the hands sit at (0.16, ±0.06, 0.40), squarely between the workspace
camera and the near half of the workspace. A lying object in front loses an end behind the left hand
in the image, and its silhouette fit is 7 mm out. No camera position avoids this, because from
anywhere above, the parked hands are in the way. The perceive README takes this as the likely
reason why the old 6-DOF run measured lying objects "at half their length".

So the arms move to LOOK: the hands spread to (0.14, ±0.24, 0.32), tool down. The pose was chosen
by search:
- every sight line from the camera to every object at radius 0.27–0.33 m and bearing ±8°, lying at
  60–120° or standing, clears both arms by 41 mm;
- the arms clear each other by 178 mm, and the base and mast by 19 mm;
- no joint moves more than about 45° from parked, so the move is a short joint-space line that can
  be checked in full;
- it reaches out further than parked, so the base never turns in it;
- the same pose clears the mast camera's view above image row 330.

- **Key constants.**
  - `LOOK_LEFT = [0.1693, −1.9302, 0.7053, 1.9552, 0.2313, 1.4678, −1.5382]` and
    `LOOK_RIGHT = [−0.1693, −1.9302, −0.7053, 1.9552, −0.2313, 1.4678, −1.6034]`: the seven joint
    angles (rad) of each arm.
  - `LOOK_SAMPLES = 8`: the points on the joint-space line between parked and look.
  - The checks are `test_the_parked_arms_hide_the_view_and_the_look_pose_does_not` and
    `test_the_look_move_is_clear` (Part 8).

#### `perception_node.py` — the cameras to `/targets` and `/targets_far`

This ROS node runs `detect()` on every image from each configured camera and publishes the
result as JSON: `{"stamp": <image time, s>, "objects": {name: detection}}`.
- The workspace camera always goes to `/targets`.
- The mast camera goes to `/targets_far`, but only where a section sets `far_camera: true`, which
  only navigate does.

The stamp is the image's own time, from the simulation clock. The task can then refuse any frame
taken before the base stopped turning, since a pose measured mid-turn is a pose in a frame that no
longer exists.

**What it replaced.** perceive-new's node read `lying_cz` and `upright_cz` for each object and
never loaded them. The first image with an object in it raised `KeyError`. The exception left
`rclpy.spin()`, the node died, and `/targets` was never published again. The task timed out on
every object and logged it as NOT SEEN, although the camera was working all along. Three things
changed:
- every key is now loaded in `detect.object_specs()`, and a test checks it;
- one bad frame is logged and skipped rather than being fatal;
- the measurement itself was rebuilt (`vision.py`).

**Subscribes to:**
- `/workspace_cam` (Image) and `/workspace_cam_info` (CameraInfo);
- `/camera` and `/camera_info`, if `far_camera` is set.

**Publishes:** `/targets`, and `/targets_far` if `far_camera` is set (std_msgs/String).

**Parameters:**
- `objects`, and per object `hsv_lo`, `hsv_hi`, `length`, `half_width`, `round` and `surface_z`;
- the workspace camera: `cam_x`, `cam_y`, `cam_z`, `cam_pitch`, `horizontal_fov`, `image_width`,
  `image_height` and `min_area`;
- `far_camera`;
- the mast camera: `far_cam_x`, `far_cam_y`, `far_cam_z`, `far_cam_pitch`, `far_horizontal_fov`,
  `far_image_width`, `far_image_height`, `far_min_area` (default 120) and `far_v_max` (default 479,
  which means no cut-off).

The camera parameters must match `mast_sensors.xacro`, and a test reads both.

- **`class _Stream(label, camera, min_area, v_max, pub)`** — one camera's state: its label, its
  `CameraModel`, its detection settings, its output publisher, a frame counter and an
  `info_checked` flag.
  - **`__init__(...)`** — stores them. `frames` starts at 0 and `info_checked` at False.
- **`class PerceptionNode(Node)`** — node name `perception_node`, with parameters declared
  automatically from the overrides.
  - **`__init__()`** — reads the object specs and builds the workspace `CameraModel` with
    `from_fov` and its stream. When `far_camera` is "true", "1" or "yes", it adds the mast stream,
    with `min_area` = `far_min_area` and `v_max` = `far_v_max`. It then logs
    `perception up (workspace camera[, mast camera]), objects: ...`.
    - **`p(name, default)`** (nested) — a parameter's value, or the default if it is unset or
      missing.
  - **`_stream(label, camera, min_area, v_max, image_topic, info_topic, out_topic)`** — creates the
    output publisher, and the image and camera-info subscriptions bound to this stream (queue 5).
    It returns the `_Stream`.
  - **`on_info(msg, st)`** — takes Gazebo's intrinsics.
    - A message with k[0] ≤ 1 (not yet filled in) is ignored.
    - On the first real message it warns if fx differs by more than 1 % from the configured value,
      or if the image size differs.
    - Every message then overwrites fx, fy, cu, cv, the width and the height, so the camera the
      node measures with is the one Gazebo renders.
  - **`on_image(msg, st)`** — handles one frame.
    - Only `rgb8` and `bgr8` are accepted; any other encoding gives a throttled warning.
    - The stamp is converted to seconds, the buffer reshaped, and `detect()` run with the stream's
      `min_area` and `v_max`.
    - **Any exception is logged (throttled to 5 s) and the frame skipped.** One bad frame must not
      kill perception, which is how the node died last time.
    - The first frame logs `first frame processed (<label>): bottle seen, ...` (or `not in view`).
    - The JSON is published.
- **`main(args=None)`** — init, spin, and shut down cleanly. `KeyboardInterrupt` and
  `ExternalShutdownException` are swallowed. A `RuntimeError` is swallowed only once ROS has
  already shut down, since Ctrl-C under `ros2 launch` can interrupt a take.

#### `sense_task.py` — the seeing half of a task node

`SenseTask` is a `FlipTask` (Part 5) with eyes. Every object it sees lying it can stand up with the
shared stand-up. A section subclasses it and provides `cycle(name)`. Perceive looks from a fixed
base, and navigate looks from wherever it has driven to. What looking is stays the same in both:
- the arms move out of the view;
- a median is taken of fresh frames;
- the pose is placed in the world;
- the world model is built from what was seen;
- the result is checked against ground truth.

Since looking is the same, it is the same code.

`sense_task` also supplies `_object_capsules()`, the world-model hook that `flip_task` requires.

The docstring's summary of the two cameras:
- `near`, the workspace camera, is precise, and blind beyond 0.65 m;
- `far`, the mast camera, sees across the room, and loses an object once it is closer than about
  1 m, where the look-pose arms fill the bottom of its image.

**Subscribes to** `/targets` and `/targets_far`, both always; in perceive `/targets_far` never
arrives.

**Parameters:** `sense_frames` (5), `sense_timeout` (8.0 simulated s), `max_axis_dev_deg` (20),
`square_on_deg` (1.0), `reach_window` (0.03 m) and `dt_look` (1.0 s).

- **Key constants.**
  - `CAMERAS = {'near': '/targets', 'far': '/targets_far'}`.
  - `LOOK_LEFT`, `LOOK_RIGHT` and `LOOK_SAMPLES`, imported from `looking.py`.
- **`_fold(axis)`** — an axis is a line, so its angle is folded to [0, π).
- **`_median(got)`** — the median of several detections of one object.
  - x and y are sorted separately and the middle taken (the upper middle for an even count).
  - For the axis, a line's angle, each detection is unwrapped about the latest one by `remainder`
    modulo π, and the median of those is taken.
  - `upright` is a strict majority vote.
  - It also returns `frames`, and `spread`: the furthest any detection lies from the median point.
  - `fit_px` and `alt_px` come from the latest detection.
- **`class SenseTask(FlipTask)`** — FlipTask plus the cameras, the look pose, and the world as it was
  seen.
  - **`__init__()`** — reads the parameters above. `max_axis_dev` is the stand-up's grasp envelope,
    ±20° of tangential, measured by sweep. It creates `detections` (per camera, a list of
    `(stamp, objects)`, newest last) and `seen` (name → (world x, world y, world axis, upright)),
    and subscribes to both topics.
    - The stand-up was verified at one geometry. `square_on` is the threshold beyond which the base
      turns square-on to an object, so the stand-up runs at that geometry.
  - **`_on_targets(msg, camera='near')`** — parses the JSON and appends `(stamp, objects)`. A
    malformed message is dropped. Only the last 60 messages are kept, which is 4 s at the cameras'
    15 Hz.
  - **`sense(name, after, camera='near')`** — returns a median of fresh detections of one object,
    or `None`.
    - A frame counts only if it is stamped at or after `after` (simulation time) and the object is
      found and **not clipped**.
    - It waits (a simulated `sense_timeout`, polling every 0.1 s) until `sense_frames` such frames
      exist, then takes the median of the last `sense_frames`.
    - Why the stamp: a pose measured before the base stopped, or before the arms were out of view,
      is a pose of a scene that no longer exists.
    - perceive-new's `sense()` took one reading, fresh by wall clock within 0.6 s (Part 3).
  - **`sense_all(after, camera='near')`** — every object in one fresh set of frames, as
    `{name: median}` for those seen whole.
    - This is for a survey or a scan, where most objects are not in view at all. Waiting for each
      one's frames in turn, as `sense` does, would sit out the whole timeout for every absent
      object.
    - It takes the first `sense_frames` frames stamped after `after`, or fewer if the timeout runs
      out.
    - An object counts if it is found and whole in a strict majority of them. Its median is over
      the frames in which it was.
  - **`_look_move(name, frm, to, label)`** — the joint-space move between the parked and the look
    pose.
    - Each arm is sent `LOOK_SAMPLES` = 8 points on the straight joint line, `dt_look` = 1.0 s
      apart, starting 1 s in. The straight joint line is the path the controller takes.
    - Before sending, it computes `collision.home_move_report` (Part 4) over that line, with the
      fingers at `open_pos`, against every object the robot knows about (`_object_capsules`). It
      logs `CLEARANCE: <label> - arms N mm from the nearest known object -> clear`, or a starred
      warning under 10 mm. The report is logged; it does not stop the move.
    - It records the target as `last_cmd_l/r`, so the settle check and the planner's seed know
      where the arms are. Then it sends both arms together with `send_pair` and waits in
      `settle_arms`.
  - **`observe(name, camera='near')`** — the arms go to the look pose, `sense()` is called with
    `after` = the moment they settled, and the arms go back to parked. The move out assumes the arms
    start parked (`motion.TRAVEL_LEFT/RIGHT`). The suite checks that sensing happens between the two
    moves (`test_stale_or_clipped_detections_are_refused`) and that it ends parked
    (`test_the_base_only_drives_with_the_arms_parked`).
  - **`observe_all(label, camera='near')`** — the same, with `sense_all()`: arms out, one set of
    frames for every object in view, arms back.
  - **`_world_of(det)`** — turns a base-frame detection into
    `(world x, world y, world axis, upright)`. It uses `_to_world` and `heading_now()` from
    `node_base`, and folds the axis.
  - **`check_perception(name, det, tol_mm=10.0, tol_deg=5.0, label='PERCEPTION CHECK')`** — asks
    whether the camera measured the object where Gazebo says it is. **This is a check only**:
    callers log it and never act on it.
    - The truth is put in the base frame using the robot's true pose (`robot_truth`). Neither the
      wall fit nor the perception is judged in a frame that shares its errors.
    - The object counts as truly upright if its axis is within 45° of vertical.
    - It passes if the position is within `tol_mm` and the state matches. For a lying object the
      axis must also be within `tol_deg`.
    - It logs `measured N mm from the truth, axis D deg off, LYING (truly lying) -> accurate`, or
      `*** PERCEPTION IS WRONG - the grasp is aimed off ***`. With no ground truth it logs that and
      returns True.
  - **`_object_capsules(name, standing_at=None)`** — one object as obstacle shapes in the base frame,
    from what the camera **saw**. The planner uses these for every stand-up move and every look
    move.
    - If this node stood the object up (`placed`), or `standing_at` is given, or it was last seen
      standing, it is a vertical solid at `surface_z + upright_cz`.
    - Otherwise it is a lying solid at `surface_z + cz`, along the seen axis minus the base heading.
    - An object never seen is not in the model at all. The survey (perceive) and the scan
      (navigate) exist so that by the time the arms move, every object has been seen.
    - The solids come from `collision.object_capsules` (Part 4).

#### The navigate-7dof copies

Each of these is identical by md5 to the perceive-7dof copy documented above:
- `vision.py`: `CameraModel` (`__init__`, `from_fov`, `ray`, `to_plane`, `to_pixel`, `in_frame`,
  `metres_per_pixel`), `convex_hull` (`cross`), `moments`, `_frame`, `outline_points`,
  `silhouette`, `centre_height`, `_solve`, `_angle_px`, `fit` (`pose`, `residual`), `observe`;
- `detect.py`: `object_specs`, `detect`;
- `looking.py`: no defs; `LOOK_LEFT`, `LOOK_RIGHT`, `LOOK_SAMPLES`;
- `perception_node.py`: `_Stream` (`__init__`), `PerceptionNode` (`__init__`, `p`, `_stream`,
  `on_info`, `on_image`), `main`;
- `sense_task.py`: `_fold`, `_median`, `SenseTask` (`__init__`, `_on_targets`, `sense`,
  `sense_all`, `_look_move`, `observe`, `observe_all`, `_world_of`, `check_perception`,
  `_object_capsules`).

### `perceive-7dof` — section C: find each object, decide, stand it up

Nothing in the config says where an object is or which way it lies. Each object has only a rough
bearing to look along, and its model. The robot turns in place and never drives, apart from
`recentre()` removing wheel-slip drift (Part 5).
1. It **surveys** first, so that the planner knows every object before the arms touch any.
2. Then, per object, it looks again square-on and **decides**. An object already standing is left
   alone. A lying one is stood up, where it lies, by reorient's own `flip_task.stand_up()`.

An object that is not at the verified reach, or whose axis is too far from tangential, is reported
rather than attempted. Rotating a fixed base cannot change the angle between an object's axis and
the line to it; only moving the base can, which is section D's job.

**What it replaced.** The 6-DOF `perceive-new` (Part 3) sensed, decided and then *placed on a
shelf*: pick, flip if lying, carry, place. It could not see anything, for three reasons that stood
behind one another (perceive README, STORY §13):
1. the perception node crashed on the first object with a `KeyError`;
2. the flat-rectangle vision read the standing bottle as lying, 59 mm off;
3. the parked hands hid one end of every object in front.

Two more gaps were found on the way:
- the object models published no ground truth, so the verification was blind; they now carry a
  `PosePublisher`, as in the other sections (compare E25);
- the world had no LiDAR walls, so localisation had nothing to fit. It is now reorient's world.

The section was rebuilt on the shared code. A perceived object is stood up by exactly the motion
`reorient-7dof` runs, and the shelf is gone: placing on one is pick-place's job.

**Files.**
- Shared, byte for byte:
  - the `all` group: `ik.py`, `collision.py`, `arm_commander.py`, `wall_ref.py`, `motion.py`,
    `node_base.py` (Parts 4–5);
  - the `flip` group: `choreography.py`, `flip_task.py`, `verify_node.py` (Part 5);
  - the `sense` group above.
- The robot description and the object models are the same as in the other 7-DOF sections
  (Part 7).
- This section's own files: `task_node.py`, `config/task.yaml`, the launch file and the world.
  The tests are in Part 8.

#### `task_node.py` — the survey and the decision

This node is `TaskNode(SenseTask)`. It uses the topics and parameters of `TaskBase`, `FlipTask` and
`SenseTask` (Part 5, and `sense_task.py` above). All it adds is the per-object `look_azimuth`.

- **`class TaskNode(SenseTask)`** — section C's task node.
  - **`ROBOT_MODEL = 'perceive_bimanual'`** — its ground-truth pose topic is
    `/model/perceive_bimanual/pose`.
  - **`__init__()`** — builds the layers, then calls `start()`, which runs the task on a thread
    unless `autostart` is false.
  - **`object_params(n)`** — the shared per-object keys, plus `look_azimuth`: a rough world bearing
    to look along (degrees in the config, radians here). It is a direction to look in, not a
    position.
  - **`before_cycles()`** — the **SURVEY**. `run()` calls it after parking the arms.
    - For each object in `order`, it faces `look_azimuth` (skipping the object if the heading is
      not confirmed) and calls `observe(name)` with the workspace camera.
    - It records `seen[name]` in the world, and logs
      `SURVEY [..]: standing|lying at world (x, y), axis A deg`, or `*** NOT SEEN at its bearing ***`.
    - The point is that the planner knows every object before the arms touch any. The world model
      is built only from what was seen (`_object_capsules`).
  - **`cycle(name)`** — one object: sense, decide, act. Phase `1/9`.
    1. Park the arms (`travel_pose`), `recentre()` the base, and face `look_azimuth`. If the
       heading is not confirmed, abort: a view that cannot be placed in the world must not be acted
       on.
    2. `observe(name)`. If the object is not seen, skip it.
    3. **Square-on.** The stand-up was verified with the object dead ahead. If its bearing
       atan2(y, x) is more than `square_on` (1°) off, turn by the bearing and observe again, rather
       than grasp at a skew.
    4. `relocalise`, then `check_localisation` and `check_perception` (both logged only). Update
       `seen`, and log the SENSED line: state, base-frame position, range, axis, the number of
       frames in the median, the spread, and `fit X px vs Y px for the other state`.
    5. **Decide.**
       - Upright: "already UPRIGHT - nothing to do". It is recorded in `placed`, so the planner
         treats it as standing, and the cycle returns True.
       - Range outside `reach` ± `reach_window` (0.30 ± 0.03 m): skip, as moving the base is
         section D's job.
       - Axis `_fold(axis) − LATERAL` beyond `max_axis_dev` (±20°): skip, with the reason that
         rotating the base cannot change that angle. perceive-new used a ±35° window here.
       - Otherwise, `stand_up(name, (x, y), psi_pick, start_xy, yaw_world_deg, note)` (Part 5).
         `start_xy` is where Gazebo says the object lies, so the drift check measures "upright
         where it started". The yaw is the heading plus `LATERAL`, in degrees. The note says the
         grasp frame is "as PERCEIVED".
- **`main(args=None)`** — `node_base.spin(TaskNode)`.

#### `config/task.yaml` — every parameter

The task parameters are reorient's, key for key, with one difference that is the whole point: no
position and no axis angle for any object. Heights are from the surface.
`test_the_config_holds_no_object_positions` guards this.

**`perception_node`**
- `cam_x: 0.05`, `cam_y: 0.0`, `cam_z: 0.62` — the workspace camera's position in `base_link` (m).
  It must be the camera in `mast_sensors.xacro`, which `test_the_camera_config_is_the_urdf` checks.
- `cam_pitch: 1.244` — 71.3° down (rad).
- `horizontal_fov: 1.204` — 69° (rad). `image_width: 640`, `image_height: 480`.
- `min_area: 250` — the smallest blob accepted (px). An object at 0.30 m covers 10 000–15 000 px.
- `objects: [bottle, can, box]`.
- `bottle`, `can`, `box` — each with `hsv_lo` / `hsv_hi` (OpenCV hue runs 0–180), `length`,
  `half_width`, `round` and `surface_z`.
  - The windows are bottle [5,150,40]–[22,255,255] (the orange bottle), can
    [100,110,35]–[135,255,255] (the blue can) and box [40,90,35]–[80,255,255] (the green box).
    Each is centred on its model's own colour. `test_the_colour_windows_contain_the_models` checks
    each one, lit and in shade, and against the robot's own colours, so an arm cannot be taken for
    an object.
  - Lengths are 0.240, 0.200 and 0.220 m, and every half width is 0.045 m. The bottle and the can
    are round and the box is not. Every `surface_z` is 0.0.

**`task_node`** (shared keys, read by `node_base` and `flip_task` in Part 5)
- `reach: 0.30` — the stand-up's verified station (m).
- `flip_z: 0.24` — the object's centre height during the rotation (m).
- `hover_dz: 0.10` — how far above the object the hands hover before descending (m).
- `open_pos: 0.065` — the open finger command (m).
- `tilt_warn_deg: 1.5`, `tilt_abort_deg: 4.0` — base tilt from the IMU that warns, or triggers the
  protective stop in `send_pair`.
- `force_warn_n: 15.0`, `force_abort_n: 30.0` — the same, for wrist force (N).
- `wall_band: [0.15, 1.60]` — the LiDAR range window for the two-wall fit (m).
- `wall_max_rms: 0.03` — a line fit worse than this is rejected (m).
- `heading_tol: 0.004` — the `face()` tolerance (rad).
- `place_drop: 0.010` — suction is released this far above the surface (m).
- `grasp_mode: suction` — the same grasp as the other sections.
- `weld_rescue: false`.
- `slip_warn_mm: 5.0`, `slip_abort_mm: 15.0` — slip of the object in the hand that warns, or stops.
- `regrasp_attempts: 2`, `regrasp_deeper: 0.004` — each regrasp closes 4 mm further.
- `rotate_speed: 0.45` — the turn-rate cap in `face()` (rad/s).
- `settle_tol: 0.08` — `send_pair`'s convergence gate (rad).
- `position_deadband: 0.025` — `recentre()` does nothing inside this (m). Inside it, the direction
  of a correction is noise (E20).
- `drive_speed: 0.08` — the base speed for `recentre()`'s drives (m/s).
- `dt_grasp: 2.0`, `dt_flip: 2.5`, `dt_travel: 1.5` — seconds per waypoint for empty-handed moves,
  the loaded rotation, and the planned paths to and from parked.
- `dt_look: 1.0` — seconds per point on the look move. All times are simulated seconds.
- `tilt_tol_deg: 8.0`, `move_tol: 0.030`, `settle_recheck_s: 2.0` — the stand checks: the largest
  tilt from vertical, the largest drift from where the object started (m), and the delay before the
  second check.
- `sense_frames: 5` — the median is of this many fresh frames, all taken after the arms were out of
  view and the base had stopped.
- `sense_timeout: 8.0` — simulated seconds to wait for them.
- `max_axis_dev_deg: 20.0` — the stand-up's grasp envelope round tangential.
- `square_on_deg: 1.0` — turn to face an object that is further off-centre than this.
- `reach_window: 0.03` — an object further than this from `reach` is section D's job (m).
- `order: [bottle, can, box]`.
- `fixtures: [back_wall, side_wall]` — the static world for the planner: the two LiDAR reference
  walls, exactly as in reorient. `test_the_fixtures_are_the_world` checks them against
  `perceive.sdf`.
  - `back_wall`: centre (−0.46, 0, 0.45), size 0.02 × 0.90 × 0.90, yaw 0.
  - `side_wall`: centre (−0.18, −0.46, 0.45), size 0.56 × 0.02 × 0.90, yaw 0.
- Per object, there are no positions and no axis angles:
  - `look_azimuth` — the world heading to look along (deg): bottle 0, can 65, box −65;
  - `length`, `half_width` and `round`, as above;
  - `mass` — 0.45, 0.35 and 0.50 kg, used for the load and friction checks;
  - `surface_z: 0.0`;
  - `cz: 0.045` — the centre height lying;
  - `upright_cz` — the centre height standing: 0.12, 0.10 and 0.11;
  - `close: 0.048` — the closed finger command.
  - The box is `round: false`: it is flat, so the fingertips must not curl into its faces.

**`verify_node`** (`flip` group, Part 5)
- `title: SECTION C VERIFICATION`.
- `tilt_tol_deg: 8.0` and `move_tol: 0.030` — the pass limits.
- `objects`.
- Per object, `upright_cz` and `surface_z`: the expected standing height is their sum. "Where it
  started" is where Gazebo first reports it, since nothing here says where anything is.
- The launch file adds `pose_topic`.

#### `launch/perceive.launch.py` — bring-up

Run it as `ros2 launch perceive_gazebo perceive.launch.py`. The argument `autostart:=false` brings up
the simulation and perception only, and `ros2 topic echo /targets` shows what the camera measures.
`WORLD = 'perceive'`.

- **`generate_launch_description()`** — it starts these, in this order:
  1. the `autostart` argument, then `GZ_SIM_RESOURCE_PATH` extended with the package's `models`;
  2. Gazebo (`gz_sim.launch.py`, `-r -v3 perceive.sdf`);
  3. `robot_state_publisher`, with the xacro-expanded `robot.urdf.xacro` and sim time;
  4. the spawn: `ros_gz_sim create` of `perceive_bimanual` at (0, 0, 0.005);
  5. the bridge;
  6. **the perception node**.
  
  The perception node starts with the simulation, not after the controllers, so it is already
  publishing by the time the survey begins.
  
  **The controller spawners then run strictly one after another**, each started when the previous
  one exits: spawn → `joint_state_broadcaster` → `left_arm_controller` → `right_arm_controller` →
  `gripper_controller`. Run in parallel, they contend for the controller_manager lock, and the task
  can start while an arm controller is still inactive, which silently leaves one arm out of the
  grasp. Three seconds after the gripper spawner exits, the verify node (given
  `pose_topic: /world/perceive/pose/info`) and the task node (given `autostart`) start.

  The bridge carries:
  - `/clock`, `/scan` and `/odom`;
  - `/imu` and `/ft/left|right`: force sensing, which a position controller cannot do without. The
    wrist wrench sees pressing and the base IMU sees the resulting tilt, and together they drive the
    protective stop in `send_pair`;
  - both cameras and their info: `/camera`, `/camera_info`, `/workspace_cam`,
    `/workspace_cam_info`;
  - `/cmd_vel`, from ROS to Gazebo;
  - the four finger contact topics. Gazebo ignores `<topic>` for contact sensors and publishes on
    its own long generated name, so these are remapped to `/contact/<finger>`;
  - `/tf_gz`, remapped to `/tf`;
  - the robot's ground truth, `/model/perceive_bimanual/pose`;
  - `/world/perceive/pose/info`. This is **not** `dynamic_pose/info`, which carries only moving
    entities, so an object at rest never appeared on it;
  - per object: `/grasp/<obj>/attach` and `/detach` (from ROS to Gazebo), `/grasp/<obj>/state`, and
    ground truth on `/model/<obj>/pose`.
  
  The comments record why an old `/model_poses` remap was removed. `ros_gz_bridge` names its ROS
  side after the Gazebo topic, so the remap silently did nothing (compare E25).
  - **`spawner(name)`** (nested) — a `controller_manager spawner` node for one controller.

#### `worlds/perceive.sdf` — the reorient world, with objects in mixed states

The robot spawns at the origin facing +x and only rotates in place.

**Physics and plugins.**
- Physics runs with a 1 ms step at real-time factor 1.0.
- The plugins are Physics, UserCommands, SceneBroadcaster, Imu, ForceTorque, Contact, and Sensors
  (ogre2).
- There is a directional sun with shadows, and a 10 × 10 m ground plane with μ = 1.0.

**The walls.** These are the LiDAR pose reference: two perpendicular 0.90 m walls forming an L, one
static model.
- The back wall is centred at (−0.46, 0, 0.45) and is 0.02 × 0.90 × 0.90 m.
- The side wall is centred at (−0.18, −0.46, 0.45) and is 0.56 × 0.02 × 0.90 m.
- One flat wall fixes the heading and the distance to it, but not the coordinate along it. Two
  walls make the full pose observable (E14).
- `wall_ref.py` must match the **faces**, at −0.45, not the centres. Using the centres once biased
  every fix by 10 mm (STORY §10). `test_the_wall_constants_are_the_faces_in_the_world` reads this
  file to check.
- The walls are 0.90 m tall, raised from 0.60, because the LiDAR moved up to 0.68 m to get clear of
  the robot's own arms.
- The objects are at most 0.24 m tall, so the walls are all the LiDAR sees.

**The objects.** They sit at radius 0.30 m, the stand-up's verified station, and **65° apart, not
55°**. A standing neighbour is 0.24 m tall, above the height the lower hand climbs to before backing
out. At 55° the right palm passed it by 15 mm on the way up; at 65° it passes by 44 mm.
- `bottle` at (0.300, 0, 0.120), **standing**. It should be recognised and left standing.
- `can` at (0.1268, 0.2719, 0.045), lying with its world axis at 140°. In the base frame, once
  faced, that is 75°, 15° off tangential. It should be stood up.
- `box` at (0.1268, −0.2719, 0.045), lying with its world axis at 40°. In the base frame that is
  105°, 15° off the other way. It should be stood up.

A lying body is laid down by a 90° roll, which puts its axis along −y at spawn yaw zero, so the
spawn yaw is the axis + 90°. There is no shelf.

The world is built to test that the robot works out what to do from what it sees: one object to
leave alone, and two to stand up inside the ±20° envelope.
`test_the_world_is_what_the_stand_up_was_verified_for` checks the radius, the bearings, the heights,
the envelope and the 60° minimum separation.

### `navigate-7dof` — section D: scan a room, drive to every lying object, stand it up, rescan

The robot and its three objects start metres apart in a walled room 5 m square. Nothing in the
config says where an object is, how it lies, or which way to look. The run goes like this:

```
SCAN      at the scan point (the start), 8 headings 45 deg apart; at each, arms out of view, the
          MAST camera measures every object in sight. Standing ones are obstacles, nothing more.
          One missing -> something is hiding it: scan again from 0.8 m to the side.
per LYING object, nearest by route first:
  ROUTE     straight legs round every other object (base edge 0.10 m clear) and the walls
  LOOK      1.15 m out, square to its side: the mast camera's last whole view -> re-measure
  BLIND     on to 0.42 m on the wall fix alone
  STAGE     the WORKSPACE camera measures it precisely
  PARK      the last 0.12 m; measure and correct (a straight drive for reach, back off and
            approach again for axis)
  STAND UP  flip_task.stand_up() - reorient's cycle, byte for byte
  BACK UP   0.35 m straight back before anything turns
RESCAN    back to the scan point; done when a scan sees all three standing (max 3 scans)
HOME      at the scan point, facing the way it started
```

**The goal is inherited, not invented** (STORY §14). The stand-up is verified with the object
0.30 m dead ahead and its axis across the reach. A fixed base can turn to put an object ahead, but
it can never change the angle between the object's axis and the line to it, which is why perceive
refuses objects lying the wrong way. A base that drives can stand square to the object's side, on
either side, and that pose is the park pose.

**What it replaced.** The 6-DOF `navigate-new` (Part 3) was navigation only: "The arms never move.
They sit in the folded travel pose for the entire run." Its approach worked like this:
- It found each object by bearing and range from the mast camera. The range came from the bottom
  row of the blob's bounding box, projected onto the floor. That is the estimator that saturated
  in the 4-DOF build once a blob clipped the bottom row, so a bottle "parked" 0.19 m short
  (FIX_LOG_ROUND2, Error A; Part 1). navigate-new's perception did flag `clipped`, but its
  `nav_node.sense()` returns any `found` reading without looking at the flag.
- It drove turn-drive-turn on odometry alone. It placed objects in the world from the odometry pose
  and had no wall localisation; its walls only ruled out approach sides.
- It refined from the workspace camera with the same `minAreaRect` aspect-ratio test, lying if the
  aspect exceeded 1.35, that perceive-new had already found wrong.
- It judged the park from the odometry pose plus that measurement. Then it docked at a shelf with
  the LiDAR board detector.

The old build's odometry had once put it a metre from where it believed it was (FIX_LOG_ROUND2,
Error B; PROJECT_STATUS §7).

navigate-7dof keeps the two-stage idea: find the object far away, measure it close up. It replaces
every part of how that is done:
- it localises off the room's own walls (`room_ref`) and refits on every scan while driving;
- both cameras run the full silhouette fit, and the handover between them is explicit, with a
  planned blind stretch;
- the clipped rule includes the arm band and the behind rule;
- the arms move to look, and then stand the object up.

**What it adds, and nothing more.** Everything else is shared:
- every primitive (`node_base`);
- the stand-up (`flip_task`, `choreography`) and the verification;
- all of the seeing (the `sense` group).

navigate adds the room localisation (`room_ref.py`), the approach geometry and routes
(`navigation.py`), and the order of work (`task_node.py`). The shared `node_base.py` gained two
hooks for it, and the other sections' harness output was byte-identical before and after (README):
- `fit_pose()`, the pose fit that `relocalise()` uses;
- `cycles()` and `run_cycle()`, the object loop that `run()` uses.

**Files.** The shared groups `all`, `flip` and `sense` are as for perceive. The description is the other sections' robot, with the workspace camera
perceive also carries, and the models are theirs (Part 7). The section's own files are `room_ref.py`,
`navigation.py`, `task_node.py`, the config, the launch file and the world. The tests and the
three-room harness are in Part 8.

#### `room_ref.py` — where the robot is in a room, from the LiDAR

This module is ROS-free and is used through `TaskNode.fit_pose()`.

**Why not `wall_ref`.** The fixed-base sections localise off an L of two walls a few decimetres
behind the robot (`wall_ref.pose_from_scan`, Part 4). That works because the base never leaves the
spot the L was built round. This section drives across a room several metres wide:
- from most places in it, the L would be out of range;
- nothing guarantees which two walls are nearest.

So the reference is the room itself: a rectangle of walls whose **faces** are known. From anywhere
inside it, the LiDAR sees three or four of them.

**How the fit works.**
1. **Predict.** From a prior pose (the last fix carried forward by odometry), every beam is cast
   into the room. Which wall should it hit, and at what range?
2. **Assign.** A return within `gate` of its prediction belongs to that wall. Two kinds of return
   are dropped: those near a corner, where two walls are seen along almost the same bearing, and
   those far from any prediction.
3. **Fit.** Each wall's returns go through `wall_ref.fit_line`, the same total-least-squares line
   as the L-corner. Its normal gives the heading, and its distance one coordinate. The headings are
   averaged, and the coordinates solved together.
4. **Refine.** Predict again from that pose with a tight gate, and fit again. This removes whatever
   the prior's error let into the wrong wall.

A pose is returned only if at least two non-parallel walls fitted, each on at least `min_each`
returns with an rms under `max_rms`, and they agree on the heading. There is no partial result: a
half-known pose is a hazard (compare E18). The README records the test result: from a prior 8 cm and 8° out
with 3 mm noise, the fit comes back within 1 mm and 0.02° anywhere in the room.

**Conventions** are `wall_ref`'s. Beam i is at `angle_min + i·angle_increment` in the LiDAR frame,
which is the base frame translated by `lidar_offset` (−0.10, 0). Headings are as odometry.

- **`class Room(x_min, x_max, y_min, y_max)`** — a rectangular room described by the faces of its
  four walls.
  - **`__init__(...)`** — builds `walls`, a list of `(name, phi, e, a, b)`:
    - the inward normal is n = (cos φ, sin φ), and the wall is the plane n·p = e, from end point a
      to end point b;
    - the walls are south (φ = π/2, e = y_min), east (φ = π, e = −x_max), north (φ = −π/2,
      e = −y_max) and west (φ = 0, e = x_min);
    - inside the room, n·p − e is the distance to each wall.
  - **`wall_distance(p)`** — the distance from p to the nearest wall face, negative outside the
    room.
  - **`cast(origin, direction)`** — the first wall a ray meets. It skips walls the ray moves away
    from or along, and hits behind the origin or outside the wall's ends. It returns
    `(index, range, hit point, distance along the wall, wall length)`, or `None`. The docstring
    names only the first three fields; `_assign` uses the last two for the corner test.
- **`_lidar(pose, offset)`** — the LiDAR's world position for a base pose.
- **`_assign(pts, room, pose, offset, gate, corner)`** — groups the scan points by wall, predicted
  from `pose`. A return is dropped in two cases:
  - its range is more than `gate` from the prediction: clutter, or a bad prior;
  - its hit is within `corner` of either end of the wall, where two walls lie on one bearing.
- **`_solve(groups, room, offset, max_rms, min_each, heading_ref, max_prior_dev)`** — fits each
  wall, agrees a heading and solves the position. Returns `(pose, info)` or `(None, info)`.
  - Each group with at least `min_each` points gets `fit_line`, and its rms from
    `wall_fit_quality`. A fit over `max_rms` is rejected and noted in `info['bad']`.
  - Each wall's heading is the wall's known normal direction minus its fitted normal bearing. A
    heading more than `max_prior_dev` from `heading_ref` is rejected.
  - **Agree the heading.** The beam-weighted mean heading is computed. A wrongly assigned wall
    shows up as a heading that disagrees with the rest, so the worst is dropped until the survivors
    agree within 1°, or only two remain. Two that still disagree by more than 1° are rejected.
  - **Solve the position.** For every wall, n_k·L = e_k + d_k, where L is the LiDAR position and
    d_k the fitted distance. This is solved by beam-weighted least squares in L (a 2 × 2 system).
    If the determinant is under 0.05·(a11 + a22)², only parallel walls fitted, one coordinate is
    unknown, and the pose is rejected.
  - Last, the LiDAR offset is removed at the agreed heading. `info` carries the walls used, the
    worst rms and the beam count.
- **`pose_in_room(ranges, angle_min, angle_increment, range_min, range_max, room, prior, lidar_offset=(-0.10, 0.0), band=(0.15, 7.5), gate=0.30, fine_gate=0.04, corner=0.12, max_rms=0.02, min_each=10, max_prior_dev=radians(25))`**
  — the full robot pose `(x, y, heading)` from one scan, returned as `(pose, info)`.
  - It takes the scan points in `band` (via `wall_ref.scan_points`). Fewer than 2·`min_each` is
    rejected.
  - It tries the prior's heading, then offsets of ±3°, ±7° and ±12°, which cover the heading error
    a long unfixed turn builds up.
  - For each try it runs `_assign` with a 0.30 m gate, then `_solve`. On success it refines once,
    with `fine_gate` 0.04 m and a 3° prior deviation.
  - It returns the first refined pose, or `(None, info)` from the last failure. A prior good to a
    few centimetres and a few degrees is plenty.
- **`synth_scan(room, pose, lidar_offset=(-0.10, 0.0), n=360, range_min=0.12, range_max=8.0, noise=0.0, seed=0, clutter=())`**
  — a test aid: the synthetic 360° scan the LiDAR would return from `pose`.
  - `clutter` is extra world line segments at LiDAR height that are not walls.
  - A beam that hits nothing, or falls outside the range limits, returns `inf`, as a real scan
    does.
  - Gaussian noise is optional and seeded. It returns `(ranges, −π, 2π/n)`.
  - The suite and the harness drive `pose_in_room` with it.

#### `navigation.py` — where the base must stand, how it gets there, which camera sees from where

This module is ROS-free. It holds the approach geometry, the footprints, the route planner, the
drive law and the park error, and the task node uses all of them.

**The footprint.**
- Against objects, the robot is its base, radius `BASE_RADIUS`. Every part of the parked arms below
  0.30 m, which is above the tallest object, is inside the base
  (`test_the_parked_arms_are_inside_the_base_below_object_height`).
- Against walls, which are taller than the hands, the robot is the parked arms' reach,
  `ARM_RADIUS`.
- An object is a capsule: its axis as a segment (a point, standing), with its half width as the
  radius.

- **Key constants.**
  - `REACH = 0.30`: the stand-up's verified station.
  - `STAGE_REACH = 0.42`: the workspace camera sees a lying object whole from here.
  - `LOOK_REACH = 1.15`: the mast camera's last whole view, with margin.
  - `FAR_MIN = 1.00`, `FAR_MAX = 2.40`: the mast camera sees an object whole only beyond `FAR_MIN`,
    and is trusted only inside `FAR_MAX`.
  - `NEAR_MAX = 0.45`, `NEAR_STANDING_MAX = 0.35`: the workspace camera sees a lying object whole
    inside `NEAR_MAX`, and a standing one inside `NEAR_STANDING_MAX`.
  - All of these are measured by `test_the_camera_ranges_are_what_the_approach_uses`; see the
    camera section at the top of this part.
  - `BASE_RADIUS = collision.BASE_RADIUS` (0.1775 m): the footprint against objects.
  - `ARM_RADIUS = 0.26`: the parked arms' reach, 0.251 m. It is the footprint against walls.
  - `OBJECT_CLEAR = 0.10`: in transit, from the base edge to any object's surface.
  - `WALL_CLEAR = 0.12`: in transit, from the parked arms to any wall.
  - `STAND_CLEAR = 0.50`: an object this close to a wall has no room for the stand-up.
- **`norm(a)`** — an angle wrapped to ±π (`math.remainder`).
- **`seg_point(p, a, b)`** — the distance from point p to segment ab, in the plane.
- **`seg_seg(a, b, c, d)`** — the distance between segments ab and cd: zero if they properly cross,
  otherwise the least of the four point-to-segment distances.
  - **`cross(o, p, q)`** (nested) — the orientation test.
- **`footprint(x, y, axis, upright, length, half_width)`** — an object on the floor as
  `(end_a, end_b, radius)`: its axis segment lying, or a point standing.
- **`approach_poses(obj_xy, axis, reach)`** — the two base poses that put the object `reach` dead
  ahead with its axis across the reach. For an object at P with axis a, the base stands at
  P − R(cos t, sin t), facing t = a ± 90°: square to the object's side, one pose either side. At
  R = `REACH` this is the park pose. `test_a_park_pose_puts_the_object_where_the_stand_up_was_verified`
  proves it for random objects.
- **`point_clearance(p, obstacles, room, skip=())`** — for the base centred at p, returns
  `(object gap, wall gap, nearest object)`. The object gap is from the base edge to the nearest
  object's surface. The wall gap is from `ARM_RADIUS` to the nearest wall face.
- **`segment_clearance(p, q, obstacles, room, skip=())`** — the same over the whole straight drive
  from p to q. For the walls only the two ends are checked: a half-plane's distance is linear along
  a segment, so its minimum is at an end.
- **`_ring(obstacles, room, skip, inflate, n=16)`** — candidate waypoints: 16 points on a circle of
  radius r + `BASE_RADIUS` + `inflate` round each end of every obstacle's capsule, keeping those
  outside it.
- **`plan_route(start, goal, obstacles, room, skip=(), clear=OBJECT_CLEAR, wall_clear=WALL_CLEAR)`** —
  the shortest route of straight legs from `start` to `goal`. Every leg keeps the base edge
  `clear` from every object and the parked arms `wall_clear` from every wall. It returns the list
  of points, or `None`.
  - A goal that is not itself clear has no route.
  - It builds a visibility graph over the start, the goal and the ring points (inflated by
    `clear` + 0.03 m, and themselves clear), then runs Dijkstra.
  - With three objects and four walls, this is exact enough and costs nothing.
  - **`ok(i, j)`** (nested) — whether the leg between two nodes is clear.
    - A leg from the **start** only has to be as clear as the start already is. A start inside an
      obstacle's margin, because the robot has just backed up from one, may leave by any leg that
      does not get closer.
- **`route_length(route)`** — the sum of the leg lengths.
- **`route_clearance(route, obstacles, room, skip=())`** — the tightest object gap and wall gap along
  a route, and the object that sets the first. Used for the ROUTE log line.
- **`plan_approach(name, obj, robot_xy, obstacles, room)`** — chooses the side to stand `name` up
  from, and the route there. `obj` is `(x, y, axis)`.
  - If the object is within `STAND_CLEAR` (0.50 m) of a wall, the answer is `None` with the
    reason "it lies d m from a wall - no room to stand it up".
  - For each of the two sides it builds the park (0.30 m), stage (0.42 m) and look (1.15 m) poses.
  - The park pose must leave the base `OBJECT_CLEAR` from every **other** object, and the arms
    `WALL_CLEAR` from the walls. It has to skip the object itself, because a park 0.30 m from an
    object is inside the transit margin.
  - The stage pose must be clear of everything, including the object.
  - The look pose is used if it is clear, the leg from it to the stage is clear, and it can be
    reached. Otherwise it is dropped and the route goes straight to the stage.
  - The cheaper side wins, by route length plus the look-to-stage leg. The result is a dict: `side`,
    `look` (or `None`), `stage`, `park`, `route`, `length` and `others`. Failure gives
    `(None, reasons)`, joining why each side failed.
- **`drive_command(pose, goal, v_max, v_min=0.02, w_max=0.6, k_v=0.8, k_w=2.5, reverse=False, tol=0.0015)`**
  — one step of driving to a point, returned as `(v, w, along, lateral)`. `v == 0` means arrived.
  - `along` is the distance left in the direction of travel. `lateral` is the goal's offset across
    it. `reverse` drives backwards by flipping the heading.
  - Arrival is when `along` ≤ 1.5 mm.
  - The speed is k_v·along, clamped between `v_min` and `v_max`. It falls with the distance left,
    so the stop needs no braking distance.
  - The turn rate k_w·atan2(lateral, along), clamped to `w_max`, steers onto the goal only while it
    is more than 0.05 m away. In the last few centimetres the bearing to a point is noise.
  - `test_the_drive_law_arrives_without_overshooting` shows it arrives within 2 mm, never
    overshoots, and never exceeds its limit.
- **`park_error(det_x, det_y, det_axis, reach=REACH, lateral_axis=pi/2)`** — how far a measured
  object (base frame) is from the park. Returns `(r − reach, bearing, axis − 90° wrapped modulo π)`.

#### `task_node.py` — the scan, the approach, the park, the order of work

`TaskNode(SenseTask)`, with `ROBOT_MODEL = 'navigate_bimanual'`. Its topics are the inherited ones.
Its own drive loop publishes on `TaskBase`'s `/cmd_vel` publisher, and reads the `/scan` and
`/odom` that `TaskBase` stores.

**Parameters** it adds: `room`, `room_band`, `room_max_rms`, `scan_point`, `scan_headings`,
`backup`, `nav_speed`, `approach_speed`, `nav_accel`, `max_rounds`, `park_tol`,
`park_axis_tol_deg` and `park_attempts`. They are described under the config below.

- **`class TaskNode(SenseTask)`** — section D's task node.
  - **`__init__()`** — reads the parameters and builds `self.room` from the wall faces.
    - `_last_fix` and `_fix_odom` hold **the last good fix carried forward**. `relocalise()`
      discards `pose_fix` on a failed fit, which is right for aiming. But the next fit still needs
      a prior, and between fixes the drive loop needs a pose. So the last good fix is kept together
      with the odometry reading at that moment.
    - It also creates `_scan_fitted` (the scan the drive loop last fitted), `all_standing` and
      `park_report` (name → true reach error, lateral offset and axis deviation), then calls
      `start()`.
  - **`fit_pose(sc, prior)`** — overrides `node_base`'s hook. Every fix in the shared code goes
    through `relocalise()`, so `face()`, the checks and the drive all use the room fit.
    - The prior is `pose_estimate()`. The `prior` heading is used only before the first fix, when
      the carried pose is odometry alone.
    - It calls `room_ref.pose_in_room` with `room_band` and `room_max_rms`, and on success stores
      `_last_fix` and `_fix_odom`.
  - **`pose_estimate()`** — where the base is **now**: the last wall fix, moved on by the odometry
    since it. The odometry delta is rotated by (fix heading − odometry heading at the fix). Before
    the first fix, the world frame is odometry's.
  - **`_fix_quick()`** — one fit of the newest scan, for the drive loop, with no retries, no pause
    and no log line.
    - `relocalise()` is meant for a base standing still: it retries with a pause between tries. A
      pause while driving is the base coasting blind on its last command.
    - On failure it discards `pose_fix`, as `relocalise()` would, and the loop steers on the carried
      fix. On success it sets `pose_fix` and `heading_bias`.
  - **`_frame()`** — `pose_fix` if there is one, else `pose_estimate()`.
  - **`_to_base(wx, wy)`, `_to_world(bx, by)`** — override `node_base`'s frame conversions. Without
    a fix they fall back to the carried fix, not raw odometry: after metres of driving, odometry's
    frame is not the world's.
  - **`nav_obstacles()`** — every known object's floor footprint in the world. An object is standing
    where this node stood it (`placed`); otherwise it is as last seen, standing or lying.
  - **`_stop()`** — publishes a zero `Twist`.
  - **`drive_to(goal, v_max, reverse=False, guard=(), label='')`** — drives to a point, closed on the
    wall fix, and stops when there.
    - On every **new** scan it refits quietly (`_fix_quick`); between scans the pose is carried by
      odometry.
    - **Two simulated seconds without a single wall fix and the base stops** (`*** LOST THE WALL
      FIX ***`). Odometry alone is what put the old build a metre from where it believed it was.
    - Each step it takes `drive_command()` from `pose_estimate()`. An object in `guard` whose
      footprint comes within 30 mm of the base edge stops the drive and fails the leg
      (`*** DRIVE GUARD ***`).
    - The speed ramps towards the command at `nav_accel`, up and down, and commands go out every
      0.05 s.
    - The deadline is distance/0.02 m/s + 10 s, in simulated time.
    - At the end it stops, waits 0.4 s, relocalises, and logs
      `ARRIVED <label>: N mm from the goal by the wall fix`. Success means within 20 mm.
  - **`go_to(xy, heading, name, label, clear=OBJECT_CLEAR, skip=(), guard=None, speed=None)`** —
    plans a route to `xy` clear of every known object and the walls, drives it leg by leg, and
    finishes facing `heading` (or as it arrives, if `None`).
    1. Relocalise. If the base is more than 15 mm away, `plan_route`. No route is a starred failure.
    2. Log `ROUTE [..] to <label>: n leg(s), L m; closest <object> +N mm (base edge), walls +N mm
       (arms)`.
    3. For each leg over 15 mm, `face()` along it, then `drive_to()`. The guard defaults to every
       obstacle not skipped.
    4. `face(heading)`. An unconfirmed heading is a failure.
  - **`drive_straight(dist, name, label)`** — drives straight ahead, or back for `dist < 0`, along
    the current heading at `approach_speed`.
    - It first checks that the straight segment keeps 30 mm from every object except `name`, and
      30 mm from the walls (arms' reach). If not, it logs `*** cannot drive ... in the way ***` and
      fails.
    - It is used for backing up, closing in 60 mm, and park corrections.
  - **`_far_tol(r)`** — what the mast camera is good for at range r: max(10, 15r) mm and
    max(4, 3.5r) degrees. Measured offline, the camera does under 5 mm and 2.5° to 1.6 m, 11 mm and
    5° at 2.2 m, and 22 mm and 7° at 2.4 m. The mast camera only has to find the object: the look
    point measures it again from 1.15 m before anything depends on the axis.
  - **`camera_note(name, r)`** — logs which camera can see the object whole from distance r:
    `CAMERA [..]: r m away - the MAST camera sees it whole here`, `the WORKSPACE camera takes over`,
    `NEITHER camera sees it whole here - driving on the wall fix alone`, or `too far for either
    camera to trust`.
  - **`scan_room(label)`** — the SCAN. Returns `{name: seen tuple}` for the objects found.
    - For k = 0 … `scan_headings` − 1 it faces 2πk/n and runs `observe_all(..., 'far')`.
    - A detection outside 1.0–2.4 m is ignored and logged.
    - Otherwise it is checked against the truth with `_far_tol`, as `PERCEPTION CHECK (mast)`.
    - The **most central** whole view of each object, the smallest |bearing| across all headings, is
      kept and placed in the world as `seen`.
    - Each object gets a log line: `SCAN [..]: STANDING|LYING at world (x, y), axis, r m away
      [b deg off centre, fit X px vs Y px for the other state]`, with `-> an obstacle, nothing to
      do` for a standing one, or `not in view from here`.
  - **`cycles()`** — overrides `node_base`'s object loop. It scans, stands up every lying object
    nearest first, goes back and scans again, until a scan sees every object standing or
    `max_rounds` scans have been made. For each round:
    1. `go_to` the scan point. If that fails it warns and scans from where it is. Then
       `scan_room`.
    2. **Something hidden.** An object the scan cannot see must be behind another: the walls hide
       nothing, and the LiDAR cannot see objects at all. So the robot moves sideways from each
       object that could be hiding it and scans again.
       - It walks through the `vantage_points(found)`, stopping once everything is found. Each
         vantage scan only **adds** objects not already found.
       - What was seen from the scan point stands, being nearer and so better, over what a vantage
         point saw of the same object from further off.
    3. Merge into `seen` and log `SCAN RESULT (round k): bottle standing, can lying, ...; NOT FOUND:
       ...`.
    4. Nothing lying and nothing missing: `all_standing = True`, log `ALL STANDING: every object
       seen standing - the job is done`, and stop.
    5. Nothing lying (but something missing), or the last round: log `*** STOPPING WITH WORK LEFT
       ***` and stop. So objects are stood up in rounds 1 and 2 only, and the third scan can only
       confirm.
    6. Otherwise, repeatedly choose the lying object with the cheapest `plan_approach` length from
       where the base now is (an object with no plan costs infinity), and `run_cycle` it. Results
       are keyed `name`, or `name (round k)` after the first round.
  - **`vantage_points(found, offset=0.8, limit=2)`** — where to scan from next when something was not
    seen.
    - For each found object, the candidates are the two points `offset` = 0.8 m either side of the
      robot's current position, perpendicular to its line of sight to that object.
    - A candidate is kept only if it keeps the base edge 0.30 m (`OBJECT_CLEAR` + 0.2) from every
      object and the arms 0.32 m (`WALL_CLEAR` + 0.2) from the walls, and `plan_route` can reach it.
    - They are sorted nearest first and at most `limit` are used.
    - The harness's third room hides the box behind the standing bottle, so this is the only way it
      can be found (README; STORY §14, "a hidden object stayed hidden").
  - **`run_cycle(n)`** — `node_base`'s guarded cycle (which releases everything if the cycle did not
    succeed). However the cycle ended, the base must not be left where turning would sweep the
    parked hands past an object.
    - It relocalises. If any known object is within 0.10 m of the parked arms' reach
      (`seg_point − r − ARM_RADIUS`), it backs up `backup` metres from it.
    - A cycle that succeeds has already backed up. One that stopped part way may still be parked
      0.30 m from the object.
  - **`return_home()`** — overrides `node_base`'s turn-in-place version. It parks the arms, then
    `go_to` the scan point facing 0°.
    - It logs `NAVIGATION SUMMARY (true park, from ground truth)` from `park_report`, then
      `ALL THREE STANDING` or `*** NOT EVERY OBJECT WAS SEEN STANDING AT THE END ***`.
    - Arms first, as in `node_base`'s version, whose docstring records why: turning with the arms
      out is how the 2026-09-20 run swept its objects across the room (Part 5).
  - **`_report_park(name)`** — where the object **really** is relative to the base, from ground truth.
    This is a check only.
    - It applies `park_error` to the true pose, and stores (reach error, lateral offset, axis
      deviation in degrees).
    - It logs `PARKED [..]: truly R m out (+N mm), +N mm off the centreline, axis +D deg from across
      the reach -> inside the stand-up's window`. The window is `reach_window` 30 mm, lateral
      10 mm and `max_axis_dev` 20°. Outside it the line is starred.
    - The README calls this "the number that matters for the grasp".
  - **`_look(name, camera)`** — `observe()` with one camera, `check_perception` (with `_far_tol` on
    the mast camera, and the default 10 mm and 5° on the workspace camera), and `seen` updated in the
    world. Returns `None` if the object was not seen whole.
  - **`_park_pose(name, heading)`** — the park pose (`approach_poses` at `REACH`) on the side nearest
    `heading`, which is the side the base is already on.
  - **`_drive_to_park(name)`** — from about the staging distance to the park pose, planned from the
    **latest** measurement.
    - The object itself is left out of the route, because the park pose is inside the margin that
      transit keeps from it. So this leg is checked against the object on its own.
    - The straight segment must keep the base edge 50 mm off the object, or the drive is refused.
      Then `go_to(skip=(name,), clear=0.05, guard=(name,), speed=approach_speed)`, which stops the
      drive if the base comes within 30 mm.
  - **`cycle(name)`** — one lying object: approach in stages, park, stand up, back up.
    1. If the object is not seen, fail. If it was seen standing, record it in `placed` and return
       True.
    2. Park the arms. `plan_approach` from here; no plan logs `*** NO WAY TO STAND IT UP ***`.
       Log `NAV: lying at ..., approaching from side k, facing H deg, L m to go`.
    3. **LOOK.** If the plan has a look point, `go_to` it facing the object, give the `camera_note`,
       and `_look(..., 'far')`.
       - If the object is not seen whole, go on the scan's estimate.
       - If it is now seen **standing**, record it in `placed` and stop.
       - With no clear look point, go straight to staging.
    4. **BLIND, then STAGE.** Take the stage pose (`STAGE_REACH`) from the latest `seen`, on the
       planned park side.
       - Log `BLIND LEG [..]: d -> 0.42 m on the wall fix alone - inside 1.00 m the arms cut off
         the mast camera's view of it, beyond 0.45 m the workspace camera's view ends`.
       - `go_to` the stage at `nav_speed`, give the `camera_note`, and `_look(..., 'near')`.
       - If the object is not seen whole, `drive_straight(0.06)` and look again. The code notes
         that a standing object is whole in the workspace view only inside 0.35 m.
       - Still not seen: `*** LOST ***`. Seen standing: record it in `placed` and stop.
    5. **PARK** (phase `1/9`). `_drive_to_park`, then up to `park_attempts` (3) times:
       - `_look(..., 'near')` and `park_error`.
       - If the bearing is over `square_on` (1°), turn by it and look again.
       - It is parked if the reach error is ≤ `park_tol` (10 mm) and the axis deviation ≤
         `park_axis_tol` (5°). Log `PARK CHECK [..] attempt k: ... -> parked|correcting`.
       - **Correct by the error there is.** The object is dead ahead now, so a reach error is a
         straight drive. An **axis** error needs the base moved sideways. A differential base does
         that by backing off 0.12 m (`STAGE_REACH − REACH`) and approaching again with
         `_drive_to_park`, never by turning towards a point a few millimetres away, whose bearing
         is noise.
    6. Relocalise, run `check_localisation`, `_report_park`, and log the SENSED line.
    7. **Gate.** The measured range must be within `reach` ± `reach_window`, and the folded axis
       within `max_axis_dev` of `LATERAL`, or the stand-up is not attempted
       (`*** NOT PARKED INSIDE THE STAND-UP'S WINDOW ***`). This window, 30 mm and 20°, is the
       stand-up's own, and wider than the park tolerance.
    8. `stand_up(...)`, the same call as perceive's, with the note "as PERCEIVED after driving
       there".
    9. **BACK UP** (phase `backup`): `drive_straight(−backup)`, whatever the stand-up returned. The
       object now stands 0.30 m ahead, and the parked hands turning in place would pass it by 4 mm.
       Return the stand-up's result.
- **`main(args=None)`** — `node_base.spin(TaskNode)`.

#### `config/task.yaml` — every parameter

The shared task keys are perceive's, key for key and with the same values:
- `reach`, `flip_z`, `hover_dz` and `open_pos`;
- the tilt and force limits;
- `wall_max_rms` and `heading_tol`;
- `place_drop`, `grasp_mode` and `weld_rescue`;
- the slip limits and the regrasp settings;
- `rotate_speed`, `settle_tol`, `position_deadband` and `drive_speed`;
- the four `dt_*` times;
- the stand checks;
- the five perception keys, including `reach_window`, whose comment here reads "the stand-up is
  not attempted outside reach +/- this";
- `order`.

Two keys are absent:
- `wall_band`, since the room fit uses `room_band`; `TaskBase` still reads `wall_band` and falls
  back to its default, but the overridden `fit_pose` never uses it;
- every `look_azimuth`, since nothing says which way to look.

`test_the_config_holds_no_object_positions` guards this.

**`perception_node`**
- The workspace camera keys, `min_area`, `objects` and the three object windows and models are
  perceive's, unchanged. The camera must match the URDF (`test_the_cameras_are_the_urdf`).
- `far_camera: true` — also run the mast camera, and publish `/targets_far`.
- `far_cam_x: -0.075`, `far_cam_y: 0.0`, `far_cam_z: 0.42` — the mast camera's position (m).
- `far_cam_pitch: 0.2618` — 15° down (rad).
- `far_horizontal_fov: 1.204`, `far_image_width: 640`, `far_image_height: 480`.
- `far_min_area: 120` — px. An object at 2.4 m covers about 600.
- `far_v_max: 330` — below this row the image is arm in the look pose, so a blob reaching past it
  is clipped. `test_the_look_pose_clears_the_mast_camera_above_far_v_max` checks both directions:
  no ray above row 330 meets an arm, and rays 10 rows below do.

**`task_node`: navigation**
- `room: [-2.5, 2.5, -2.5, 2.5]` — the faces of the four walls, as x_min, x_max, y_min, y_max: what
  the LiDAR sees and `room_ref` localises from. `test_the_room_is_the_world` reads `navigate.sdf`
  to check.
- `room_band: [0.15, 7.5]` — the LiDAR range window: past the robot's own mast, and inside the room.
- `room_max_rms: 0.02` — a wall fitted worse than this is rejected (m).
- `scan_point: [0.0, 0.0]` — where every scan is made from, which is also the starting pose.
- `scan_headings: 8` — 45° apart. The mast camera's 69° view overlaps by 24°.
  `test_the_scan_sees_the_whole_room` checks there is no gap, allowing for the widest object at
  `FAR_MIN`.
- `backup: 0.35` — metres straight back after a stand-up, before turning.
  `test_the_backup_clears_the_object_before_any_turn` requires the object to end at least 0.10 m
  clear of the parked reach.
- `nav_speed: 0.15` (m/s in transit), `approach_speed: 0.05` (m/s near an object) and
  `nav_accel: 0.25` (m/s²).
- `max_rounds: 3` — the number of scans. The last must see every object standing.
- `park_tol: 0.010` (m) and `park_axis_tol_deg: 5.0` — the reach and axis error the park accepts.
- `park_attempts: 3`.
- `fixtures: [wall_n, wall_s, wall_e, wall_w]` — the room's walls as boxes for the arm planner,
  exactly as in `navigate.sdf` (`test_the_fixtures_are_the_world`):
  - `wall_n` and `wall_s`: centres (0, ±2.55, 0.45), size 5.2 × 0.10 × 0.90;
  - `wall_e` and `wall_w`: centres (±2.55, 0, 0.45), size 0.10 × 5.2 × 0.90.
- Per object: `length`, `half_width`, `round`, `mass`, `surface_z`, `cz`, `upright_cz` and `close`,
  as in perceive. There are no positions, no axis angles and no bearings.

**`verify_node`** — as perceive's, with `title: SECTION D VERIFICATION`.

#### `launch/navigate.launch.py` — bring-up

This is perceive's launch file in the room world. A diff shows that only the names change:
- `WORLD = 'navigate'`;
- the `navigate_*` packages;
- the model name `navigate_bimanual`, and the finger-contact and ground-truth topic paths built
  from it;
- the docstring and one bridge comment.

Both cameras are bridged and both are this section's: `/camera` for looking across the room, and
`/workspace_cam` for measuring close in. The start order is the same, and so are the reasons for
it:
- the perception node starts with the simulation, so it is publishing by the time the scan
  begins;
- the controller spawners run strictly one after another;
- the task and verify nodes start 3 s after the gripper spawner exits.

The verify node's `pose_topic` is `/world/navigate/pose/info`.

- **`generate_launch_description()`** — as perceive's.
  - **`spawner(name)`** (nested) — as perceive's.

#### `worlds/navigate.sdf` — a 5 m room with the objects metres apart

The physics, the plugins and the sun are as in `perceive.sdf`. The ground plane is 12 × 12 m.

**The room** is one static model: four walls 0.10 m thick and 0.90 m tall.
- `wall_n` and `wall_s` are 5.2 m long, centred at y = ±2.55.
- `wall_e` and `wall_w` are 5.2 m long, centred at x = ±2.55.
- Their faces are at ±2.50, which is what the config's `room` must match.
- The walls stand above the LiDAR at 0.68 m, and the objects, at most 0.24 m tall, are below it. So
  the walls are all the LiDAR sees.
- From anywhere in the room, the pose is fixed by three or four walls, rather than by the fixed-base
  sections' two-wall L.

**The robot** spawns at the centre facing +x, which is the scan point.

**The objects** are in mixed states, at angles nothing in the config gives:
- `bottle` at (1.40, 0.90, 0.120), **standing**, 1.67 m from the start. It should be seen standing
  and left alone.
- `can` at (−1.10, 1.25, 0.045), lying with its axis at 25° (spawn yaw 115°), 1.66 m away. It should
  be driven to and stood up.
- `box` at (0.35, −1.45, 0.045), lying with its axis at 110° (spawn yaw 200°), 1.49 m away. It should
  be driven to and stood up.

From the scan point each object is 1.5–1.7 m away, inside the 1.0–2.4 m over which the mast camera
is trusted. The objects are 2.5–3.1 m from each other, and at least 1.0 m from every wall, so each
has room to be stood up. There is no shelf: placing on one is pick-place's job.

The world is built to test the whole job: finding the objects, ignoring the standing one, routes,
the camera handover, the park, and the stand-up far from the start.
- `test_the_world_spreads_the_objects_out` checks each object is 1.3–2.1 m from the scan point, at
  least 1 m from every wall, and at least 2 m from the others, with exactly two lying.
- `test_every_lying_object_in_this_world_can_be_approached` checks each lying object has a look
  point, a clear stage and park, and a route.
- The harness adds two rooms the world file does not have: one where the can lies near a wall, and
  one where the box is hidden behind the standing bottle (README).

### What broke, and why the project moved on

**What this generation fixed from the one before** (Part 3; perceive and navigate READMEs,
STORY §13–14):
- **perceive-new could not see.**
  - Its perception node crashed on the first frame with an object in it: a `KeyError` on
    `lying_cz` and `upright_cz`, which were read and never loaded.
  - Behind the crash, its flat-rectangle vision read a standing bottle as lying, 59 mm off and
    pointing at the robot.
  - Behind that, the parked hands hid one end of every object in front.
  - Its models published no ground truth, and its world had no LiDAR walls.
  - Its tests built their inputs from the same flat rectangle the code assumed, so they could only
    agree with it.
- **navigate-new never moved its arms**, so it could only park, never act.
  - It drove on odometry, and took its first range from a blob's bottom row, the reading that had
    saturated in the 4-DOF build. It flagged clipped readings, but its task node never read the
    flag.
  - It judged the park from the odometry pose and the same aspect-ratio measurement that had
    failed in perceive-new.

**What broke while generation 3 was being built** (STORY §14). Running navigate offline found three
faults that no single section had shown, all in what only the combination exercises:
- **An unseen object crashed the shared stand-up.** An object the robot had not seen had an empty
  world model, and the clearance report took a minimum over it. Perceive would have crashed the same
  way if its survey had ever missed one. It was fixed in the shared `flip_task` (Part 5).
- **An object behind another was measured anyway.** A box half hidden behind the bottle fitted to a
  pose 288 mm from the truth. `detect()` now refuses a blob that touches another object's from
  behind.
- **A hidden object stayed hidden.** The robot now scans again from 0.8 m to the side
  (`vantage_points`).

STORY §14's lesson: each section was correct alone. The faults were in an object not yet seen, one
standing behind another, and a view blocked by the robot's own arms at a range that no fixed-base
section ever looked at. That is why the harness runs three rooms and not one.

**Where it stands.** Nothing after this generation has been recorded: navigate-7dof is the final
section, and it does the whole job of standing objects up. As of 28 Sep, **neither perceive-7dof nor
navigate-7dof has been run in Gazebo**. The README lists what the offline harness does not model:
- real wheel slip under acceleration;
- Gazebo's lighting on the mast camera's image at 2 m;
- LiDAR noise;
- the contact physics of the grasp.

STORY §15 adds a load case that driving introduces. A planned stop is gentle, but an instant stop
could pitch the parked robot onto its front caster. A deceleration limit is recommended and not yet
applied; `SESSION/STATE.txt` records "DiffDrive max_linear_acceleration 1.0 + ramped stops - NOT
applied yet". In the code, `drive_to()` ramps its own speed at `nav_accel` and arrives at 0.02 m/s,
but `_stop()` sends a zero twist at once on a guard trip or a lost fix.

The navigate README puts it this way: the harness proves the code does what it thinks it does,
first scan to last, and Gazebo proves the rest.

---

## Part 7 — Generation 3 — the robot, the fixed-base sections, and every world

Generation 3 is the 7-DOF robot and the four sections that run on it: `reorient-7dof` (section B,
stand objects up where they lie), `pick-place-7dof` (section A, floor to shelf), `perceive-7dof`
(C, find objects with a camera) and `navigate-7dof` (D, drive to them). This part covers three
things: the robot description that all four share, the code that belongs to the two fixed-base
sections alone (A and B), and every world file with its launch file. The behaviour modules shared
between sections (`ik.py`, `collision.py`, `arm_commander.py`, `wall_ref.py`, `motion.py`,
`node_base.py` - the "all" group - and the flip group `choreography.py`, `flip_task.py`,
`verify_node.py` of `reorient_behavior`) are documented with the shared code elsewhere in this
guide; here they appear only where a section's own file calls them.

Generation 3 replaced the 6-DOF folders `reorient-new` and `pick-place-new`. The robot gained one
joint per arm, a shoulder roll `j2b`, and a forearm slimmed from 28 mm to 20 mm (STORY §8, §9). The
code was then split so that each section's `task_node.py` holds only its own cycle and every
primitive lives in files shared byte for byte, listed in `SHARED_FILES.sha256` at each section root
(STORY §12). That manifest is identical in all four sections (md5 `bf42f5b6...` in each).

Offline state, re-run for this guide on a scratch copy (nothing under `~/Desktop/project` was
touched): `reorient-7dof` `test_flip.py` 56 pass, 0 fail; `pick-place-7dof` `test_task.py` 77 pass,
0 fail; `pick-place-7dof` `crosscheck.py` 43/43 clear. The READMEs report harness results of 31/31
(floor) and 33/33 (0.10 m tables) for reorient and 44/44 for pick-place. **Neither section has been
run in Gazebo since the 28 September changes** (both READMEs say so).

---

### The robot description - `reorient_description/` and its three copies

Each section carries its own copy of the description package (`reorient_description`,
`pnp_description`, `perceive_description`, `navigate_description`). `CMakeLists.txt` installs
`urdf/` and `config/` into the package share directory; the launch file runs `xacro` on
`urdf/robot.urdf.xacro` at start-up and hands the result to `robot_state_publisher`, and
`ros_gz_sim create` spawns the robot from the `robot_description` topic.

**Which copies are identical (checked with md5, not assumed):**

- Byte-identical in all four sections: `urdf/base.xacro`, `urdf/arm.xacro`, `urdf/ros2_control.xacro`,
  `config/controllers.yaml`.
- `urdf/robot.urdf.xacro`: differs in the robot model name (`reorient_bimanual`, `pnp_bimanual`,
  `perceive_bimanual`, `navigate_bimanual`) and the `$(find <pkg>_description)` include paths. The
  pick-place copy also differs in two comments: its header line reads "7 DOF per arm (spherical
  wrist + shoulder roll)" where the other three still read "5 DOF per arm", and its note on the
  asymmetric finger force gives the measured numbers (19.5 N, a 3.9 kg base, 8.1 N, 65/35).
  Every property and every macro call is the same.
- `urdf/gazebo_plugins.xacro`: differs in the controllers-file path and the pose-topic comment,
  **and in one real respect: the reorient copy declares grasp joints for `bottle` and `box` only**;
  the other three also declare `can`. Reorient's world has no can, so nothing is missing. The
  navigate copy's DiffDrive comment says that section drives.
- `urdf/mast_sensors.xacro`: the reorient and pick-place copies are identical; the perceive and
  navigate copies are identical to each other and **add the workspace camera and its boom**. So the
  "identical robot" claim in navigate's `package.xml` is true of the arms and base but not of the
  sensors: sections A and B have no workspace camera.
- `package.xml`, `CMakeLists.txt`: package name only, except that navigate's `package.xml`
  description was rewritten. The other three still carry the Section A text ("5-DOF ... two 4-DOF
  arms, parallel-jaw grippers"), which is stale.

**What changed from the 6-DOF robot** (diffs against `reorient-new` and `pick-place-new`):

- `arm.xacro`: the pitch yoke link and `j2b` joint inserted between `j2` and `j3`; the forearm cut
  from 28 mm to 20 mm thick and 0.15 kg to 0.13 kg; the suction-cup disc moved out of the
  `<gazebo>` block into a URDF `<visual>` on the finger link and turned flush with the pad.
  `pick-place-new`'s arm had drifted further behind: no distal phalanx, a 30 mm pad at mu 1.8,
  symmetric 6 N fingers, wrist efforts 3.5 / 3.5 / 3.0 N·m. The 7-DOF file is one arm for all four
  sections again.
- `robot.urdf.xacro`: the `roll2_lim` property; pick-place gained the per-arm `finger_effort`.
- `ros2_control.xacro`: `left_j2b` / `right_j2b` at initial value 0.0; in pick-place also the four
  distal tip joints and the notes on position-only command and the gain.
- `gazebo_plugins.xacro`: a PosePublisher for the robot's own pose.
- `controllers.yaml`: `j2b` in both arm controllers; pick-place's gripper controller grew from four
  joints to eight.

#### `urdf/robot.urdf.xacro` - the top level, where every dimension is declared

Declares every geometric constant, the materials, includes the five macro files and instantiates
them. The kinematic values are mirrored in `ik.py` and `collision.py` (the suite checks
`collision.py`'s chain against `ik.fk()`), and the offline suites read the finger efforts, the pad
dimensions and friction and the initial joint values straight out of these xacro files rather than
restating them - the lesson of a gripper that closed 3 mm short of the object and passed 32 checks
because a test constant had not followed the URDF (STORY §3, §4).

- **Header comment** - the Section A record from the 5-DOF era: why a wrist roll was added (on 4 DOF
  the finger closing direction was not controllable), elbow limit 115 -> 145 deg (dead sphere 0.174 ->
  0.096 m at the old 0.160 m links), and the lateral grasp topology (each arm takes one end, so
  neither crosses the centreline). Its "arm separation 17.75 -> 26 cm ... mounts at radius 0.143"
  predates the shoulder sweep in `HOW_CONFIG_SOLVING_WORKS.txt` §6, which chose y = ±0.120; the
  property below is what builds the robot. "All vertical dimensions are ground-referenced": `base_link`
  sits at ground level under the base centre, so every z is a height above the floor.
- Key constants, base:
  - `PI` = 3.14159265358979.
  - `base_radius` = 0.1775 m (Kobuki), `base_body_z0` = 0.020, `base_body_top` = 0.125,
    `deck_top_z` = 0.140 m (top of the arm-mounting deck).
  - `wheel_radius` = 0.038, `wheel_width` = 0.030, `wheel_sep` = 0.230, `caster_radius` = 0.019 m.
- Key constants, arms:
  - `arm_mount_x` = 0.080, `arm_mount_y` = 0.120 m: shoulders 0.24 m apart at mount radius 0.144 m.
    Chosen by the sweep that re-ran all 36 flip configurations per candidate mount: at (0.08, 0.12,
    0.24) all 36 solve and the mount sits 33 mm inside the deck edge so a servo bracket fits
    (`HOW_CONFIG_SOLVING_WORKS.txt` §6).
  - `shoulder_z` = 0.240 m.
  - `L1` = `L2` = 0.180 m, were 0.160. The comment records why: reach forced a choice between a small
    radius for the lift (inside 0.320 m) and a large one for base clearance, and at 0.160 the overlap
    was 4 mm against a ±10 mm aim correction, so a run passed or failed at random. 0.180 moves the
    reach limit to 0.360 m and removes the conflict (STORY §2). With `LG` the hand reaches 0.430 m,
    the figure `MASS_BUDGET_7DOF.md` uses. By `ik.D_MIN`'s formula the elbow dead zone at 0.180 m
    links is 0.108 m.
  - `LG` = 0.070 m, wrist centre to grasp point.
- Key constants, joint limits:
  - `yaw_lim` = 2.618 rad (±150 deg), `pitch2_lim` = 2.007 (±115 deg shoulder).
  - `roll2_lim` = 175 deg: the seventh axis needs a wide range to act as a swivel; stopping 5 deg
    short of the wrap means the joint never has two equivalent commands.
  - `pitch3_lim` = 2.531 (±145 deg elbow), `wpitch_lim` = 2.443 (±140 deg wrist pitch - the flip
    needs 124-133 deg, `HOW_CONFIG_SOLVING_WORKS.txt` §5, STORY §1), `wroll_lim` = 3.14159 (±180 deg,
    j4 and j6).
  - `finger_travel` = 0.065 m, the prismatic finger's open limit.
- Key constants, sensors:
  - `mast_x` = -0.100 m.
  - `lidar_z` = 0.68 m, was 0.46. At 0.46 the LiDAR sat 20 mm above the robot's own wrists
    (z 0.440 at the travel pose, 0.26 m away), inside the 0.15-1.60 m wall band, so the scan held
    the hands as "wall", the line fit came back at rms 105 mm and was rejected, and `face()` landed
    23 deg out - the robot blinding itself (STORY §2). The comment's clearance sum
    (0.240 + 0.320 + 0.05 = 0.610 m) uses the old 0.320 m arm; with 0.360 m it is 0.650 m, still
    under 0.68.
  - `cam_x` = -0.075, `cam_z` = 0.420 m, `cam_pitch` = 0.2618 rad (15 deg down).
- Materials: `dark_grey`, `light_grey`, `red_accent`, `arm_blue`, `black`.
- Instantiation: `kobuki_base`, `mast_sensors`, then `arm_6dof side="left" reflect="1"
  finger_effort="6.0"` and `arm_6dof side="right" reflect="-1" finger_effort="1.5"`, then
  `bimanual_ros2_control` and `bimanual_gazebo`. **The finger force is asymmetric on purpose.** Two
  rigid grasps on one rigid object form an over-constrained closed chain: the arms lag by different
  amounts under a proportional-only controller and the mismatch becomes force - 19.5 N at a wrist
  carrying a 4.41 N object. A weak support hand slides before it fights; peak wrist load fell to
  8.1 N with the two hands sharing the load 65/35 (STORY §3, "The closed-chain fight").

#### `urdf/base.xacro` - the Kobuki base, the inertia helpers and the base IMU

- **`cyl_inertial(m, r, h, *origin)`** - an `<inertial>` block for a solid cylinder:
  ixx = iyy = m(3r² + h²)/12, izz = mr²/2.
- **`box_inertial(m, x, y, z, *origin)`** - the same for a solid box: ixx = m(y² + z²)/12 and so on.
- **`kobuki_base`** - the mobile base:
  - `base_footprint` (no geometry, the tree root) joined by the fixed `base_footprint_joint` at the
    origin to `base_link`, so both sit on the ground.
  - `base_link`: a cylinder of radius 0.1775 m from z 0.020 to 0.125 (dark grey), a cosmetic red
    bumper ring (radius 0.1795 m, 30 mm tall at z 0.040), collision = the body cylinder, 3.2 kg.
  - `deck_link` on the fixed `deck_joint` at z 0.140: a 10 mm disc of radius 0.1775 m whose top is
    at `deck_top_z`, 0.4 kg ("hex on the real robot, cylinder here").
  - **`drive_wheel(prefix, reflect)`** (nested macro) - a wheel link (cylinder r 0.038 m, 0.030 m
    wide, 0.12 kg) on a continuous joint at (0, ±0.115, 0.038) about y, with mu1 = mu2 = 1.0.
    Called for `left` and `right`.
  - **`caster(prefix, x)`** (nested macro) - a sphere of radius 0.019 m, 0.02 kg, on a fixed joint at
    (x, 0, 0.019), frictionless (mu 0). Called for `front` at x 0.15 and `rear` at -0.15.
  - Base total 3.88 kg - the "3.9 kg base" in pick-place's asymmetric-force comment.
- **Base IMU** (`<gazebo reference="base_footprint">`) - sensor `base_imu`, 100 Hz, topic `/imu`.
  The comment gives the reason: the robot had no IMU, so "the robot lifted off" had to be noticed on
  video. The arm works 0.30 m ahead of the wheel axle, so pressing on anything rigid pitches the
  chassis, and base roll and pitch are that fault measured directly. It feeds `check_base_level`
  and the protective stop (`tilt_warn_deg` 1.5, `tilt_abort_deg` 4.0).

#### `urdf/arm.xacro` - one 7-DOF arm, its two-phalanx gripper and its sensors

One macro builds one arm and its gripper; `robot.urdf.xacro` calls it twice. The macro is still
named `arm_6dof` and the header still describes the 6-DOF spherical wrist - the seventh axis is
documented at its joint. Byte-identical in all four sections.

- **Header comment** - the chain J1 yaw (z), J2 pitch (y), J3 elbow pitch (y), J4 roll (x), J5 pitch
  (y), J6 roll (x); J4/J5/J6 intersect at the wrist centre, which keeps the IK closed form (wrist
  centre from J1-J3, then J4-J6 as X-Y-X Euler angles from the residual rotation). WHY SIX: a 4-DOF
  arm can orient its hand only in one vertical plane, the flip needed 128 deg of wrist pitch with the
  approach direction constrained at the same time, and with three wrist axes and ±140 deg all 36
  tested configurations solve. Conventions that must match `ik.py`: positive J2/J3/J5 rotates DOWN;
  the grasp point is `LG` = 0.07 m beyond the wrist centre along the tool x axis; fingers are
  prismatic along the palm's local y, positive = open.
- Key constant: `RIDGE_X_CUP` = 0.065 m, where the suction cup sits along the finger. The finger
  starts 0.030 m out, so the cup is 0.095 m from the wrist centre = `LG` + `grip_dz` - the object's
  equator.
- **`arm_6dof(side, reflect, finger_effort:=6.0)`** - the arm. `reflect` mirrors the mount in y;
  `finger_effort` sets both fingers' and both tips' effort limits for that hand.

The chain it builds (`<s>` = side):

| joint | type | parent -> child | origin | axis | limits | effort, velocity | damping, friction |
|---|---|---|---|---|---|---|---|
| `<s>_j1` | revolute | `base_link` -> `<s>_shoulder_link` | (0.080, ±0.120, 0.140) | z | ±150 deg | 12 N·m, 3.0 rad/s | 0.7, 0.05 |
| `<s>_j2` | revolute | `shoulder_link` -> `upper_yoke_link` | (0, 0, 0.100): shoulder at z 0.240 | y | ±115 deg | 12, 3.0 | 0.7, 0.05 |
| `<s>_j2b` | revolute | `upper_yoke_link` -> `upper_arm_link` | (0, 0, 0) | x | ±175 deg | 12, 3.0 | 0.7, 0.05 |
| `<s>_j3` | revolute | `upper_arm_link` -> `forearm_link` | (L1, 0, 0) | y | ±145 deg | 12, 3.0 | 0.7, 0.05 |
| `<s>_j4` | revolute | `forearm_link` -> `wrist_roll_link` | (L2, 0, 0) | x | ±180 deg | 12, 3.0 | 0.5, 0.05 |
| `<s>_j5` | revolute | `wrist_roll_link` -> `wrist_pitch_link` | (0, 0, 0) | y | ±140 deg | 12, 3.0 | 0.5, 0.05 |
| `<s>_j6` | revolute | `wrist_pitch_link` -> `palm_link` | (0, 0, 0) | x | ±180 deg | 12, 3.0 | 0.5, 0.05 |
| `<s>_finger_<l,r>_joint` | prismatic | `palm_link` -> `finger_<l,r>_link` | (0.030, 0, 0) | (0, ±1, 0) | 0.008-0.065 m | `finger_effort` N, 0.10 m/s | 0.5, 0.1 |
| `<s>_finger_<l,r>_tip_joint` | revolute | `finger_link` -> `finger_<l,r>_tip_link` | (0.080, 0, 0) | (0, 0, ∓1) | 0-0.70 rad | `finger_effort`, 1.5 rad/s | 0.3, 0.05 |

Links and simulated masses: `shoulder_link` riser cylinder r 0.020 m x 0.10 m, 0.16 kg;
`upper_yoke_link` cylinder r 0.022 m x 0.05 m across y, 0.12 kg; `upper_arm_link` box
0.180 x 0.045 x 0.032 m, 0.16 kg; `forearm_link` box 0.180 x 0.038 x 0.020 m (plus an elbow-drum
visual), 0.13 kg; `wrist_roll_link` cylinder r 0.018 m, 0.07 kg; `wrist_pitch_link` sphere
r 0.019 m, 0.07 kg; `palm_link` hub (visual) and plate 0.022 x 0.140 x 0.040 m at x 0.032,
0.11 kg; each finger plate 0.080 x 0.012 x 0.040 m, 0.03 kg; each tip 0.022 x 0.012 x 0.040 m,
0.012 kg. That is 0.904 kg per arm in the model. `MASS_BUDGET_7DOF.md` §2 warns the simulation is
5-10 times light for payload questions and budgets a realistic arm at 1.53 kg (§18a).

The decisions recorded in the file's comments:

- **Joint effort 12 N·m, was 6.0** (on `j1`, and used on every arm joint). The shoulder needs
  2.17 N·m to hold the arm and 3.74 N·m with a 0.5 kg payload, so 6 N·m left 1.6x margin; a saturated
  joint cannot reach its command, which is what "arms did not converge, left_j5 off 0.642" looks like,
  and the errors were worse loaded than unloaded (E26). The comment stresses it is a limit, not a
  command. `MASS_BUDGET_7DOF.md` §3 later found the wrists over-specified about 25 times (0.54 N·m
  needed), and STORY §11 identifies wall-clock waits as "almost certainly" the real cause of the
  convergence fault; the simulated limit stays at 12 on every joint.
- **`upper_yoke_link`** - exists only to give `j2b` a child: the housing the roll actuator turns in,
  0.12 kg sitting on the roll axis, so it adds nearly nothing to the shoulder pitch torque while
  still counting against the 5 kg Kobuki budget.
- **`j2b`, the shoulder roll - the seventh axis.** It rolls about the upper arm's own axis, so it
  does not move the elbow (which stays L1 along local x); it turns the plane the forearm swings in -
  the elbow-swivel redundancy a 6-DOF arm lacks. Six axes reach that circle at two points only;
  elbow-up collides arm-to-arm at the coaxial 90 deg pose and elbow-down enters the base on the
  descent, with a 207 deg jump between them. Measured with the box-decomposed collision model, 6 DOF
  also put the finger inside its own forearm on 23 of 94 arm-poses (worst -19.6 mm). Placed at the
  shoulder because added mass there loads nothing downstream (DESIGN_7DOF §1-2, STORY §8-9,
  `MASS_BUDGET_7DOF.md` §3).
- **Forearm 20 mm thick, not 28 - a clearance decision.** The hand folds back against its own
  forearm when the wrist bends past about 100 deg, the whole descent after the flip; at 28 mm that
  contact was -2.0 mm on 17 of 37 waypoints even with the swivel free, because the swivel cannot
  move the forearm out of the path of the hand on its own end. At 20 mm it is +2.0 mm, stable to
  about 0.2 mm across 3, 5 and 7 capsules per row. Lengthening `LG` to 0.080 instead made it worse
  (-0.5 mm). The suite removes the swivel and restores the 28 mm forearm in turn and requires failure
  (`test_the_seventh_axis_is_necessary_and_so_is_the_thinner_forearm`, DESIGN_7DOF "Attribution").
  The cost: 36 % of the bending stiffness, so the forearm must be metal (`MASS_BUDGET_7DOF.md` §6a).
- **Spherical wrist** - the three wrist joints share one origin so their axes intersect; that is
  what decouples position from orientation in the IK.
- **Wrist force/torque sensor** (`<gazebo reference="<s>_j6">`) - `<s>_wrist_ft`, 100 Hz, topic
  `/ft/<side>`, measured in the child frame, parent to child. On `j6` it sees the whole wrench passed
  to the palm, fingers, payload and any contact. A position controller cannot feel that it is
  pressing on something; this can. Used by `check_wrist_load` and by the protective stop in
  `send_pair` (`force_warn_n` 15, `force_abort_n` 30).
- **`finger(side, fprefix, faxis, finger_effort)`** (nested macro) - one finger. Called twice per
  arm: `l` with `faxis` +1 and `r` with `faxis` -1.
  - *Proximal plate, 0.080 m long starting 0.030 m out*, so its tip is 0.110 m from the wrist
    centre, 0.040 m past the grasp point. The comment keeps the history in both directions: too long
    (tips 0.049 m past, 9-19 mm below the floor: E2) and too short (tips 0.015 m past plus the
    0.025 m `grip_dz` put them 10 mm above the object's axis, all contact on the upper curve,
    a 5 N downward wedge and 1.27x friction margin: E29, spotted by the operator). Now the fingers
    span z 0.030-0.110 about an axis at 0.045 and straddle the widest point: no wedge, self-centring,
    about 2.7x margin, 30 mm of floor clearance. Consequence: `close` = 0.048 for every 90 mm object
    (E21).
  - *Suction-cup visual* - a disc r 0.015 m, 4 mm thick, at x `RIDGE_X_CUP`, flush with the pad face.
    It is a URDF `<visual>` on the link because, written in URDF syntax inside a `<gazebo>` block,
    Gazebo could not parse it and silently dropped it, so the cups never existed; its old `rpy`
    (0, pi/2, 0) also stood it 15 mm proud of the pad. Visual only: in simulation the "suction" is
    the DetachableJoint on the left palm (see `gazebo_plugins.xacro`).
  - *Distal phalanx* (`<s>_finger_<l,r>_tip_link`, hinged at the plate's far end) - the rigid plate
    cannot wrap: the equator sits `grip_dz + LG` = 95 mm down the finger and the plate stops at
    110 mm, so every change to the plate only rearranged contact above the equator. A hinged segment
    curling inward lets the tips reach below the equator without pushing the plate into the floor, so
    two fingers close into a basket rather than a pinch (the principle of the Robotiq 2F-85 and Festo
    DHAS). In hardware one tendon and a return spring would drive it; here the curl is commanded in
    step with the closure because passive spring joints are not dependable across Gazebo physics
    engines. The coupling is `TaskBase.grippers()` / `_curl_for()` in `node_base.py` (the comment's
    "task_node.py" predates the split). It curls to `arm_commander.CURL_CLOSED` = 0.637 rad, not the
    0.80 first tried, which put the tips 5.9 mm inside the bottle and levered it off the pads
    (STORY §5); flat objects are not curled at all (STORY §8). STORY §3 speaks of a 30 mm segment; the
    link built here is 22 mm (`collision.DISTAL_L` = 0.022).
  - *Tip joint* - axis (0, 0, -faxis) about the object's axis, signed so positive always curls
    inward; 0-0.70 rad; mu 2.2 on the tip link.
  - *Prismatic finger joint* - the effort history: 30 N -> 8 N -> 3 N, because fingers commanded past
    the surface stall at the effort limit and 32 N across four fingers, 0.30 m ahead of the axle,
    tipped the base onto its casters at every grasp and release (E4); then 6 N, justified by
    measurement (the worst single-hand requirement, 0.110 N·m, gets 2.4x at 6 N against 1.23x at 3 N).
    The comment's references to "ridges" are history - the ridged jaw was removed. **Asymmetric by
    design**: left (grips) 2 x 6.0 N x mu 2.2 = 26.4 N; right (supports) 2 x 1.5 N x 2.2 = 6.6 N,
    which slips before it fights, so the closed chain becomes a friction clutch with the internal
    force capped by construction; slip is measured against the left hand. Limits 0.008-0.065 m.
  - *Gazebo block on the finger link*: mu1 = mu2 = 2.2, standing in for Shore A 30 silicone (the
    comment says honestly that the real benefit, conforming to the surface, cannot be simulated); the
    pad-length note, which says 0.060 m (was 0.030) and derives 0.36 N·m of tipping resistance - but
    the plate now built is 0.040 m along the object's axis, matching `node_base.PAD_HALF_LEN` = 0.020,
    so the note's figure is out of date; the suction rationale (a 30 mm bellows cup at -60 kPa holds
    42 N against a 4.41 N object, 9.6x, sealing wherever it lands, flush so pad, cup and tip bear
    together); the flat-pad note (the ridged jaw existed for a one-hand-off-centre load case that no
    longer exists, and removing it gave back 6 mm of barrier clearance in section A and made this
    file shareable again).
  - *Contact sensor* `<s>_finger_<l,r>_contact` - 50 Hz on the collision `<link>_collision`, topic
    `/contact/<s>_finger_<l,r>` (which Gazebo ignores; see the launch files). It replaced inferring
    contact from how far short a finger stalled, and one per finger makes "one hand gripping, the
    other on air" visible.

#### `urdf/mast_sensors.xacro` - the mast, the LiDAR, the mast camera (and the workspace camera in C and D)

- **`mast_sensors`** - the macro, called once from `robot.urdf.xacro`.
  - `mast_link` on the fixed `mast_joint` at (-0.100, 0, 0.140): two rods, radius 0.020 m and
    `lidar_z - 0.015 - deck_top_z` = 0.525 m tall, at y ±0.099; a crossbar 0.05 x 0.26 x 0.03 m
    joining their tops; a thin camera bracket (visual). Collision is the two rods and the crossbar;
    0.45 kg. The rods were 0.012 m radius; once the LiDAR moved to 0.68 m they were 0.525 m tall and
    looked like wire. The comment also records that `collision.py` once modelled one rod on the
    centreline and was blind to the real posts; `collision.MAST_Y` = 0.099 now models both.
  - `lidar_link` (cylinder r 0.035 m, 0.15 kg) fixed at (-0.100, 0, 0.68); the in-file heading
    "@ 0.46 m" is stale. Sensor `lidar`, type `gpu_lidar`: topic `scan`, frame `lidar_link`, 10 Hz,
    360 samples over -pi..pi (1 deg), range 0.12-8.0 m at 0.01 m. The objects are at most 0.24 m
    tall, so at this height the walls are the only thing it can see, which is what keeps the line
    fit clean (world comments).
  - `camera_link` (box 0.03 x 0.08 x 0.03 m, 0.08 kg) at (-0.075, 0, 0.420), pitched 0.2618 rad
    down. Sensor `camera`: topics `camera` / `camera_info`, 15 Hz, horizontal FOV 1.204 rad (69 deg),
    640 x 480 RGB, clip 0.05-15 m. Bridged in every section; only navigate uses it, to look across
    the room.
  - Workspace camera, **perceive and navigate copies only**: `workspace_cam_link` (box
    0.035 x 0.070 x 0.030 m, 0.08 kg) at (0.05, 0, 0.62) pitched 1.244 rad (71 deg) down, on a
    cosmetic `cam_boom_link` (visual 0.230 x 0.020 x 0.016 m, 0.10 kg, no collision) at
    (-0.10, 0, 0.445). Sensor `workspace_cam`: topics `workspace_cam` / `workspace_cam_info`, 15 Hz,
    same optics, clip 0.05-5.0 m. The comment's reasons: the mast camera cannot see anything inside
    about 0.30 m (its field of view plus the deck in the sight line) and the objects sit at 0.26 m;
    from here the sight line clears the deck edge by 10 cm, the ground footprint covers x 0.05-0.69,
    and the workspace is at about 1.4 mm/px against a 12 mm grasp need. Looking down also removes
    the old forward-camera fault of back-projecting a blob's bottom row, which saturated once the
    object left the frame (STORY §13-14).

#### `urdf/ros2_control.xacro` - the hardware interface, and why the arms load parked

- **`ctrl_joint(name, init:=0.0)`** - one arm joint: a `position` command interface and `position`
  (with `initial_value` = `init`) and `velocity` state interfaces. **Position only**: a velocity
  command interface added as feedforward made tracking worse (worst wrist errors 0.299 / 0.256 /
  0.213 rad became 0.621 / 0.513 / 0.470), because `gz_ros2_control` applies both a position target
  and a velocity target to one joint and they fight (STORY §3).
- **`finger_if(name, init:=0.060)`** - the same interfaces for a finger or tip joint.
- **`bimanual_ros2_control`** - one `ros2_control` system `GazeboSimSystem`, plugin
  `gz_ros2_control/GazeboSimSystem`, `position_proportional_gain` = 1.9.
  - **The gain.** Joint velocity = gain x position error, proportional only; there is no PID anywhere
    in this robot, and at 1.9 every joint is a 0.53 s first-order lag (STORY §3). 1.0 converged too
    slowly, 4.0+ saturated the velocity limit and rang, and 6.0 (tried because it tracked about
    3 times better on paper) made the arm ring so that the base shook and the robot walked,
    observed twice on 2026-09-20. "GAIN 1.9, AND LEAVE IT THERE", coupled with joint damping 0.7 and
    the 200 Hz controller rate. The comment names a second weld on the right palm as the fix for
    tracking error; no such weld exists in `gazebo_plugins.xacro` - the weak right hand is what was
    built instead.
  - **The initial values are the parked pose.** Every arm joint used to load at 0.0 - both arms
    straight out, hands at r = 0.524 m, 0.35 m outside the base - so the first command was a
    126 deg step. On 2026-09-20 that whipped the arm (36.8 N at an empty wrist 4.4 s in), the
    protective stop held it extended, `face()` rotated the base with both arms out, the bottle ended
    3.153 m away and the wall fit fell from 165 beams to 9 (STORY §3, "The startup windmill"). Now:

    | joint | j1 | j2 | j2b | j3 | j4 | j5 | j6 |
    |---|---|---|---|---|---|---|---|
    | left | -0.6202 | -1.9871 | 0.0000 | 1.6451 | 0.0000 | 1.9129 | -2.1910 |
    | right | 0.6202 | -1.9871 | 0.0000 | 1.6451 | 0.0000 | 1.9129 | -0.9505 |

    These are `motion.TRAVEL_LEFT` / `TRAVEL_RIGHT`; `j2b` at zero is the old planar arm, so the
    parked pose did not move when the axis was added. Guarded by `test_the_arms_load_already_parked`,
    which pairs values by joint name because a positional list would pair `j3` with the roll.
  - Four proximal finger joints at 0.060 m and four distal tip joints at 0.0 ("commanded in step
    with the proximal closure").

#### `urdf/gazebo_plugins.xacro` - drive, grasp, ground truth and the controller plugin

- **`bimanual_gazebo`** - the macro holding every model-level Gazebo plugin:
  - **DiffDrive** (`gz-sim-diff-drive-system`): `left_wheel_joint` / `right_wheel_joint`, separation
    0.230 m, radius 0.038 m, command `/cmd_vel`, odometry `/odom` at 50 Hz, transforms on `/tf_gz`
    (frame `odom` -> `base_footprint`), `max_angular_acceleration` 1.5. The fixed-base sections only
    rotate in place with it, plus the short corrective drives of `recentre()` when drift exceeds the
    25 mm deadband. There is no linear acceleration limit; `MASS_BUDGET_7DOF.md` §18d recommends
    `max_linear_acceleration` 1.0 for the driving section and records it as not yet applied.
  - **`grasp_joint(obj)`** (nested macro) - a `DetachableJoint` from `left_palm_link` to model
    `obj`'s link `link`, with topics `/grasp/<obj>/attach`, `/grasp/<obj>/detach` and
    `/grasp/<obj>/state`. `<suppress_initial_attach>true` is essential: by default the plugin
    attaches at start-up, so every object hung welded to the palm from t = 0, gravity did nothing,
    the later attach was a no-op on a frozen garbage pose, and three objects on one palm fought the
    controllers (E1). This joint is the "suction" of `grasp_mode: suction`: only the left, holding
    hand carries it. Instances: `bottle`, `box` (reorient); `bottle`, `box`, `can` (the other three).
  - **PosePublisher for the robot** - model pose only, 20 Hz, `static_publisher` false, on
    `/model/<robot model>/pose`. For checks only; the node never steers by it. A 10 mm localisation
    bias (the wall constants were wall centres, not faces) aimed every grasp off the object and
    nothing could measure it, because a centring check in the wall-fit frame is biased by the same
    amount; `LOCALISATION CHECK` and `CENTRING` compare with this instead (STORY §10).
  - **`gz_ros2_control-system`** - loads `config/controllers.yaml` from this package and repeats
    `position_proportional_gain` 1.9.

#### `config/controllers.yaml` - the controller manager

- `controller_manager`: `update_rate` 200 Hz, `use_sim_time` true; declares
  `joint_state_broadcaster`, `left_arm_controller` and `right_arm_controller`
  (`JointTrajectoryController`) and `gripper_controller` (`JointGroupPositionController`).
- `left_arm_controller` / `right_arm_controller`: joints `j1, j2, j2b, j3, j4, j5, j6` for that side -
  not j1..j7, the order `ik.solve()` returns and `arm.xacro` builds; `position` command, `position`
  and `velocity` state; `allow_partial_joints_goal` false; `allow_nonzero_velocity_at_trajectory_end`
  true; `constraints` `stopped_velocity_tolerance` 0.5, `goal_time` 0.0.
- `gripper_controller`: eight joints, the four proximal fingers then the four distal tips, because
  `grippers()` publishes eight values - the closure, then the coupled curl. A group position
  controller forwards its command straight through, which is why `grippers()` ramps every change
  (E5).

---

### reorient-7dof - section B's own code

Section B stands each lying object upright where it lies, both hands on it from the grasp until it
stands on its surface. The base never translates on purpose: it rotates to face each object and
recentres only beyond the deadband. Object geometry comes from `config/objects.yaml`, not from
perception. `reorient_behavior` is the source of truth for both the "all" and "flip" groups of the
shared files, so most of what runs here is documented with the shared code; what belongs to this
section alone is the task node (147 lines), its configuration, its launch file, its world and its
object models.

It replaced `reorient-new` (6 DOF, a 70 deg handover, and a 1559-line `task_node.py` holding every
primitive). `reorient-new` holds the only result confirmed in Gazebo with both objects upright
(2026-09-23, STORY §5, §8); the 7-DOF section's Gazebo runs of 24 and 27 September are described
under "What broke" below.

#### `reorient_behavior/task_node.py` - `TaskNode(FlipTask)`, finding each object from the config

The node the launch file starts as `task_node`. It finds each object from the configuration, aims at
it, resolves the grasp frame, and hands it to the shared stand-up (`FlipTask.stand_up()`,
`flip_task.py`). Everything else - time, grippers, grasp and release, checks, localisation, planning
and sending legs - is inherited from `TaskBase` in `node_base.py`.

ROS interfaces (all set up by `TaskBase.__init__`): publishes `/cmd_vel`,
`/left_arm_controller/joint_trajectory`, `/right_arm_controller/joint_trajectory`,
`/gripper_controller/commands`, `/verify/run` and `/grasp/<obj>/attach|detach` for each object in
`order`; subscribes `/odom`, `/joint_states`, `/imu`, `/ft/left`, `/ft/right`,
`/contact/<s>_finger_<l,r>` (4), `/scan`, `/model/reorient_bimanual/pose`, `/model/<obj>/pose` and
`/grasp/<obj>/state`; runs on `/clock` (`use_sim_time`). Parameters: every key of the `task_node`
block of `objects.yaml` (listed in the next module), plus `autostart` (from the launch file),
`robot_model` (default `ROBOT_MODEL`), and three keys this config leaves at their `TaskBase`
defaults: `reach_max` 1.0 m (no clamp), `position_deadband` 0.025 m and `drive_speed` 0.08 m/s.

- **`TaskNode`** - the section's node class. `ROBOT_MODEL = 'reorient_bimanual'` is the Gazebo model
  name, and must equal the `-name` the launch file spawns with, because the robot's ground-truth
  topic is `/model/<ROBOT_MODEL>/pose`.
  - **`__init__()`** - runs `FlipTask.__init__` (which runs `TaskBase.__init__` and reads the flip
    parameters), then `self.start()`, which launches the task thread (`_safe_run` -> `run`) unless
    `autostart` is false. `TaskBase.start()`'s docstring requires it to be the last call in a
    section's `__init__`.
  - **`object_params(n)`** - the shared per-object keys (`length`, `axis_yaw`, `close`,
    `half_width`, `round`, `cz`, `surface_z`, `mass`, and FlipTask's `upright_cz`) plus this
    section's `azimuth`, the world heading to face (degrees in the config, radians here).
  - **`_object_capsules(name, standing_at=None)`** - the section's world model: one object as exact
    obstacle solids in the base frame (the name survives from when they were capsules). If the object
    is standing - at `standing_at`, or where this node put it (`self.placed`) - it is a vertical
    cylinder or box at height `surface_z + upright_cz`; otherwise it lies where the config says, at
    world (reach cos az, reach sin az), axis `axis_yaw - heading`, height `surface_z + cz`. Called by
    `FlipTask.plan_cycle()` for the handled object (lying and standing) and every other object, so
    the planner keeps the arms off all of them. Every height is above the object's own surface.
  - **`cycle(name)`** - one object, phase 1/9 here and 2/9 to 9/9 inside `stand_up()`. Clears the
    per-object digest, parks, recentres, then **gates on a confirmed heading**: if `face(azimuth)`
    cannot confirm it, it aborts, because in this section a heading error becomes final tilt one for
    one (the flip turns the object about the axis perpendicular to its own). It then **gates on a
    position fix**: `aim()` relocalises off the walls and converts the object's world position to the
    base frame; no fix, no grasp. `check_localisation()` compares the fix with ground truth. Only
    then is `psi_pick = base_frame_yaw(axis_yaw)` computed. **That ordering is the box bug**: `psi`
    was computed before `face()`, with the pre-turn heading; for the bottle (azimuth 0) the error was
    0.00 deg, for the box (azimuth -55) 53.33 deg, putting each hand 67 mm from its end - hidden
    because the only object that had worked was the one where the bug is arithmetically invisible
    (STORY §3). It calls `stand_up(name, xy, psi_pick, start, yaw_world_deg, note)` with the
    object's ground-truth position before it is touched (for the drift check), `azimuth + 90 deg` as
    the world axis the yaw leg should produce, and a log line giving the grasp frame in base and
    world terms. The two orderings in the module docstring must not be swapped: close first, attach
    second; release just above the surface and settle with the fingers shut.
- **`main(args=None)`** - `node_base.spin(TaskNode, args)`: init, spin, clean Ctrl-C shutdown.

#### `reorient_behavior/config/objects.yaml` - every parameter

One file, two blocks, keyed by node name; the launch file gives it to both nodes. Several comments
are older than the values under them and are noted.

`task_node` block:

| parameter | value | read by | meaning, and why |
|---|---|---|---|
| (block comment on `close`) | - | - | says `close` = 0.045 and an 8 N effort; both are history (now 0.048 and 6 / 1.5 N) |
| `reach` | 0.30 m | TaskBase | the station: object 0.30 m ahead. Chosen by sweep against the body-level collision checker (header). Its comment refers to `flip_handover`, which no longer exists |
| `flip_z` | 0.24 m | FlipTask | object centre height during the flip, tied to the arm; `flip_height()` raises it only as far as keeps the turning object 30 mm off its surface |
| `hover_dz` | 0.10 m | TaskBase | hover above the object before descending |
| `open_pos` | 0.065 m | TaskBase | fingers fully open |
| `tilt_warn_deg`, `tilt_abort_deg` | 1.5, 4.0 deg | TaskBase | base-IMU tilt that warns / stops |
| `force_warn_n`, `force_abort_n` | 15, 30 N | TaskBase | wrist force that warns / stops: normal running is under about 5 N and about 56 N would tip the chassis ("derived, not measured") |
| `wall_band` | [0.15, 1.60] m | TaskBase | LiDAR range window for the wall fit |
| `wall_max_rms` | 0.03 m | TaskBase | reject a worse line fit |
| `heading_tol` | 0.004 rad | TaskBase | `face()` tolerance |
| `place_drop` | 0.010 m | TaskBase | suction released this far above the surface; the last 10 mm are settled with the fingers shut so the object is guided down, not pressed in |
| `grasp_mode` | `suction` | TaskBase | `friction`, `weld` or `suction`. The comment block argues for friction first and then records that suction is the mode that stood both objects up in Gazebo (tilt 0.0 deg), with the honest trade that suction makes the second hand not load-bearing |
| `weld_rescue` | false | TaskBase | never convert a failed friction grasp into a pass |
| `slip_warn_mm`, `slip_abort_mm` | 5, 15 mm | TaskBase | slip thresholds: 5 mm is above sensor noise and below the finger clearance, 15 mm means the object is leaving the grip. The comment's "relative to the midpoint of the two hands" is the old measure, which read 15 mm of false slip at 35 deg of flip; slip is now measured in the left hand's frame (STORY §3) |
| `regrasp_attempts`, `regrasp_deeper` | 2, 0.004 m | TaskBase | reclose attempts, and how much deeper each |
| `rotate_speed` | 0.45 rad/s | TaskBase | in-place turn rate (pick-place uses 0.30) |
| `settle_tol` | 0.08 rad | TaskBase | a leg counts as arrived; `settle_arms()` then waits for 0.004 rad |
| `dt_grasp`, `dt_flip`, `dt_travel` | 2.0, 2.5, 1.5 s | FlipTask, TaskBase | seconds per waypoint for empty moves, loaded rotation, and the trips to and from parked - **simulated** seconds |
| `order` | [bottle, box] | TaskBase | two objects at different axis angles so both branches of `left_sign()` run |
| `fixtures` | [back_wall, side_wall] | TaskBase | the static world for the planner, written as the world file writes a `<box>`; `test_the_fixtures_are_the_world` checks them against `reorient.sdf` |
| `back_wall` | centre (-0.46, 0, 0.45), size 0.02 x 0.90 x 0.90, yaw 0 | TaskBase | |
| `side_wall` | centre (-0.18, -0.46, 0.45), size 0.56 x 0.02 x 0.90, yaw 0 | TaskBase | |
| `bottle.round` | true | TaskBase | round cross-section: the distal tips curl |
| `bottle.azimuth` | 0 deg | TaskNode | heading to face |
| `bottle.length` | 0.240 m | TaskBase | grip half separation derived from it: 0.240/2 - 0.035 = 0.085 m |
| `bottle.axis_yaw` | 75 deg | TaskBase | world axis; 75 deg in the base frame at azimuth 0, 15 deg off tangential, inside the ±20 deg grasp envelope; SDF spawn yaw = this + 90 |
| `bottle.mass` | 0.45 kg | TaskBase | as the model; used by the SUCTION and GRASP QUALITY lines |
| `bottle.surface_z`, `cz`, `upright_cz` | 0.0, 0.045, 0.12 m | TaskBase, FlipTask | floor; centre height lying; centre height standing (half its length) |
| `bottle.half_width` | 0.045 m | TaskBase | radius across the closing axis |
| `bottle.close` | 0.048 m | TaskBase | finger command closed on it; the full radius now the fingers straddle the equator (E21) |
| `box.round` | false | TaskBase | flat faces: no curl (at 0.637 rad a tip bites 2.0 mm into a 45 mm cylinder and 16.1 mm into a flat face, the 19 N wrist load and 0/2 pads touching seen on the box) |
| `box.azimuth` | -55 deg | TaskNode | |
| `box.length` | 0.220 m | TaskBase | half separation 0.075 m |
| `box.axis_yaw` | 50 deg | TaskBase | 105 deg in the base frame, 15 deg off tangential the other way |
| `box.mass`, `surface_z`, `cz`, `upright_cz`, `half_width`, `close` | 0.50 kg, 0.0, 0.045, 0.11, 0.045, 0.048 m | | as for the bottle |

The header comment lists an `s` (grip offset) key; there is none - the separation is derived from
`length`. The block also documents `surface_z`: moving an object onto a shelf is a change to
`surface_z` and one fixture, nothing else, up to about 0.14 m at this reach (README, DESIGN_7DOF
28 September). `flip_handover_deg` is gone; `FlipTask` logs that a stale entry is ignored.

`verify_node` block (read by the flip-group verify node): `tilt_tol_deg` 8.0 (tight now the axis is
measured - axis error used to become tilt one for one, which is why it was ever 20), `move_tol`
0.030 m (a clean stand-up drifts less; 100 mm means dragged), `title` "SECTION B VERIFICATION",
`objects` [bottle, box], `bottle` {upright_cz 0.12, surface_z 0.0}, `box` {upright_cz 0.11,
surface_z 0.0} (expected height = surface + upright centre). `settle_recheck_s` 2.0 sits here but the
verify node does not read it; the task node's `check_stands()` reads its own `settle_recheck_s` and,
finding none in its block, uses the same 2.0 s default. Likewise the task node's `tilt_tol_deg` and
`move_tol` come from defaults equal to these values. "Where it started" is the first ground-truth
pose, so the block holds no positions.

Changed from `reorient-new`: `surface_z` and the from-the-surface heights, `fixtures`, `mass`,
`half_width`, `dt_travel`, the verify node's `title` and per-object `surface_z`; `flip_handover_deg`
70 removed.

#### `reorient_gazebo/launch/reorient.launch.py` - bringing up section B

- Key constant: `WORLD = 'reorient'` - the world's name, which appears in the contact-sensor and
  pose-stream topic names.
- **`generate_launch_description()`** - builds the launch:
  - `autostart` argument (default `true`; its description still says "pick-and-place").
  - `AppendEnvironmentVariable GZ_SIM_RESOURCE_PATH` += the package's `models/`, so `model://bottle`
    resolves. Gazebo loads from `install/`, so rebuild clean after editing a world or model (E30).
  - `gz_sim.launch.py` with `-r -v3 worlds/reorient.sdf` (run at once, verbosity 3).
  - `robot_state_publisher` with `robot_description` = the xacro output and `use_sim_time`.
  - `ros_gz_sim create` spawning `reorient_bimanual` from the `robot_description` topic at
    (0, 0, 0.005).
  - `parameter_bridge` - see the side-by-side table below for every topic and why. For each object in
    (`bottle`, `box`), which must match `order` and `objects`: attach and detach (ROS -> Gazebo),
    state (Gazebo -> ROS) and `/model/<obj>/pose`. The contact topics are bridged under the long
    names Gazebo really publishes and remapped to `/contact/<finger>`; `/tf_gz` is remapped to
    `/tf`. A `/world/<world>/pose/info` -> `/model_poses` remap was removed because it silently had
    no effect: `ros_gz_bridge` names its ROS side after the Gazebo topic (E25).
  - `task_node` and `verify_node` from `reorient_behavior`, both given `objects.yaml` and
    `use_sim_time`; the task also gets `autostart`, the verifier `pose_topic` =
    `/world/reorient/pose/info`.
  - **The chain**: `OnProcessExit` handlers start `joint_state_broadcaster` when `create` exits, then
    `left_arm_controller`, then `right_arm_controller`, then `gripper_controller`, each when the
    previous spawner exits, and 3 s after the last one the verify and task nodes. Strictly one after
    another because parallel spawners contend for the controller manager's lock, and the task could
    start while an arm controller was still inactive - silently leaving one arm out of the grasp
    (module docstring).
- **`spawner(name)`** (nested) - a `controller_manager spawner` node for one controller.

Changed from `reorient-new`: only the robot's own pose topic was added to the bridge (and the
docstring, which had been copied from pick-place).

#### `reorient_gazebo/worlds/reorient.sdf` - what the section B world contains and tests

- Physics: 1 ms step, real-time factor 1.0. Systems: Physics, UserCommands, SceneBroadcaster, Imu,
  ForceTorque, Contact, Sensors (ogre2) - the IMU, F/T and contact sensors need their systems.
- A directional `sun`; a 10 x 10 m `ground_plane`, mu 1.0.
- **`walls`** (static): `backwall` box 0.02 x 0.90 x 0.90 m centred at (-0.46, 0, 0.45) and `sidewall`
  0.56 x 0.02 x 0.90 m at (-0.18, -0.46, 0.45) - an L corner behind the robot, the LiDAR's pose
  reference. One wall fixes heading and one distance; two make the whole pose observable. **The
  faces, not the centres, are what `wall_ref.py` must match**: each wall is 20 mm thick centred at
  -0.46, so the face the beams hit is -0.45; using 0.46 biased every fix by 10 mm in x and y and put
  every grasp off the axis (STORY §10). `test_the_wall_constants_are_the_faces_in_the_world` reads
  this file. Walls 0.90 m tall (were 0.60) because the LiDAR moved to 0.68 m.
- `bottle` at (0.300, 0.000, 0.045), rpy (1.5708, 0, 2.8798): lying, axis 75 deg (spawn yaw 165 deg).
- `box` at (0.172, -0.246, 0.045), rpy (1.5708, 0, 2.4435): azimuth -55 deg at radius 0.30 m, axis
  50 deg (spawn yaw 140 deg).
- No shelf and no can: each object is stood up where it lies, which isolates the reorientation.
- What it tests: the fully bimanual stand-up at a fixed station, on two objects whose axes bracket
  tangential by ±15 deg, so both branches of `left_sign()` and the yaw alignment are exercised, with
  the drift, tilt and height scored against ground truth. The header comment is partly stale: it says
  radius 0.26 m and axes tangential, while the poses are at 0.30 m and 15 deg off tangential.

#### `reorient_gazebo/models/` - `bottle`, `box`, `can`

Each is a single link `link` with a PosePublisher; `model.config` points at `model.sdf`.

- `bottle`: cylinder r 0.045 m x 0.240 m, 0.45 kg, orange. `box`: 0.09 x 0.09 x 0.22 m, 0.50 kg,
  green. `can`: cylinder r 0.045 m x 0.200 m, 0.35 kg, blue ("replaces the old bowl: a bowl is too
  short and too shallow to grip by its two ends"). Solid-body inertias; mu 1.5; contact
  soft_cfm 0.001, soft_erp 0.2, kp 1e6, kd 100.
- All share a 45 mm half-width so one `close` fits all, and lie with the centre at 0.045 m - a
  clearance requirement, not decoration. The comment's "fingers reach 0.015 m past the grasp point"
  dates from the short fingers; they now reach 0.040 m past (`collision.py`).
- **PosePublisher** on each model: model pose only, 20 Hz, one plain `gz.msgs.Pose` on
  `/model/<name>/pose`, `static_publisher` false. It exists because the world pose stream delivered
  zero messages on every run with a well-formed spec (E25); a per-model topic needs no entity-name
  matching. `static_publisher` must stay false: "publish on change" is the `dynamic_pose/info` trap,
  where a resting object never appears.
- The `can` is not in this world. Identity: `bottle` and `box` `model.sdf` are byte-identical to the
  perceive and navigate copies; this `can` matches `reorient-new`'s; pick-place's three (and
  perceive's and navigate's `can`) differ from these in comments only (a longer PosePublisher note).
- Package files: `setup.py` installs `config/*.yaml` and the console scripts `task_node` and
  `verify_node`; `setup.cfg` puts them in `lib/reorient_behavior`. The `package.xml` descriptions
  ("analytic 6-DOF IK", and `reorient_gazebo`'s "Section A world") are stale.

---

### pick-place-7dof - section A's own code

Section A picks each object off the floor with both hands, turns the base to its shelf slot,
yaw-aligns it with both hands, and sets it down lying in the slot. No perception, no reorientation:
a bottle picked lying ends lying. Since 28 September everything the cycle is made of comes from the
six "all" files shared with reorient; `pnp_behavior` holds its own `choreography.py` (the pick and
place legs), `task_node.py`, `verify_node.py` and `crosscheck.py`.

It replaced `pick-place-new`, whose task node (953 lines) was its own copy of every primitive and had
drifted: it waited on the wall clock with a 2 s grace, nothing waited for the arms before the fingers
closed, and it never read which objects are flat, so on the box the fingertips curled into the face.
The operator watched the fingers close at the top of the box, holding nothing (STORY §12, README).

#### `pnp_behavior/choreography.py` - the pick legs, the place legs, and what the planner avoids

ROS-free waypoint generation, used by the task node and by the offline suite alike. Each waypoint is
a pair `(left, right)` of `(position, rotation)` hand poses in the base frame. The grasp axis is a
parameter, measured as `axis_yaw - heading`, so heading error cancels; the shelf cradles need the
object tangential, so both arms yaw it at carry height over the slot. The docstring records the
catalogue faults the file must not reintroduce: E19 (arms re-sorted by y mid-motion traded ends, a
170 mm jump), E6 (`grip_dz` above the axis; a scalar here because the object only yaws), E7 (legs
sampled by distance, not a fixed count). The parked pose, `grip_half_separation()`, `left_sign()`,
`HOVER_DZ`, `GRIP_DZ` (0.025 m), `END_CLEAR` (0.035 m), `PARK_SAMPLES` (8), `transit_waypoints()`
and `rise_clear()` are imported from the shared `motion.py`.

Key constants:
- `LIFT_Z` = 0.34 m - object centre height while carried; the arm's, not a surface's. It must clear
  objects lying on the floor and objects already on the shelf (tops at 0.19 m on the 0.10 m shelf).
  Carry 0.30 once struck the object just placed (E10).
- `PLACE_DROP` = 0.016 m - released this far above the resting height: 2 mm above the barrier crest,
  so the object is a free body before it can touch a chamfer.
- `MAX_STEP` = 0.025 m between waypoints; a fixed 4 samples once put 67.5 mm steps on the lift (E7).
- `YAW_STEP` = 4 deg between waypoints while yaw-rotating.
- `CARRY_LEGS` = (`lift`, `carry`, `yaw`, `lower`, `settle`) - both hands hold the object; asserted by
  the suite and the harness.
- `LEAVE_LEGS` = (`rise`,) - the hands next to the object they just let go of.
- `HOME_LEGS` = (`park`,) - the whole arm must keep off the placed object.
- `SLOT_LEGS` = (`lower`, `settle`, `rise`) - the hands work into the slot by design, so its pedestal
  is an obstacle to the arms only.

Functions:
- **`_stations(cx, cy, cz, psi, s, sign_left)`** - the two hand poses gripping an object's ends:
  both hands point straight down with fingers across the axis (`ik.tool_down_fingers_along(psi)`),
  the left at centre + `sign_left` · s · axis and the right at the other end. `cz` is already the grasp
  height. No sorting: the assignment is fixed by `sign_left` (E19).
- **`_n_for(start, end)`** - sample count for a straight leg: the larger hand travel / `MAX_STEP`,
  rounded up, at least 2.
- **`_leg(start, end, n=None)`** - linear interpolation between two station pairs, excluding the start
  and taking the end rotation, so each leg begins at the pose the arm already holds and a seam adds
  no step.
- **`approach_waypoints(cx, cy, gz, psi, s, sign_left, hover_dz=HOVER_DZ)`** - the hover
  `hover_dz` above the grasp, then the descent onto the two ends.
- **`lift_waypoints(cx, cy, gz, psi, s, sign_left, lift_z=LIFT_Z)`** - straight up from the grasp to
  carry height (`lift_z + GRIP_DZ`).
- **`yaw_waypoints(cx, cy, psi_from, psi_to, s, sign_left, lift_z=LIFT_Z)`** - the yaw alignment:
  both hands orbit the object's centre with their tool frames turning with it, sampled by angle
  (`YAW_STEP`) so the step is bounded however large the turn. A genuinely two-armed motion; the
  wrist is what makes it possible.
- **`place_waypoints(cx, cy, pz, psi, s, sign_left, lift_z=LIFT_Z, drop=PLACE_DROP)`** - lowers from
  carry height to `drop` above the resting grasp height, stopping short on purpose so the suction is
  released above the crest (E12b).
- **`settle_waypoints(cx, cy, pz, psi, s, sign_left, drop=PLACE_DROP)`** - the last `drop`, after the
  release, fingers still closed: a chamfer can only steer a free body, and while attached a sideways
  push just fights the position controller, which is the tipping failure.
- **`retreat_waypoints(cx, cy, pz, psi, s, sign_left, half_width=0.045, grip_dz=GRIP_DZ)`** - the
  released hands straight up until the fingertips are `motion.TIP_CLEAR` (60 mm) above the object's
  top, i.e. `motion.rise_clear()` = 0.142 m for a 45 mm half-width. Straight up is the only safe
  direction: the fingers straddle the object and the barriers sit 11 mm outside it. It was a fixed
  60 mm, which left the newly added distal tips 18 mm above the object before a blind trip home.
- **`pick_legs(cx, cy, gz, psi, s, sign_left, hover_dz=HOVER_DZ, lift_z=LIFT_Z)`** - the first half:
  `unpark` (the parked pair, then 8 transit waypoints to the hover), `approach` (the descent), `lift`.
  `unpark` ends at the hover so the arms can settle there before descending; going from parked
  straight into the descent brought the hands down still swinging into line. 25 waypoints for the
  shipped objects.
- **`place_legs(from_xy, to_xy, pz, psi_from, psi_to, s, sign_left, lift_z=LIFT_Z, drop=PLACE_DROP,
  half_width=0.045)`** - the second half, from where the lift left the object back to parked:
  `carry` (starting exactly where the lift ended - the base has turned, and the object with it, so in
  the base frame it has not moved - and shifting it over the slot by whatever the aim corrected),
  `yaw`, `lower`, `settle`, `rise`, `park` (8 transit waypoints to the parked pair).
- **`plan_inputs(legs, close, open_pos, release=None, lying=(), placed=(), others=(), fixtures=(),
  slot=())`** - per waypoint: the finger closure the planner should assume, the obstacle list, and the
  `wide` flag. Fingers are `close` in `CARRY_LEGS`, `release` (just off the object) in `LEAVE_LEGS`,
  `open_pos` otherwise. Obstacles: `others` and `fixtures` for every link throughout; the `slot`
  pedestal for the arms only during `SLOT_LEGS` and for all links otherwise; the handled object
  while lying for all links during `unpark`; once placed, for the arms during `rise` and for all
  links during `park`. `wide` marks `unpark` / `park`, which need the second shoulder solution (the
  parked pose tips the upper arm back over the shoulder, which `asin()` never offers - STORY §11).
  The same rules as the flip group's `plan_inputs`, with the slot and the release closure added.
- **`cycle_halves(reach, cz, place_z, psi_pick, psi_place, length, end_clear=END_CLEAR,
  lift_z=LIFT_Z, drop=PLACE_DROP, half_width=0.045)`** - both halves with the object at the nominal
  (reach, 0): what the node builds when the aim needs no correction. `cz` and `place_z` are absolute
  centre heights.
- **`full_cycle(reach, cz, place_z, psi_pick, psi_place, length, end_clear=END_CLEAR, lift_z=LIFT_Z,
  drop=PLACE_DROP)`** - every waypoint, parked to parked, flattened, for offline validation, with the
  single `sign_left` pinned from the pick yaw. `crosscheck.py` uses it for the E7 step check.
- **`max_step(pairs)`** - the largest distance either hand moves between consecutive waypoints.
- **`is_continuous(pairs, max_jump=1.5 * MAX_STEP)`** - true if no hand jumps more than 37.5 mm. A
  jump is invisible to a reachability check (both ends are reachable) and shows in simulation as a
  lurch.

Changed from `pick-place-new`: the parked pose, `grip_half_separation()`, `left_sign()`, `HOVER_DZ`,
`GRIP_DZ`, `END_CLEAR` moved to `motion.py` (the travel vectors gained `j2b` at index 2);
`PLACE_CLEAR_DZ` (a fixed 60 mm rise) became `rise_clear()`; `pick_legs`, `place_legs`,
`plan_inputs`, `cycle_halves` and the leg-name tuples are new, so the node plans each half as one
path instead of sending phases and jumping home.

#### `pnp_behavior/task_node.py` - `TaskNode(TaskBase)` and the place on the 0.10 m shelf

The section A node. ROS interfaces are `TaskBase`'s (listed under the reorient task node), with the
robot pose on `/model/pnp_bimanual/pose` and three objects in `order`. Parameters: every key of the
`task_node` block of `targets.yaml` below, plus `robot_model` and `autostart`.

- **`TaskNode`** - `ROBOT_MODEL = 'pnp_bimanual'`, matching the launch file's spawn name.
  - **`__init__()`** - `TaskBase.__init__`, then `lift_z` (default `LIFT_Z`), `dt_slow` 1.0 s and
    `dt_fast` 0.7 s per waypoint. Waypoints are 25 mm apart, so these give 25 and 36 mm/s; loaded
    moves stay slower. Simulated seconds. Then `start()`.
  - **`object_params(n)`** - the shared keys plus `pick_azimuth` (default 0), `place_azimuth`
    (default 180 deg), `place_surface_z` (the shelf's top, default 0.10 m) and `grip_dz` (default
    0.025 m). Without `grip_dz` the grasp was aimed at the centre, the palm plate 0.027 m behind the
    grasp point went 18 mm into a 90 mm object, and the reaction lifted the base (E6).
  - **`check_placed(name, azimuth, place_z)`** - `PLACE CHECK`: the ground-truth position split
    along the slot's radial and tangential directions, plus vertical, against 15 / 40 / 20 mm, logged
    "seated" or "*** OFF ITS SLOT ***". Directional because the cradle allows about 11 mm radially
    before an object rides a chamfer while the pedestal forgives far more tangentially; one combined
    number once hid an object hanging 33 mm off its pedestal (E24). Returns true without ground truth.
  - **`_object_shapes(name, placed=None)`** - the world model: one object as exact solids in the base
    frame, lying at its nominal pick position (height `surface_z + cz`, axis `axis_yaw - heading`) or,
    once handled, lying on its slot where this node put it (`self.placed[name]` = world x, y, axis;
    height `place_surface_z + cz`). Round or flat from the config.
  - **`_slot_fixture(wx, wy)`** - the fixture a world point is placed on: the first box whose
    footprint (in its own yaw frame) contains the point and which is under 0.5 m tall, so a pedestal
    is found and a 0.90 m wall never is.
  - **`plan_half(name, legs, lying=(), placed=(), slot_at=None, home=False)`** - plans half a cycle as
    one continuous path with `ac.solve_pairs()`, seeded from where the arms are and pinned at the
    start; with `home` the end is pinned to the exact parked vectors, so no joint-space jump happens
    that the planner did not see. Obstacles come from `choreography.plan_inputs()`: every other object
    (`_object_shapes`), every fixture from `fixture_boxes()`, the slot's pedestal popped out and passed
    as `slot`, the release closure from `motion.release_closure(half_width)`. On success it stores the
    joint solution keyed by waypoint (`self._plan`, looked up by `move()`), logs the count, and prints
    `CLEARANCE` lines: each other object (all links), "<name> as placed" (arms, during `rise`),
    "<name> on the way home" (all links, during `park`), each fixture and the slot by the arms. On
    failure it says so and clears the plan, so `move()` falls back to per-leg planning loudly rather
    than silently.
  - **`cycle(name)`** - one object, floor to shelf, in eight logged phases. Derives
    `s = grip_half_separation(length)` and the heights from the surfaces: grasp `gz = surface_z + cz +
    grip_dz` (0.070 m), resting centre on the shelf `place_z = place_surface_z + cz` (0.145 m), place
    grasp `pz = place_z + grip_dz` (0.170 m).
    - 1/8: park, recentre, `face(pick_azimuth)` - abort if the heading is not confirmed (a 23 deg
      error rotates the grasp line 23 deg and one hand closes on air) - `aim()`, abort without a
      position fix, `check_localisation()`; then `psi_pick = base_frame_yaw(axis_yaw)`, resolved after
      the turn, and `sl = left_sign(psi_pick)` pinned once for every later leg including the yaw
      (E19); `pick_legs()` and `plan_half(..., lying=...)`.
    - 2/8: open, `unpark` (`dt_travel`), `settle_arms` at the hover, `approach` (`dt_fast`) - a
      lagging descent aborts only if `overload()` reports danger - then `settle_arms` at the grasp
      pose (to 0.004 rad, under 2 mm, because a finger meeting the object mid-motion pushes it).
    - 3/8: set `curl_this_object` from `round` and log `JAW [...]` (the box's curl is disabled - the
      fault the operator saw), close to `close`, `check_grip`, `check_grasp_centring`,
      `check_wrist_load`, `check_base_level`, `friction_margin`, then `engage_grasp()` (the suction
      attaches second); abort if not confirmed.
    - 4/8: `lift` (`dt_slow`), `check_lifted`.
    - 5/8: recentre, `face(place_azimuth)` (only a warning if unconfirmed, because aborting while
      carrying would drop the object), `aim()` (nominal slot if no fix); `psi_place =
      base_frame_yaw(place_azimuth + 90 deg)` - tangential to the slot - while the object, which
      turned with the base, is still at `psi_pick` in the base frame; `place_legs(xy, qxy, pz,
      psi_pick, psi_place, ...)`; the placed shapes at the slot's world point;
      `plan_half(..., placed=..., slot_at=..., home=True)`.
    - 6/8: `carry`, `yaw`, `check_yaw` against the tangential world angle,
      `check_both_hands_holding`.
    - 7/8: `lower`, `release_grasp()` 2 mm above the crest (the fingers squeeze first in suction
      mode), 0.3 s, `settle` on friction, then open only to `release_closure()` with the tips
      straightened - opening fully would swing the fingertips 20 mm out into barriers 11 mm away, and
      a half-curled tip would hook under a round object and lift it; `check_base_level`,
      `check_wrist_load`, `check_placed`; record `self.placed[name]` so later cycles treat it as an
      obstacle.
    - 8/8: `rise` (`dt_fast`), open fully in the air, `park` (`dt_travel`) - the plan ends at the
      parked pose, so the final `travel_pose()` is a no-op - and the abnormal-event digest.
- **`main(args=None)`** - `spin(TaskNode, args)`.

Heights on the shelf: the carried object's underside is at 0.295 m against placed tops at 0.190 m;
the release is at resting grasp height + 0.016 m, the object's underside 0.116 m against the
0.1143 m crest; the settle takes the last 16 mm.

#### `pnp_behavior/verify_node.py` - scoring section A: on its slot, and tangential

The machine-checkable result for section A: reads each object's actual pose out of Gazebo when the
task publishes `/verify/run` (and on Ctrl-C) and prints PASS/FAIL per object. It **differs from the
flip group's verify node** used by reorient, perceive and navigate: that one asks whether each object
is upright, on its surface and within `move_tol` of where Gazebo first reported it; this one asks
whether each object lies on its configured slot, split radially and tangentially, and whether its axis
is tangential to that slot. Expectations come from the config (`place_azimuth`), not from a
first-seen start.

Node `verify_node`. Subscribes `pose_topic` (`TFMessage`; default `/model_poses`, the launch passes
`/world/pick_place/pose/info`), `/model/<obj>/pose` (`PoseStamped`) per object, and `/verify/run`
(`Empty`). Parameters: `reach` 0.30, `tol_radial` 0.015, `tol_tangential` 0.040, `tol_z` 0.020,
`tol_yaw_deg` 12.0, `objects`, and per object `place_azimuth`, `place_surface_z`, `cz`.

- **`axis_from_quat(x, y, z, w)`** - the horizontal angle of the object's long axis (local +z, the
  third column of its rotation matrix), folded into [0, 180) because an axis is a line. The flip
  group's function of the same name returns the full 3-D axis vector, because it measures tilt.
- **`_matches(frame, name)`** - whether a TF frame from the world stream belongs to model `name`:
  Gazebo may scope it as `bottle`, `bottle::link` or `bottle/link`, and matching only the bare name
  reported "NO POSE RECEIVED", indistinguishable from a broken bridge. Same logic as the flip group's.
- **`VerifyNode`** - the node.
  - **`__init__()`** - reads the parameters through the nested helper **`p(name, default)`**
    (a parameter's value, or the default if unset or undeclared); builds per object the expected
    `x`, `y` at `reach` on `place_azimuth`, `z = place_surface_z + cz` (on the shelf, from its
    surface), the azimuth and the tangential axis `(az + 90) mod 180`; subscribes both ground-truth
    sources into two separate dicts (a single dict with a priority rule once froze a stale fallback
    value); subscribes `/verify/run`; arms a 12 s one-shot probe.
  - **`_on_model_pose(name, msg)`** - primary source: stores position and quaternion; the topic name
    identifies the object.
  - **`_on_poses(msg)`** - fallback: records every frame name seen and stores poses whose frame
    matches an object.
  - **`pose_of(name)`** - the best pose and its source; primary wins.
  - **`_first_check()`** - one-shot, 12 s in: says whether ground truth is arriving on either source,
    so a silent bridge shows in the first seconds rather than after a whole run.
  - **`_on_run(_msg)`** - calls `report()`.
  - **`report()`** - "SECTION A VERIFICATION": per object the radial, tangential and vertical error
    against the directional tolerances, then the axis against the tangential angle (yaw error folded
    to 0-90), PASS only if all hold, and the source used; if any object has no pose, a diagnosis
    naming the missing ones, the frames the world stream did deliver, and what to check (bridge
    running, PosePublisher plugin loaded). Ends "RESULT: n/3 objects placed correctly".
- **`main(args=None)`** - init, spin; on Ctrl-C or external shutdown it still reports; a
  `RuntimeError` raised by `take_message()` while the context shuts down is swallowed only if ROS is
  no longer running.

Changed from `pick-place-new`: the expected height was a configured `place_z` (default 0.21); it is
now `place_surface_z + cz`; the shutdown handling gained `ExternalShutdownException` and the
`RuntimeError` guard.

#### `crosscheck.py` - the redesign checked against `ERROR_CATALOGUE.txt`

A script, run from `src/pnp_behavior` (`python3 crosscheck.py`), that re-checks every catalogued
fault against the **shipped** files - URDF, world, shelf, launch, config and source text - rather
than test fixtures, and prints one line per check. It reuses the offline suite's own planning
(`import test_task as T`: `_object_dict_keys()` and `_planned()`), so the full-cycle check uses the
plan the node makes. The version in `ERROR_CATALOGUE.txt` (32/33, E29 open) is the older section A's;
this one ran 43/43 clear for this guide.

Module-level names: `BEH`, `GZ` (the behaviour and gazebo package paths); `CFG` (targets.yaml text),
`NODE` (this task node), `TASK` (the task node plus the shared `node_base.py` - what the node is made
of), `CHO`, `VER`, `SHELF`, `WORLD`, `ARM`, `PLUG`, `LAUNCH`, `ROBOT` (file texts); `results`;
`OBJS` = bottle, can, box; `GRIP_DZ`, `CZ` and `GZ_H` (grasp height) read from the config.

- **`chk(eid, what, ok, detail)`** - appends one result.
- **`yaml_f(key, block=None)`** - the first number following `key:` in `targets.yaml`, optionally
  inside one object's block, by regular expression.

The checks, in order: E1 `suppress_initial_attach` present; E2 plate fingertip above the floor
(z 0.030 m); E3 the fingers close before `engage_grasp()`; E4 both finger efforts at most 8 N; E26
arm efforts have headroom (12 N·m); E5 the gripper ramps; E6 palm underside above the object top
(+7.0 mm); E7 largest waypoint step within 37.5 mm (35.1 mm); E8 travel poses present; E19 no y-sort,
`left_sign()` used; E12 barriers 0.260 m; E11 pedestal 0.18 m radially; E9 three slots for three
objects; E10 carried underside above placed tops; E12b release before settle; E13 grasp angle from
the measured heading; E20 recentre deadband and averaged fixes; E21 per object, finger penetration
1-4 mm (bottle 4.0, can and box 3.0); E22 every object key read is set; E23 every `ch.` call has a
valid arity (checked with `ast` and `inspect`); E24 directional verify tolerances; E25 per-object
PosePublisher and bridge; E28 a target on the 180 deg branch cut is accepted because `face()` closes
on `norm_ang()` of the error (the can's slot is at 180 deg; "the harness drives the can through
it"); E29 the plate reaches 15 mm below the axis; N1 each pick yaw inside the ±22 deg envelope with
body clearance; N2 each rotating object clears the mast; N5 each world spawn yaw matches the
config's `axis_yaw`; BOX the curl is gated by cross-section, the arms settle at the hover and the
grasp before closing, and every wait is on simulation time; SHARED every "all" file matches the
manifest; CYCLE each object planned parked -> shelf -> parked with body clearance above 8 mm
(+24.0 mm; 57, 54 and 57 waypoints), and the rise off a placed object is derived (142 mm).

#### `pnp_behavior/config/targets.yaml` - every parameter

The "grasp-target contract": everything the manipulation code needs about an object (centre, axis,
size), supplied here by config and later by perception. The header's "long axis lateral (90 deg in
base frame)" predates arbitrary pick yaw; the objects now present at 72, 96 and 108 deg.

`task_node` block:

| parameter | value | meaning, and why |
|---|---|---|
| `reach` | 0.30 m | object and slot radius |
| `reach_max` | 0.315 m | ceiling on the aim radius; at L = 0.180 the reach limit is 0.360, so this is a backstop, not a binding limit |
| `lift_z` | 0.34 m | carry height, see `LIFT_Z` |
| `hover_dz` | 0.10 m | |
| `open_pos` | 0.065 m | inner face at 0.059 m, 14 mm clear of a 45 mm half-width while descending |
| `rotate_speed` | 0.30 rad/s | slow, so less wheel slip for the heading fix to correct |
| `heading_tol` | 0.004 rad | reachable because heading comes from the wall |
| `tilt_warn_deg`, `tilt_abort_deg`, `force_warn_n`, `force_abort_n` | 1.5, 4.0 deg, 15, 30 N | protective stop, as in reorient |
| `wall_band`, `wall_max_rms` | [0.15, 1.60] m, 0.03 m | wall fit |
| `position_deadband` | 0.025 m | below this `recentre()` does nothing - the direction of a smaller correction is noise (E20) |
| `drive_speed` | 0.08 m/s | the corrective drive |
| `place_drop` | 0.016 m | release 2 mm above the 0.1143 m crest; the last 16 mm are the settle |
| `settle_tol` | 0.08 rad | leg arrival; the arms are also settled to 0.004 rad before the fingers close |
| `grasp_mode`, `weld_rescue` | `suction`, false | the same grasp as reorient: close first, ease off while carrying, squeeze before release |
| `slip_warn_mm`, `slip_abort_mm`, `regrasp_attempts`, `regrasp_deeper` | 5, 15 mm, 2, 0.004 m | as reorient |
| `dt_slow`, `dt_fast`, `dt_travel` | 1.0, 0.7, 1.5 s | simulated seconds per waypoint (were 2.5 and 2.0 in `pick-place-new`) |
| `order` | [bottle, can, box] | three objects (the 6-DOF section ran two) |
| `fixtures` | [back_wall, side_wall, ped1, ped2, ped3] | the walls and the three pedestals as boxes; the 14 mm ramps are left out (only hands placing into a slot come near them, covered by the shelf tests); checked against the shelf model by `test_the_fixtures_are_the_world` |
| `back_wall`, `side_wall` | as in reorient | inside the shelf model here |
| `ped1` | centre (-0.1928, 0.2298, 0.05), size 0.18 x 0.32 x 0.10, yaw 130 | slot at 130 deg |
| `ped2` | centre (-0.3, 0, 0.05), same size, yaw 180 | slot at 180 deg |
| `ped3` | centre (-0.1928, -0.2298, 0.05), same size, yaw 230 | slot at 230 deg |

Per object (`bottle` / `can` / `box`): `pick_azimuth` 0 / 55 / -55 deg; `place_azimuth` 130 / 180 /
230 deg (the can's 180 sits on the angle wrap, so the shortest turn is ambiguous in sign; `face()`
converges either way); `length` 0.240 / 0.200 / 0.220 m (half separations 0.085 / 0.065 / 0.075);
`axis_yaw` 72 / 151 / 53 deg (base-frame 72, 96 and 108 deg: 18 deg off tangential, 6 deg off, and
18 deg off the other way, inside the ±22 deg envelope; spawn yaw = axis + 90 deg); `mass` 0.45 / 0.35
/ 0.50 kg (`test_config_masses_are_the_models`); `round` true / true / false (the box's tips must not
curl into its faces); `half_width` 0.045; `surface_z` 0.0 (the floor); `place_surface_z` 0.10 (the
shelf top); `cz` 0.045 (centre above either surface, lying); `close` 0.047 / 0.048 / 0.048 (the
bottle's is sized from the widest point the plate reaches, E21); `grip_dz` 0.025 (must match
`motion.GRIP_DZ`, `test_config_grip_dz_matches_the_choreography_constant`).

`verify_node` block: `reach` 0.30; `tol_radial` 0.015, `tol_tangential` 0.040, `tol_z` 0.020 - a
circular `tol_xy` could not express that radially the cradle gives 11 mm while tangentially the
0.32 m pedestal holds a 0.24 m object with room; `tol_yaw_deg` 12 (the object must end tangential, the
point of the yaw alignment); `objects`; per object `place_azimuth`, `place_surface_z` 0.10, `cz`
0.045. Every key is read by its node (`test_every_config_key_is_loaded_and_every_loaded_key_is_configured`).

Changed from `pick-place-new`: shelf 0.170 -> 0.100 m, `place_z` 0.215 replaced by
`place_surface_z` + `cz`; slots 160/180/200 deg in the old comment are 130/180/230; `fixtures`,
`round`, `half_width`, `mass`, `surface_z` added; the grasp block (suction, slip) added; `dt_*` in
simulated seconds; `position_tol` dropped; the can restored.

#### `pnp_gazebo/launch/pnp.launch.py` - bringing up section A

Structurally the same as `reorient.launch.py` above (including **`generate_launch_description()`**
and the nested **`spawner(name)`**), with `WORLD = 'pick_place'`, the packages `pnp_gazebo` /
`pnp_description` / `pnp_behavior`, the robot spawned as `pnp_bimanual`, grasp and ground-truth
topics for `bottle`, `can` and `box` (they must match `order` and `objects`), the contact topics under
`world/pick_place/model/pnp_bimanual/...`, the robot pose on `/model/pnp_bimanual/pose`, the config
`targets.yaml`, and the verifier's `pose_topic` = `/world/pick_place/pose/info`. The same spawner
chain and 3 s timer. Changed from `pick-place-new`: the robot's own pose topic added to the bridge.

#### `pnp_gazebo/worlds/pick_place.sdf` - what the section A world contains and tests

- The same physics settings, systems, sun and 10 x 10 m ground as `reorient.sdf`.
- `shelf` model (from `model://shelf`) at the origin: the three pedestals, their chamfered barriers
  and the two LiDAR walls (below).
- `bottle` at (0.300, 0.000, 0.045), spawn yaw 2.8274 rad (162 deg): axis 72 deg.
- `can` at (0.172, 0.246, 0.045), spawn yaw 4.2062 (241 deg): azimuth +55 deg, axis 151 deg.
- `box` at (0.172, -0.246, 0.045), spawn yaw 2.4958 (143 deg): azimuth -55 deg, axis 53 deg.
- Objects 55 deg apart so an arm reaching one cannot touch another; each lies off tangential so the
  grasp is exercised at a measured angle rather than at the one angle `face()` used to produce.
- What it tests: a two-handed pick at an arbitrary measured yaw, a carry with the base turning, a
  two-handed yaw alignment and a placement into a chamfered cradle, scored by position and axis.
  `crosscheck.py` N5 checks the spawn yaws against the config. Stale text: the header still calls
  every object tangential, and the object comment still says "TWO objects ... The can is
  deliberately absent", although the can is included.
- Changed from `pick-place-new`: only the header (shelf 0.10 m on an arc, slots at 130/180/230 deg).

#### `pnp_gazebo/models/shelf/model.sdf` - the shelf, its barriers and the walls

A static single-link model. Its long comment derives every dimension;
`test_shelf_barriers_are_properly_chamfered` and `test_barriers_do_not_reach_into_another_slot`
re-check them.

- **Pedestals** `ped1`, `ped2`, `ped3`: boxes 0.18 m radially x 0.32 m tangentially x 0.10 m tall,
  centred on the 0.30 m arc at azimuths 130, 180 and 230 deg (z 0.05), mu 1.0. **Height 0.100 m, was
  0.170** (2026-09-28): the height reorient is verified to stand objects up on, so the combined task
  can use this shelf as it is; every other dimension is relative to the top and unchanged. On an arc,
  not one slab, because a slab carrying three slots would reach x = -0.105 and intersect the robot.
  The pedestals are 0.2536 m apart and 0.32 m long, so they overlap into one arc-shaped mass. Radial
  width 0.18, not 0.16: at 0.16 the barrier's lower outer corner sat exactly on the rim (E11); the
  pedestal spans radius 0.21-0.39 m, 32 mm clear of the base and 60 mm clear of the back wall. Slots
  50 deg apart (0.25 m on the arc) because objects lie tangentially; 20 deg once gave 0.104 m where
  0.220 m was needed (E9).
- **Chamfered anti-roll barriers** `ramp<k>o` (outer) and `ramp<k>i` (inner) per slot: plates
  0.025 x 0.260 x 0.006 m tilted ∓0.6109 rad (35 deg) about the tangential axis, centred 0.072 m
  outside and inside the slot line at z 0.1047, mu 0.30. Why ramps: a cylinder on a flat top rolled
  off onto the robot's base, and the first barrier, a square rail, gave a descending object a flat
  top to land on, so the arm pressed a rigid object on a rigid obstruction until the robot tipped
  (E12, first attempt). An inclined face turns the arm's downward motion into a push into the slot.
  The derived numbers: 35 deg (sliding needs mu < tan 35 = 0.70; the ramps are 0.30); foot at radius 0.056 (an
  11 mm gap each side of a correctly placed 45 mm half-width); crest at radius 0.0765, z 0.1143, a
  mouth 31.5 mm wider than the object each side against 2.7 mm of measured localisation error;
  14.3 mm tall (escaping costs the bottle 63 mJ against 7.6 mJ in a 0.15 m/s roll); lower end buried
  1 mm so there is no step to catch on. **Length 0.260 m, was 0.300** - at 0.300 each barrier reached
  3.6 mm into the neighbouring slot's landing zone, 9.4 mm proud, with its chamfer pushing the wrong
  way; at 0.260 it clears the neighbour by 11.7 mm and still runs 10 mm past each end of the bottle,
  and 0.290 is where intrusion begins (E12, second and third attempts). The comment's "plate
  0.025 x 0.300 x 0.006" line predates that cut. End faces need no chamfer: they lie outside the object's footprint.
- Why the hands never touch the barriers: at the lowest placement the fingertips (with the distal
  segment) reach z 0.108, 6 mm below the crest, so the separation is radial - closed, the fingers'
  outer faces sit at 0.046 m (cylinders, tips curled) or 0.054 m (box) from the slot line, inboard of
  the chamfer surface at 0.060; opened to `release_closure()` the outer face is at 0.061 with the
  chamfer 7 mm below the straight tips; fully open it would be at 0.071 with 0.3 mm to spare, so the
  hands rise before opening fully. Why the weld is released first: a chamfer can only steer a free
  body (E12b).
- **Walls** `backwall` and `sidewall`, the same boxes as in `reorient.sdf`, 0.90 m tall above the
  0.68 m LiDAR. The comment records why: the base only rotates, about 530 deg over a run, and wheel
  slip drifts the odometry heading (29 deg in one run), so the first grasp was clean and later ones
  were off; a flat wall fit gives heading absolutely, and the perpendicular second wall supplies the
  coordinate parallel to the first, because slipping wheels translate the base too (E13, E14).
- `model.config`'s description ("slab top at 0.17 m, 0.45 m wide") is stale.

#### `pnp_gazebo/models/` - `bottle`, `box`, `can`

The same bodies, masses, friction and PosePublisher as the reorient models (documented above); the
three `model.sdf` files differ from reorient's in comments only, and are byte-identical to
`pick-place-new`'s. The comment adds that the world stream is still bridged and `verify_node` takes
whichever source arrives and says which.

#### `HOW_CONFIG_SOLVING_WORKS.txt` and `README.md`

`HOW_CONFIG_SOLVING_WORKS.txt` (byte-identical to `pick-place-new`'s) explains the offline
feasibility method behind the geometry: write the motion as a sequence of required hand poses (a
rigid grip means position and orientation follow the object), sample it finely, solve IK at every
sample, and call the motion feasible only if every sample solves; a failure names the instant, the
joint and the amount. It records the 36-configuration grid (4 reaches x 3 grips x 3 heights, 37
samples, both arms, 2664 solves in about a second), the table that showed only the wrist pitch
failing (124-128 deg against 120), the mount sweep that chose (0.08, 0.12, 0.24), and what the method
cannot tell you (collision, dynamics, perception error). The README's top block is the 28 September
state and the fixes for the box fault; below it is the original section A README, kept for history.

---

### The four 7-DOF sections side by side - worlds and launch files

**Worlds.** All four use 1 ms physics, real-time factor 1.0, the same seven systems and the same sun.

| section | world file (`<world name>`) | what is in it | what it is built to test |
|---|---|---|---|
| B reorient-7dof | `reorient.sdf` (`reorient`) | 10 x 10 m ground; the L of two walls (faces at x = -0.45 and y = -0.45, 0.90 m tall); bottle lying at (0.300, 0), axis 75 deg; box lying at azimuth -55 deg, axis 50 deg | the fully bimanual stand-up in place at a fixed station, axes ±15 deg off tangential |
| A pick-place-7dof | `pick_place.sdf` (`pick_place`) | ground; `shelf` model: three 0.10 m pedestals at 130/180/230 deg with six chamfered ramps, plus the same two walls; bottle (azimuth 0, axis 72), can (+55, 151), box (-55, 53), all lying | two-handed pick at a measured yaw, turn, yaw alignment, placement into a cradle |
| C perceive-7dof | `perceive.sdf` (`perceive`) | reorient's two walls; bottle **standing** at (0.300, 0, 0.120); can lying at azimuth +65 deg, axis 140 deg; box lying at -65 deg, axis 40 deg; no shelf | finding objects and their state with the workspace camera, leaving the standing one, standing the lying ones; 65 deg apart because at 55 the right palm passed a standing neighbour by 15 mm (44 mm at 65) |
| D navigate-7dof | `navigate.sdf` (`navigate`) | 12 x 12 m ground; a 5 m square room of four walls 0.10 m thick centred at ±2.55 (faces at ±2.50), 0.90 m tall; bottle standing at (1.40, 0.90); can lying at (-1.10, 1.25), axis 25 deg; box lying at (0.35, -1.45), axis 110 deg | scanning with the mast camera, driving to each lying object, parking, standing it up, re-scanning; objects 1.5-1.7 m from the scan point, 2.5-3.1 m apart, at least 1.0 m from every wall |

Object models: `bottle` and `box` in C and D are byte-identical to reorient's; C's and D's `can` is
byte-identical to pick-place's.

**Launch files.** All four have the same structure and the same order: Gazebo, `robot_state_publisher`,
the spawn and the bridge start at once; `joint_state_broadcaster`, `left_arm_controller`,
`right_arm_controller` and `gripper_controller` are spawned strictly one after another, each on the
previous spawner's exit, so they never contend for the controller manager's lock and the task can
never start with an arm controller still inactive; 3 s after the last, the verify and task nodes
start. Bridge syntax: `topic@ROS_type[GZ_type` carries Gazebo -> ROS, `]` carries ROS -> Gazebo.

| bridged topic | why it is there | B | A | C | D |
|---|---|---|---|---|---|
| `/clock` | every wait runs on simulation time (STORY §11) | yes | yes | yes | yes |
| `/scan` | the wall / room fit | yes | yes | yes | yes |
| `/camera`, `/camera_info` | the mast camera; only D's perception uses it (looking across the room) | yes | yes | yes | yes |
| `/workspace_cam`, `/workspace_cam_info` | the downward camera C and D perceive with | - | - | yes | yes |
| `/cmd_vel` (ROS -> GZ), `/odom` | turning, recentring, driving | yes | yes | yes | yes |
| `/imu`, `/ft/left`, `/ft/right` | base tilt and wrist force for the checks and the protective stop | yes | yes | yes | yes |
| `world/<world>/model/<robot>/link/<s>_finger_<l,r>_link/sensor/<s>_finger_<l,r>_contact/contact`, remapped to `/contact/<s>_finger_<l,r>` | **Gazebo ignores `<topic>` for contact sensors** and publishes under this generated name (printed at start-up); the first attempt bridged `/contact/<finger>`, which nothing published, so every finger read 0/2 while the stall said +4.3 mm (STORY §2). The bridge names its ROS side after the Gazebo topic, hence the remap. The name embeds the world and model names, so each section has its own four lines (pick-place's suite checks the shape: `test_contact_topics_use_the_name_gazebo_actually_publishes`) | yes | yes | yes | yes |
| `/tf_gz`, remapped to `/tf` | the DiffDrive odometry transform | yes | yes | yes | yes |
| `/model/<robot>/pose` | the robot's ground truth for `LOCALISATION CHECK` and `CENTRING` only | yes | yes | yes | yes |
| `/world/<world>/pose/info` | the verify node's fallback ground truth. **`pose/info`, not `dynamic_pose/info`**: `dynamic_pose` carries only entities Gazebo considers moving, so a resting object - the state being measured - never appeared, and every section reported NO POSE RECEIVED | yes | yes | yes | yes |
| `/grasp/<obj>/attach`, `/detach` (ROS -> GZ), `/state` | the DetachableJoint on the left palm | bottle, box | bottle, can, box | bottle, can, box | bottle, can, box |
| `/model/<obj>/pose` | primary ground truth, one topic per object | bottle, box | bottle, can, box | bottle, can, box | bottle, can, box |

Other differences: C and D also start `perception_node` in the first group, with the simulation
rather than after the controllers, so it is already publishing when the task begins its survey or
scan; C and D read `config/task.yaml` where A reads `targets.yaml` and B `objects.yaml`; every file
passes `pose_topic` = `/world/<world>/pose/info` to its verify node.

---

### What broke, and why the project moved on

The 7-DOF robot was built after the offline evidence (DESIGN_7DOF §1, STORY §8): six DOF sampled the
elbow circle at two points and failed at both; seven gave a continuous feasible path. Its Gazebo runs
then broke in ways the offline suites had passed.

- **24 September, first run** (bottle upright, 1.4 deg, 4 mm drift, but a messy run). The handover was
  still running: `FLIP_HANDOVER = 90` had been wired into `full_cycle()`, which only the tests call,
  while the node's own `cycle()` still opened the right hand at the handover - 43 offline checks and
  12 harness checks passed because the guards were on the artefact that was changed, not the one that
  runs. The right wrist spun 87.7 deg because each leg was planned from scratch and took the other
  wrist branch at the boundary (179.8 deg); seeding each leg fixed the branch but cost -15.7 mm of
  self-collision, so the whole cycle is now planned in one call. Only the left hand released (found by
  the harness). The grip was off centre (DESIGN_7DOF, "First Gazebo run").
- **27 September, round 1.** The offset was the walls: `wall_ref` used the wall centres (0.46), not
  the faces (0.45), so every grasp was aimed 10 mm off, and the harness hid it because its fake LiDAR
  scanned walls placed at the same constant. The fingers closed while the hands were still arriving
  (`settle_arms()`), suction made the designed squeeze visible (`CARRY_EASE`), and the set-down was
  still one-handed on screen. The sequence moved into one function, `cycle_legs()`, used by robot and
  tests alike (STORY §10).
- **27 September, round 2.** The run confirmed the offset fix (`LOCALISATION CHECK` 0.0 mm, `GRIP
  CHECK` 2/2, `CENTRING` -2.8 mm) and a two-handed cycle, then struck the box and knocked the standing
  bottle over on the way out. Underneath: joint steps measured modulo 360 deg (`right_j2b off 4.865`
  rad); every wait on the wall clock while the controllers ran on simulation time, on a laptop
  simulating below real time - almost certainly the long-undiagnosed E26; the parked pose unreachable
  to the solver; no objects in the planner. The retreat was redesigned to be safe whatever is around
  (STORY §11).
- **28 September.** `pick-place-7dof` turned out to be a copy of the reorient code from before these
  fixes, which is why its fingers closed at the top of the box. The two sections became one robot in
  code: six files shared byte for byte under a manifest each suite enforces. The shelf came down to
  0.10 m, and testing reorient on 0.10 m tables found two faults the floor had hidden - a bottle
  modelled as a capsule 45 mm too tall at each end, and a fingertip sweeping across the object's top
  as the wrist turned for home (exact solids; the `withdraw` leg) (STORY §12).

Why the project moved on from the fixed-base sections: they are told where objects are. At the gate
bounds the code enforces, the config-driven sections' grasp error budget is 4.2 mm RSS - 140 % of the
±3 mm pad window - against 2.7 mm (90 %) when the object is measured by the workspace camera in the
robot's own frame, "the strongest argument for combining them" (`MASS_BUDGET_7DOF.md` §18f). And a
fixed base can turn to face an object but can never change the angle between the object's axis and
the line to it, so only a base that drives can always stand square to the object's side (STORY §14).
Sections C and D, planned from the start as the next steps (top-level `README.md`), were built on
the shared files - a perceived object is stood up by reorient's own `stand_up()`, moved into
`flip_task.py` as a pure refactor with byte-identical harness output (STORY §13).

What was still open when this part was written: none of the 28 September changes has run in Gazebo;
the tightest clearance in the design is about 2 mm of hand against its own forearm (+2.0 mm when
the axis was built, +1.8 mm in the 27 September round-2 plan; DESIGN_7DOF); the left wrist brushes
its own forearm by about 10-12 mm while unrolling towards parked (visual only, since the model has
no `self_collide`); no software reach limit refuses a loaded pose
past about 0.45 m (full extension with the box keeps 3 mm of tipping margin); the payload is 1 % over
the Kobuki rating while the box is held, and pick-place turns in place holding it; the shoulder still
needs a counterbalance spring to close its torque (`MASS_BUDGET_7DOF.md` §18c, §18b, §18e, §18g).

---

## Part 8 — Generation 3 — how the project is verified: the offline suites and the headless harnesses

This part covers the test code of the four 7-DOF sections (`reorient-7dof`, `pick-place-7dof`,
`perceive-7dof`, `navigate-7dof`): what each suite and each harness proves, how it does it, and
which past fault each check exists to stop. Every count and time below was measured for this
guide by running every file on a copy of the tree (macOS, Python 3.14, no NumPy or OpenCV). All
of it passed: reorient 56 checks and a 31 + 33 harness, pick-place 77 and 44, perceive 26 and 38,
navigate 42 and 166, crosscheck 43/43. These match the section READMEs.

### Three layers of verification, and why there are three

The project's own summary of its history is that "almost every failure in this project was a
margin that was never checked, or a check that could not fail" (STORY, introduction). The
verification is built in three layers because each earlier layer turned out to be blind to a
class of fault the next one catches.

| layer | what runs | what it proves | what it cannot see |
|---|---|---|---|
| 1. offline suite (`test/test_*.py`) | plain Python: the section's own geometry, planning and vision modules, and the node source, URDF, world SDF, YAML, launch file and controller YAML read as text | what the code **computes**: every waypoint reachable, the plan the node makes clear of every body along the path the controller really takes, constants read from the files that build the robot, the wiring (attributes, argument lists, sim-time waits, topics) | anything that only happens when the node runs: a string passed as a number, a key read but never set, a wrong sequence of calls |
| 2. headless harness (`test/harness.py`) | the **real** `TaskNode`, with `rclpy` and every message package replaced by stubs, against a fake robot, a fake LiDAR and (perceive, navigate) fake cameras, on a simulated clock | what the code **does**: the whole run, first command to last, with the node's own runtime checks held to their own standard | contact physics, controller lag, lighting, wheel slip |
| 3. Gazebo | the launch file: the robot, the world, `task_node`, `perception_node`, `verify_node` | the rest: the node's runtime checks against Gazebo's ground truth, and `verify_node`'s score of where each object ended up | nothing is simulated away, but a failure is slow to reproduce (a build-transfer-run cycle on the test laptop) |

**Layer 1, the offline suites.** One per section: `test_flip.py` (reorient), `test_task.py`
(pick-place), `test_perceive.py` (perceive), `test_navigate.py` (navigate). No ROS, no Gazebo, no
third-party package except NumPy and OpenCV for the rendered-image checks. Each test is a plain
function that raises `AssertionError` with the measured number in its message; each file has its
own runner (below). Three kinds of check appear in every suite:
- **geometry on the real planner.** A `_planned()` helper reproduces the plan exactly as the node
  makes it (parked to parked, the world as obstacles, fingers as commanded) and the tests measure
  it with `collision.py`'s body model: arm against arm, floor, base, mast and itself at every
  waypoint, and against every object and fixture along the joint-space line between waypoints.
  The body model exists because the first pick-place suite modelled each gripper as a POINT: it
  passed every check while the fingers were driven 25-35 mm into the floor on every grasp
  (`test_task.py` docstring, E2).
- **wiring checks that read the source.** Every `self.x` read is assigned, every `ch.f(...)` call
  matches the real signature, every wait is on simulation time, every runtime check is called,
  and the config, the node, the world, the URDF and the launch file agree. These exist because
  "the tests were testing the tests": the suite defined its own object dict, so every geometry
  test kept passing while the node could not start a cycle (E22, `test_task.py`). The lesson recorded is "Derive
  constants, never restate them" (STORY §4).
- **perception on what the camera really sees** (perceive, navigate): the true silhouette of each
  solid projected through the camera model and, with OpenCV, a ray-cast image. The old suite fed
  the measurement the same flat rectangle the measurement assumed, so "it tested itself" (STORY
  §13: "Generate test inputs from the world, not from the code's own picture of the world").

**Layer 2, the headless harnesses.** Each section has `test/harness.py`. Its docstring gives the
reason: four bugs reached the test laptop that could only surface by running the node - a label
string passed where a float was expected (E23, the settle call's `dt`), a missing `sign_left`,
three attributes read but never assigned (`place_drop` among them), and a yaw alignment that
commanded a 148 degree rotation. The offline suite passed through every one, "because it tested
geometry against its own fixtures and never imported task_node". Each cost a build-transfer-run
cycle on a second machine (SESSION/SESSION2_HANDOVER.txt). The harness caught all four in seconds
(STORY §3). In the story's words: "Offline geometry tests check what the code *computes*; the
harness checks what it *does*." Since then it has caught faults no offline check could: the
`round: false` string read as true (reorient DESIGN.txt), a release that opened only the left
hand (`grasp "detached" not confirmed`, DESIGN_7DOF.md), a bare `GRIP_DZ` that raised `NameError`
(SESSION2_HANDOVER), and in navigate three faults no single section had shown (STORY §14). The
pick-place, perceive and navigate suites run it as their `test_the_headless_harness_passes`, so
it cannot be skipped there; the reorient suite does not, so reorient's harness is run by hand.

Every harness has the same skeleton:
- `install_stubs()` puts fake `rclpy`, `rclpy.node`, `rclpy.executors` and message modules into
  `sys.modules` **before** the task node is imported, so the real `task_node.py` imports cleanly.
- **A simulated clock.** `time.sleep` is replaced by `_fake_sleep`, which advances `SIM_T`, and
  `FakeNode.get_clock().now()` reads `SIM_T`. The node waits on simulation time (see
  `test_every_wait_is_on_simulation_time`), so every wait ends at once in wall time and the whole
  run takes seconds.
- `FakeNode` stands in for `rclpy.node.Node`: parameters come from the section's YAML
  (`load_params`), every publisher routes to `FakeNode.SINK` (the fake robot's `on_publish`),
  subscriptions are recorded so the fake can call them, and the logger keeps every line.
- **The real node.** `task_node.TaskNode()` is constructed with `autostart` false and then driven
  the way its `run()` drives it: `cycle()` per object and `return_home()` (reorient,
  pick-place), plus the survey `before_cycles()` (perceive), or `travel_pose()`,
  `before_cycles()`, `cycles()` and `return_home()` (navigate).
- **Spies** wrap a few functions without changing what they do: the arm move (checks 7-DOF
  reachability of every commanded waypoint and samples the two-hand span after every move),
  `choreography.yaw_waypoints` (records the commanded rotation), the grasp plugin (echoes
  `attached` / `detached` after every `/attach` or `/detach`), and the camera (perceive and
  navigate publish frames while the node senses).
- `evaluate()` prints one `[ok ]` / `[FAIL]` line per check and `main()` exits 1 on any failure.
  Besides its own measurements it holds the node to the node's own standard: no `ERROR` line, no
  runtime check marked `***`, no `WARN` line.

**Layer 3, Gazebo with ground truth.** The node's runtime checks compare what it believes with
what Gazebo reports. Every object model carries a `PosePublisher`, bridged as
`/model/<name>/pose` (E25: ground truth had been blind because nothing published it), and so does
the robot, used for checks only (STORY §10). With them the node prints `LOCALISATION CHECK` (wall
or room fit against the true base pose), `CENTRING` (the grasp against the true object),
`GRIP CHECK`, `LIFT CHECK`, `FLIP PROGRESS`, the stand checks at release and after settling,
`PERCEPTION CHECK` (measured pose against the truth) and, in navigate, `PARK CHECK`; a failure is
marked `***`. `verify_node` then scores the end state from Gazebo's poses: upright, on its surface,
not flung (reorient, perceive, navigate share one `verify_node.py`; pick-place has its own with
directional shelf tolerances, E24). The harness runs the same runtime checks against the fake's
truth, because the fake publishes both pose topics - which is why a harness run can fail on a
`***`. What only Gazebo (or the operator watching it) has caught is recorded too: the startup
windmill, which "only exists at spawn" (STORY §3, now guarded structurally by
`test_the_arms_load_already_parked`), the contact-sensor topic names Gazebo invents (STORY §2,
checked structurally by `test_contact_topics_use_the_name_gazebo_actually_publishes`), the curled
tips carrying the bottle on their own (STORY §5), the box engraved by the curl (STORY §8), and the
fingers closing at the top of the box (STORY §12).

### The shared-files manifest, `SHARED_FILES.sha256`

The four sections are one robot, and since 28 September (STORY §12) one robot in code as well:
the files that make it so are shared **byte for byte**. The reason is recorded: pick-place had
been "a copy of the reorient code from before any of this month's fixes, plus its own task node,
and both had drifted" - wall-clock waits, no settle before closing, no flat/round gate. "Two
copies of working code are one working copy and one that is quietly going stale."

Each section root holds `SHARED_FILES.sha256`. The four copies are identical (md5
`bf42f5b6...` for all four). After a comment header, each line is `<sha256>  <file>  <group>`:

| group | files | sections in it | source of truth |
|---|---|---|---|
| `all` | `ik.py`, `collision.py`, `arm_commander.py`, `wall_ref.py`, `motion.py`, `node_base.py` | all four | `reorient-7dof/src/reorient_behavior/reorient_behavior` |
| `flip` | `choreography.py`, `flip_task.py`, `verify_node.py` | reorient, perceive, navigate | the same |
| `sense` | `vision.py`, `detect.py`, `looking.py`, `perception_node.py`, `sense_task.py` | perceive, navigate | `perceive-7dof/src/perceive_behavior/perceive_behavior` |

Pick-place is in `all` only: it has its own `choreography.py` and `verify_node.py` (different
bytes) and no `flip_task.py`. Files outside the manifest (`task_node.py` everywhere,
`room_ref.py` and `navigation.py` in navigate) belong to one section.

**The procedure** (the manifest header): edit a shared file in its source-of-truth section, copy
it to every section in its group, then regenerate the line with `shasum -a 256 <file>`
(`sha256sum` on Linux) with the group appended, in every section's manifest. The project root now
also holds `update_shared_manifest.py`, which does the regeneration: it hashes the source-of-truth
copies, refuses to write while any section's copy differs ("copy it first"), and writes the same
manifest text into every section named (all four by default). Part 9 of this guide covers it.

**How it is enforced.** Every suite has `test_shared_files_match_the_manifest`. It finds the
section root four directories above the test file, reads the manifest, skips comments and blank
lines, and for every line whose group the section belongs to hashes its own copy and requires
the digest to match: reorient checks `all` and `flip`, pick-place `all`, perceive and navigate
`all`, `flip` and `sense`. It then requires every expected file name to be listed, so deleting a
line from the manifest cannot silence the check. Pick-place's `crosscheck.py` repeats the `all`
check as its `SHARED` entry.

What it does not do: no suite reads another section's manifest or another section's files. Each
suite proves only that its copies match its own manifest, so the guarantee holds because the
manifests are identical - which the header states and `update_shared_manifest.py` produces, but
no test checks. After changing a shared file, confirm the four manifests still agree (see "How to
run everything").

When the shared set grew, the refactor was checked by output, not by argument: moving the
stand-up into `flip_task.py` left reorient's harness output "byte-identical before and after"
(STORY §13); moving seeing into `sense_task.py` left perceive's harness output byte-identical
(perceive README); navigate's two `node_base` hooks left "the other sections' headless runs
byte-identical before and after" (navigate README).

### reorient-7dof: `src/reorient_behavior/test/`

#### `test_flip.py` - the section B offline suite

Offline validation of the stand-up: the cycle `choreography.cycle_legs()` defines, the plan the
node makes from it, the gripper as the URDF builds it, the config, and the node's wiring. 56
checks, about 13 s here. It does **not** run the harness. Its docstring names three faults it
catches that an earlier version missed: a hand left underneath the object at set-down (15-30 mm
above the floor, "perfectly reachable, so a reachability test saw nothing wrong"), the arms
swapping targets mid-flip (a 170 mm jump, E19), and the welded hand trapped below.

The runner (`if __name__ == '__main__'`) calls every global `test_*` in name order, prints `PASS`
or `FAIL name: message`, then prints the worst clearance of each object's planned cycle and the
flip station, and exits 1 if anything failed.

Key constants (module level; `test_config_matches_this_file` holds them to `config/objects.yaml`):
- `REACH = 0.30`, `FLIP_Z = 0.24`, `OPEN_POS = 0.065` m; `MIN_CLEARANCE = 0.004` m; `GRIP_DZ = 0.025` m.
- `PICK_PSI = {'bottle': 75.0, 'box': 105.0}` deg, the object axis in the base frame after facing
  it; `CANON_PSI = 90.0`, the axis the flip always runs at.
- `OBJECTS`: bottle 0.240 m long, `upright_cz` 0.120, azimuth 0, `axis_yaw` 75, round, 0.45 kg; box
  0.220 m, `upright_cz` 0.110, azimuth -55, `axis_yaw` 50, flat, 0.50 kg; both `cz` 0.045,
  `half_width` 0.045, `close` 0.048.
- `PAD_REACH = _pad_reach()`, how far the pad face stands proud of the finger joint, read from the
  URDF at import.
- `RAISED = 0.10` m, the table height for the surface tests (the harness uses the same).

Helpers:
- **`_pad_reach()`** - half the finger pad's thickness, read from every `<box size="0.080 T L"/>`
  in `arm.xacro` (all must agree), plus `RIDGE_H` if a ridge property exists. Why: this was the
  constant 0.012 (a 6 mm plate plus a 6 mm ridge); when the ridge was removed the URDF went to
  0.006 and this stayed, so "a gripper that closed 3 mm SHORT OF THE OBJECT passed all 32 checks
  and mimed an entire cycle in Gazebo over a bottle that never left the floor" (STORY §3).
- **`_s(o)`, `_psi(name)`, `_name(o)`** - the grip half-separation (`ch.grip_half_separation`,
  0.085 m bottle, 0.075 m box), the pick yaw in radians, and which object a dict is (by length).
- **`_legs(o)`** - the cycle as the robot runs it: `ch.cycle_legs()` at the station, the one list
  the node plans and executes (`unpark`, `approach`, `lift`, `yaw`, `flip1`-`flip3`, `lower`,
  `settle`, `release`, `clear`, `retreat`, `withdraw`, `park`). It used to be assembled here from
  the phase functions and drifted: it kept the handover phases "for a whole session after the
  robot stopped running them", so every clearance was measured on a cycle that was not sent.
- **`_cycle(o, name=None)`** - the legs flattened into one list of (left, right) hand poses;
  `name` is unused. **`_at(o)`** - leg name to the waypoint indices it occupies.
- **`_scene(name)`** - the world as `TaskNode._object_capsules` builds it while `name` is handled:
  the robot facing it, the object lying and then standing where it lay, earlier objects standing,
  later ones lying. Returns (lying, standing, others) as `collision` solids in the base frame.
  Nested **`caps(n, standing)`** builds one object's solids.
- **`_planned(o)`** - the whole-cycle plan exactly as `TaskNode.plan_cycle()` makes it:
  `ch.plan_inputs()` then `col.solve_path()` seeded and pinned at the parked pose at both ends,
  the world as obstacles, per-waypoint finger closure. Cached in `_PLANS` (it is the slow part).
  **`_plan(o)`** returns only the two joint paths.
- **`_reachable7(p, R, side)`** - seven-DOF reachability: some elbow swivel (0-355 deg in 5 deg
  steps) and either shoulder solution solves the pose.
- **`_binding_half_width(o)`** - the widest part of the object the finger plate reaches: the full
  half-width for a flat side; for a cylinder `sqrt(hw^2 - lo^2)` with `lo` the plate's lowest
  point relative to the axis, clamped. The same helper as section A (E21); invariant under the
  flip because offset and approach rotate together.
- **`_rel(pair)`** - the right hand's position and rotation in the left hand's frame.
- **`_node_src()`** - `task_node.py`, `flip_task.py` and `node_base.py` concatenated: "A check
  that read task_node.py alone would go blind the moment code moved into a shared file."
  `NODE_API` lists the `rclpy` methods the attribute audit ignores.
- **`_urdf_dir()`, `_finger_efforts()`, `_pad_half_length()`, `_pad_mu()`, `_object_mu()`,
  `_commanded_curl()`** - read, respectively: the URDF folder; each arm's `finger_effort` where
  `robot.urdf.xacro` instantiates it; half the pad length along the object axis; the pad `mu1`;
  the single `<mu>` shared by every object model (asserted single); `CURL_CLOSED` from
  `arm_commander.py` (0.637 rad). None restates a number.
- **`_raised(o, h=RAISED)`** - one object's cycle, plan and scene with the object on a table `h`
  high (a 0.20 x 0.34 m box obstacle), config changes only.

Tests, in file order:
- **`test_palm_clears_the_object_in_both_orientations`** - the palm plate sits 0.027 m
  (`LG - 0.032 - 0.011`) behind the grasp point; lying, its underside must clear the object's top
  by 4 mm, and standing, the palm must sit 4 mm outside the radius. Guards E6: gripping on the
  axis put the palm 18 mm inside a 90 mm object until the base lifted; the offset is in the
  object's frame, so it rotates with the object.
- **`test_fingers_do_not_gouge_into_the_object`** - penetration of the pad face into the binding
  width (`_binding_half_width - (close - PAD_REACH)`) between 1 and 4 mm. E21.
- **`test_grip_holds_the_object_after_the_suction_is_released`** - during the settle both hands
  hold by friction alone: `min(pad mu, object mu) x 2 x (left + right finger effort)` must exceed
  twice the weight, all read from the URDF and models; else the object drops the last
  `place_drop`.
- **`test_the_two_handed_phase_takes_the_object_all_the_way_up`** - `ch.FLIP_ANGLE` is exactly 90
  deg, `FLIP_HANDOVER` and `FULLY_BIMANUAL` no longer exist in choreography, the last flip segment
  ends at vertical, and the two hands end on one vertical line (the coaxial pose the seventh axis
  was added for). At six DOF the flip stopped at 70 deg: -11.4 mm arm-arm and -19.6 mm self
  (STORY §5, §9). "Two copies of the sequence is how a removed handover kept running in Gazebo
  for a session."
- **`test_both_hands_stay_on_the_object_from_grasp_to_floor`** - the bimanual invariant: over
  every waypoint of `ch.CARRY_LEGS` (`lift`, `yaw`, `flip1`-`3`, `lower`, `settle`) the right
  hand's pose relative to the left is constant to 1e-9, the grasp span is `2s`, and the settle
  ends with the hands at `upright_cz +/- s`. Guards the old 70 deg handover and the set-down that
  sent the right hand to parked while the left lowered alone (STORY §10). The harness checks the
  same on the running node.
- **`test_the_hands_leave_the_standing_object_the_way_they_can`** - after letting go nothing
  moves sideways near the floor: in `release` neither hand moves in x or y, the upper rises over
  50 mm, the lower climbs to `CLUTTER_Z` (0.14 m) with at least `HAND_GAP` (30 mm) between the
  two hands' bodies; in `clear` only the lower hand moves, above `CLUTTER_Z`, straight back along
  its own approach axis, until its tips are exactly `TIP_CLEAR` (60 mm) off the object. Guards
  the 27 September run, where the lower hand backed sideways at floor height into the box
  (STORY §11).
- **`test_the_node_assigns_every_attribute_it_reads`** - regex audit of `_node_src()`: every
  `self.x` read must be assigned (`self.x =` or `self.x[`), a class constant, a method or `rclpy`
  API. Guards the third instance of E22/E23: `self.place_drop` and `ch.FLIP_HANDOVER` were read
  and never assigned because the patch that added them matched nothing and `str.replace` said
  nothing - the section would have died at the first placement.
- **`test_the_runtime_checks_are_actually_wired_in`** - `check_grip`, `check_lifted`,
  `check_yaw`, `check_upright`, `check_stands`, `check_both_hands_holding`,
  `check_grasp_centring`, `check_localisation` and `settle_arms` are each defined and called at
  least once, and the stand check is taken both "at release" and "after settling" (a tippy object
  can pass and topple a second later). "A check that is defined but never called reads as
  reassurance."
- **`test_every_choreography_call_has_the_right_arity`** - parses the node source with `ast` and
  checks every `ch.f(...)` call's argument count against `inspect.signature`; `cycle_legs` and
  `grip_half_separation` must be among the calls or the test "has gone vacuous". E23 (the settle
  label passed as `dt`).
- **`test_pick_yaws_bracket_the_canonical_axis`** - the two pick yaws lie on opposite sides of 90
  deg, each 5-20 deg off, so both branches of `left_sign()` run and both stay inside the measured
  +/-20 deg grasp envelope.
- **`test_the_flip_only_ever_runs_at_the_canonical_axis`** - the `yaw` leg precedes `flip1`,
  every flip segment equals `ch.flip_waypoints()` at `CANONICAL_AXIS`, and the yaw leg ends on
  it. The flip envelope is one-sided (axes 65-90 deg work, above 90 the welded wrist is 0.340 m
  out against 0.320), so it must never be handed an arbitrary yaw (ERROR_CATALOGUE, section B
  rebuilt).
- **`test_yaw_alignment_reaches_the_canonical_axis`** - `yaw_waypoints()` from each pick yaw ends
  at 90 deg (mod 180) within 1e-6 rad.
- **`test_flip_direction_matches_the_hand_that_must_end_on_top`** - `FLIP_DIR == -left_sign()` at
  the canonical axis and `left_ends_on_top()` holds. `FLIP_DIR` is hard-coded -1, right only
  while sin(psi) >= 0: a dormant trap, "so it is asserted rather than commented".
- **`test_every_waypoint_is_reachable`** - `_reachable7` for both hands at every waypoint.
- **`test_the_flip_needs_the_wrist_pitch_it_was_given`** - the worst wrist angle over the flip
  must be under `ik.W_PITCH_LIM` (140 deg) and over 1 rad ("the flip barely uses the wrist -
  suspicious"), so shrinking the limit fails a test. Note: it reads index 4 of `ik.solve()`,
  which in the seven-joint vector `[j1, j2, j2b, j3, j4, j5, j6]` is the wrist ROLL `j4` (96.1 deg
  worst), not the pitch `j5` (133.1 deg); both pass the bounds.
- **`test_the_welded_hand_ends_up_on_top`** - invariant 3: only the left palm holds the weld, so
  `left_ends_on_top()` must hold for both objects.
- **`test_the_arms_never_swap_targets`** - invariant 2: through the flip the left hand's height
  never falls and the right's never rises (6 mm allowed for the grip offset's real dip), the left
  ends 20 mm above the right and rises by at least 0.4 s. The fault was an instantaneous 170 mm
  exchange (E19), so the allowance still catches it "by a factor of thirty".
- **`test_no_hand_is_ever_under_the_object_when_it_is_set_down`** - invariant 1, on the planned
  arms at the last settle waypoint: the upper hand above the object's centre, the lower below it,
  the lower arm's fine capsules more than 10 mm off the floor, and every palm capsule outside the
  object's footprint. The first version lowered with the lower hand under the object.
- **`test_collision_model_agrees_with_the_ik`** - 200 random joint vectors (seed 99), both sides:
  `collision.link_frames()` palm plus `LG` along the approach equals `ik.fk()` to 1e-9. The joint
  count comes from `ik.N_ARM_JOINTS`, "DERIVED, not 6 or 7 written out", so it followed the
  seventh axis automatically.
- **`test_no_body_collides_anywhere_in_the_cycle`** - `col.check_pose()` worst clearance above
  `MIN_CLEARANCE` (4 mm) at every waypoint of the plan: arm-arm, floor, base, mast.
- **`test_fingertips_stay_above_the_floor`** - `cz + GRIP_DZ - (FINGERTIP_X - LG)` above 15 mm.
  E2 (fingers driven 25-35 mm into the floor).
- **`test_path_is_continuous`** - no Cartesian step between waypoints of 80 mm or more (a
  velocity step, i.e. a jerk). E7.
- **`test_arms_start_on_their_own_sides`** - at the first waypoint the left hand has y > 0 and
  the right y < 0.
- **`test_fingers_actually_reach_the_object`** - the pad face (`close - PAD_REACH`) is inside the
  surface, squeezes at most 6 mm, and when open clears it by 5 mm. E3 (fingers stopping 8 mm
  short) and the gripper that closed 3 mm short.
- **`test_upright_height_is_half_the_length`** - `upright_cz == length / 2`.
- **`test_config_matches_this_file`** - `reach`, `flip_z` and `open_pos` in `objects.yaml` equal
  the module constants, `flip_handover_deg` is absent, and each object's `cz`, `upright_cz`,
  `length`, `close`, `axis_yaw` and `half_width` equal `OBJECTS`. `open_pos` was added after a
  config value of 0.070 over-travelled the 0.065 finger limit and every test still passed.
- **`test_the_arms_load_already_parked`** - every arm joint's `init=` in `ros2_control.xacro`
  equals the travel pose (names from `ik.ARM_JOINT_SUFFIX`, because `j2b` sits at index 2 and a
  positional list would report "a phantom 94 deg error"), and the position gain is 1.9. Guards
  the 2026-09-20 windmill: all joints loaded at 0.0 (hands 0.524 m out), the first command was a
  126 deg step, the protective stop froze the arms out and the turning base swept the objects
  away (STORY §3). The gain "has been changed three times": 6.0 makes the arm ring.
- **`test_the_grasp_frame_is_resolved_after_the_turn`** - in `task_node.py`, `face()` comes
  before `psi_pick = self.base_frame_yaw`, before `self.aim(` and before `self.stand_up(`, and the
  grasp centre is not hard-coded to `(self.reach, 0.0)`. The box bug: computed before the turn,
  `psi_pick` was right for the bottle (azimuth 0) and 53.33 deg wrong for the box, each hand 67 mm
  off (STORY §3).
- **`test_the_arms_keep_clear_of_every_object_along_the_real_path`** - samples the joint-space
  line between waypoints at 0, 0.25, 0.5 and 0.75: every other object at least 10 mm from every
  link; the object just stood up at least 10 mm from the arm links (`shoulder`, `upper_arm`,
  `forearm`) during `LEAVE_LEGS` and from every link during `HOME_LEGS`. Guards 27 September:
  the box struck on the way out, the standing bottle swept over by a blind jump home.
- **`test_no_planned_joint_move_spins_the_long_way`** - `col._joint_step([-3.02], [2.58])` must
  read over 5 rad (not wrapped), the plan starts and ends exactly at the parked vector, and no
  step exceeds `JOINT_MAX_STEP` (45 deg). Guards `right_j2b off 4.865`: a "39 deg" step travelled
  as 321 deg (STORY §11).
- **`test_the_solver_can_reach_the_parked_pose`** - with both shoulder solutions and 1 deg swivel
  steps some solution lies within 1 deg of the parked vector; with the first shoulder only the
  nearest must be over 45 deg away, or the note explaining the second solution is out of date.
  The parked pose has `j2 = -114` deg, which `asin()` never offers (STORY §11).
- **`test_every_wait_is_on_simulation_time`** - `send_pair`, `settle_arms`, `grippers`,
  `set_grasp`, `check_stands` and `check_grip` contain no `time.time()` and use `self._now()` or
  `self._sleep(`, and `_now()` reads `get_clock().now()`. Guards the flip segments that all gave
  up at trajectory + 5 s on a laptop simulating below real time, almost certainly E26.
- **`test_the_planner_is_given_the_world`** - `plan_cycle()` contains `ch.plan_inputs(`,
  `obstacles=obs`, `pin_start=True`, the parked `pin_end`, `wide=wide` and `n != name` (every
  other object is an obstacle): "a planner that does not know the box is there backs into it".
- **`test_slip_is_measured_in_a_frame_that_rotates_with_the_object`** - a held object's centre,
  expressed in the left hand's frame, stays put to 1e-6 at 5-90 deg of flip, and a genuine 12 mm
  shift still reads as 12 mm ("or the metric is inert"); nested **`rel_at(theta)`** gives the
  centre in the left hand's frame at flip angle `theta`. Guards the slip monitor that measured
  against the hands' midpoint and saw `2 grip_dz sin(theta/2)` - 15.0 mm at 34.9 deg - aborting
  every flip (STORY §3).
- **`test_the_support_hand_is_too_weak_to_fight_the_holding_hand`** - the right (support) finger
  effort is below the left's; the force it can transmit, `2 x effort x mu`, is under half the
  19.5 N fight once measured, and at least twice half the object's weight. Both bounds of the
  asymmetric-grip fix to the closed-chain fight (STORY §3).
- **`test_the_reported_constants_match_the_hardware`** - `FINGER_EFFORT_LEFT_N`,
  `FINGER_EFFORT_RIGHT_N`, `PAD_HALF_LEN`, `PAD_MU` and `OBJECT_MU` in the node source equal the
  URDF and models, and the effective mu is their minimum, "because that is how Gazebo combines
  them". Nested **`const(name)`** reads one module constant. The printed evidence became
  "confident fiction" twice before this.
- **`test_the_distal_phalanx_wraps_below_the_object_equator`** - the tip joint and link exist; the
  distal length and joint limit are read from `arm.xacro`; `CURL_CLOSED` is within the limit; at
  60, 80 or 100 % of the commanded curl the tip reaches inside the surface while clearing the
  floor by 4 mm; there it is at least 0.5 mm and at most 4 mm inside the surface, and more than
  25 mm below the equator. The upper bound is the one that was missing when the tips sat 5.9 mm
  inside and carried the bottle alone (STORY §5); the depth bound stops a short stub passing, as
  an 8 mm one once did.
- **`test_the_pad_does_not_overhang_the_end_of_the_object`** - at least 10 mm of object beyond
  the pad at each end. The 60 mm pad left 5 mm, and 0.19 rad of wrist error moves the hand about
  21 mm, so it overhung every cycle.
- **`test_the_distal_curl_is_actually_commanded`** - every `grip_pub.publish(` carries
  `_curl_for`, `CURL_CLOSED` is over 0.3 rad, `_curl_for` does not short-circuit to 0.0, and
  `controllers.yaml` lists four `_tip_joint`s. Dead code shipped twice before (`regrasp()`,
  `weld_rescue_now()`).
- **`test_the_flip_is_impossible_at_4_and_5_dof_and_solvable_at_6`** - the proof STORY §1 quotes,
  which `PROJECT_STATUS.md` had cited for weeks without it existing: the real flip ends at 0-90
  deg in 10 deg steps, both objects, both hands (40 poses), solved with `ik.solve()`; all must
  solve, none with the two "missing" axes within 2 deg of zero, fewer than 20 % with the first,
  and both must travel over 45 deg. Note: it indexes `q[3]` and `q[5]`, which were wrist roll and
  tool roll in the six-joint vector; in the seven-joint vector they are `j3` (elbow) and `j5`
  (wrist pitch). It passes (0/40 and 0/40); indexed at `q[4]` and `q[6]` the same sweep gives
  STORY's figures exactly (4/40 at five DOF, 0/40 at four, worst 96.1 and 159.9 deg) and would
  also pass.
- **`test_nothing_on_the_pad_stands_proud_of_its_face`** - every suction cup's face (offset plus
  half its length, read from `arm.xacro`) is flush with or behind the pad face. The fault pattern
  "that has cost the most": ridges proud, tips over-reaching, a cup 1 mm proud.
- **`test_the_fingertips_clear_the_floor_with_the_hand_OPEN`** - the finger is longest when open,
  which is when it descends: floor gap over 5 mm both open (curl 0) and closed, and
  `collision.DISTAL_L` must equal the URDF's distal segment (0.022 m now). The open finger once
  reached the floor exactly while the suite reported 13.8 mm, because `collision.py` modelled
  the plate alone (E2 by a new route).
- **`test_the_gripper_parts_do_not_interfere_or_exceed_their_limits`** - `close` above the finger
  lower limit, `open_pos` within `finger_travel`, the curl within the tip limit, the cup on the
  pad and short of the hinge, and two curled tips more than 10 mm apart with nothing between
  them. Nested **`num(pat, src)`** reads one number. Written after five faults of one kind:
  something added to the finger whose consequence was not re-derived.
- **`test_the_curl_is_disabled_for_flat_sided_objects`** - the node gates the curl
  (`curl_this_object`), the `round` flag is parsed through `_as_bool(` at its call site, each
  object declares `round:` in the config and it matches `OBJECTS`, and the arithmetic still shows
  why: at full curl a round bite is at most 4 mm while a flat face would be bitten over 10 mm.
  Guards the box engraved 16.1 mm deep (STORY §8) and the `bool('false')` trap that the harness
  caught; an earlier form checked only that `_as_bool` existed.
- **`test_the_arm_never_intersects_itself_anywhere_in_the_cycle`** - `col.self_clearance()` on
  the plan: over 1.5 mm through `unpark`, `approach` and the carry legs; after release no worse
  than -15 mm, the bound on the known left-wrist unroll brush (~9-12 mm, visual only, the model
  has no `self_collide`). At six DOF the holding hand pressed -19.6 mm into its forearm.
- **`test_the_seventh_axis_is_necessary_and_so_is_the_thinner_forearm`** - attribution. On the
  approach and carry legs of the bottle, it replaces `col._arm_options` with nested
  **`pinned(p, R, side, other, fp, fz, obstacles=(), both_shoulders=False)`** (swivel fixed at 0,
  i.e. six DOF) and requires the plan to fail or self-collide; then restores it, sets the forearm
  back to 28 mm and requires self-collision. The design record credits both changes; this fails
  if either stops being necessary (STORY §9: "A joint is easy to add and easy to credit falsely").
- **`test_the_wall_constants_are_the_faces_in_the_world`** - `wall_ref.WALL_A_X` and `WALL_B_Y`
  equal the wall faces derived from `reorient.sdf` (nested **`box(name)`** finds one wall's
  collision box), and `harness.py` scans `world_wall_faces()`. Guards the 10 mm offset: the
  constants held the wall centres (0.46), not the faces (0.45), and survived because the harness
  scanned walls at the same constants (STORY §10).
- **`test_the_arms_settle_before_the_fingers_close`** - in `cycle()`: move to the hover, settle,
  descend, settle at the grasp pose, then close; `SETTLE_TOL` at most 0.005 rad. `send_pair()`
  returns at 0.08 rad of error (34 mm at the hand) and the arm lags 0.53 s, so a finger used to
  meet the object while the hand was still moving.
- **`test_the_suction_carry_keeps_the_fingers_out_of_the_object`** - with `CARRY_EASE` the pad
  face sits 0-1 mm outside the surface while carried; the fingers back off before the suction
  attaches (`engage_grasp`) and squeeze again before it releases (`release_grasp`). Once the cup
  attaches Gazebo stops computing finger contact, so the fingers would otherwise sit 3 mm inside.
- **`test_the_cycle_has_one_definition`** - `task_node.py` hands the object to `stand_up()` and
  calls nothing in `ch.`; `flip_task.py` calls no phase function directly, calls
  `ch.cycle_legs(` exactly once and executes every leg by name.
- **`test_every_height_is_measured_from_the_surface`** - at surface heights 0, 0.05 and 0.10 m:
  the grasp, the set-down and the lower hand's climb (`CLUTTER_H` above the surface) move up
  exactly `h`; the flip station stays at `FLIP_Z` or rises only as far as keeps the turning object
  `FLIP_CLEAR` (30 mm) above its surface; on the floor it is `FLIP_Z` (STORY §12).
- **`test_the_cycle_plans_on_a_raised_surface`** - the whole cycle on a 0.10 m table, planned the
  node's way with the table as a solid: bodies above 4 mm, the table over 10 mm from every arm,
  and the way home over 10 mm from the object just stood up. The table found two faults the floor
  hid: capsule objects 45 mm too tall, and a fingertip sweeping the top as the wrists turned.
- **`test_the_upper_hand_slides_off_the_top_before_the_wrists_turn`** - the `withdraw` leg moves
  the upper hand exactly `slide_off_distance()` along its own fingers, orientation unchanged and
  the lower hand still, leaving the tips `TIP_CLEAR` past the far side. The fix for the fingertip
  that passed 4 mm from a bottle on a table (DESIGN_7DOF.md, 28 Sep).
- **`test_solid_obstacles_are_exact`** - 300 random boxes and cylinders (seed 11) against random
  segments: `segment_solid_distance()` agrees with a 2001-point brute-force SDF search to 0.3 mm
  and never over-reports; a bottle's top is flat (10 mm above it reads 10 mm), not a hemisphere.
- **`test_the_fixtures_are_the_world`** - every fixture in the config is a collision box in
  `reorient.sdf` with the same centre, size and yaw: otherwise the planner avoids a wall that is
  not where the real one is.
- **`test_shared_files_match_the_manifest`** - the manifest check for groups `all` and `flip`
  (see above).

#### `harness.py` - the section B headless harness

The real reorient `TaskNode` against a fake robot, run twice: on the floor, and with every object
on its own 0.10 m table (a config change only - `surface_z` and a fixture per object). 31 checks
on the floor and 33 on tables, about 14 s here. The node log is printed for the floor run.

**What the fake robot models, honestly.** Its docstring: "A robot that is wrong in the ways the
real one is, and right about nothing else."
- **The base** starts a few mm off the origin (-0.004, -0.007) and integrates every `/cmd_vel` for
  20 ms into its true heading and position, so `face()` has to converge. Odometry reports that
  truth.
- **The LiDAR** is `wall_ref.synth_scan()` of the two walls **read from the world file**
  (`world_wall_faces()`), from where the base truly is, so `relocalise()` has to fit it. It used
  to scan walls placed at `wall_ref`'s own constants, which is how the 10 mm wall-centre fault
  survived every harness run (STORY §10).
- **Joint states** echo the last point of every commanded trajectory at once.
- **The finger stall** - "the one physical effect modelled": a finger commanded inside the
  binding width (0.045 + 0.012 m) reports that width instead, which is the stall the node's
  `GRIP CHECK` reads. Closing past it with the hands' midpoint within 60 mm of an object's centre
  grips that object; opening lets it go.
- **The carry**: a held object (welded by `/attach`, or gripped) has its pose frozen in the
  **left hand's frame** at the grasp - what a DetachableJoint does - and follows the left hand
  from then on. The first version captured on the first trajectory after the grasp, when only the
  left arm had moved, so it reported the object 97 mm out of the grip, 49 deg off vertical and 197
  mm dragged, and six checks had to be excluded; nothing is excluded now (DESIGN_7DOF.md §4). A
  friction grip counts as a (perfect) hold, because with `grasp_mode: friction` the fake used to
  pick nothing up.
- **Ground truth**: it publishes `/model/<object>/pose` and `/model/reorient_bimanual/pose`, so
  the node's `LOCALISATION CHECK`, `CENTRING` and stand checks run against the fake's truth.
- **The grasp plugin** reports the state of the joint (`attached` only while welded): reporting a
  friction pinch as attached made `release_grasp()` wait for ever once both hands held to the
  end.
- **What every trajectory sweeps**: each commanded arm trajectory is sampled at six points
  between consecutive points in joint space, and the whole arm (fine capsules, fingers as
  commanded) is measured against every fixture and object from where the fake says they are.

**What it does not model**, by its own statement "It is not a physics simulation": no contact
forces, no gravity (a released object stays where it was let go), no controller lag (joints
arrive at once), a perfectly level `/imu` and a constant -2.2 N on `/ft/*`, a noise-free scan.
The contact sensors report a contact whenever a finger is commanded past the bind width; the
second operand of that condition (`any(...) is not None`) is always true, so they do not depend
on an object being there.

Defs:
- **`_ns(**fields)`** - a factory for message-like classes: returns a class **`M`** whose
  **`M.__init__(**kw)`** default-constructs each field (calling it if callable) then applies the
  keyword arguments.
- **`_Vec`, `_Quat`, `_Pose`, `_Twist`** (each with **`__init__`**) - `x, y, z`; `x, y, z, w`
  (identity); `position` + `orientation`; `linear` + `angular`.
- **`_Logger`** - keeps every line in `lines`. **`__init__`**; **`_emit(kind, msg)`** stores
  `[kind] msg`; **`info`**, **`warn`**, **`error`** emit as `info`, `warn` and `ERROR`. The node
  logs through `info` with `WARN` / `***` in the text, which is what `evaluate()` greps.
- **`_Param`** (**`__init__(v)`**) - holds `.value`. **`_Pub`** (**`__init__(sink)`**,
  **`publish(msg)`**) - hands every message to the sink.
- **`FakeNode`** - "Just enough rclpy.node.Node for the task node to construct and run".
  Class-level `_params` (the YAML) and `SINK` (a no-op until `run()` sets it).
  - **`__init__(name, **kw)`** - a logger and empty subscription and timer lists.
  - **`get_logger()`**, **`get_clock()`** - the logger; a clock whose `now().nanoseconds` is
    `SIM_T`.
  - **`get_parameter(name)`** - the YAML value, or `KeyError` for an unset name (the node's
    `param()` falls back to its default).
  - **`create_publisher(_t, topic, _q=10)`** - a `_Pub` that calls `SINK(topic, msg)`.
  - **`create_subscription(_t, topic, cb, _q=10)`**, **`create_timer(_period, cb)`** - record
    them; timers never fire.
- **`install_stubs()`** - builds `rclpy` (`init`, `spin`, `ok`, `try_shutdown`), `rclpy.node`
  (with `FakeNode`), `rclpy.executors` (`ExternalShutdownException`), and `geometry_msgs.msg`,
  `nav_msgs.msg`, `sensor_msgs.msg` (`JointState`, `LaserScan`, `Imu`), `std_msgs.msg`,
  `trajectory_msgs.msg`, `ros_gz_interfaces.msg` (`Contacts`), `tf2_msgs.msg`,
  `builtin_interfaces.msg`. Nested **`mod(name, **types_)`** registers one module and attaches
  it to its parent. Called at import, before any section module is imported.
- **`_fake_sleep(s=0.0, ...)`** - replaces `time.sleep`: advances `SIM_T` by `s` (at least 0.1
  ms) instead of waiting.
- **`load_params(path)`** - flattens the `task_node:` block of the YAML the way ROS presents it
  (`bottle.cz`, `fixtures`, ...): numbers to float, lists to floats or strings, anything else a
  string with quotes stripped. So `round: false` reaches the node as the string `'false'`, the
  case in which the harness caught the `bool('false')` trap (reorient DESIGN.txt).
- **`world_wall_faces()`** - the faces of `backwall` and `sidewall` towards the robot, read from
  `reorient.sdf` (nested **`box(name)`** finds one collision box): returns wall A's x, its half
  width, wall B's y and span. Module constants `WALL_A`, `WALL_HALF`, `WALL_B`, `WALL_B_SPAN`.
- **`FakeRobot`** - the fake robot above.
  - **`__init__(objects, fixtures=None)`** - true pose, joints, the objects (`xy`, `z`,
    `axis_deg`, `L`, `hw`, `round`), weld/grip flags, the carry record `hold`, the grasp-axis
    record, the two-hand span reference and deviations, `let_go`, the swept-path record `near`
    and `max_raw`, `ik_failures`, `yaw_rotations`.
  - **`odom_msg()`**, **`scan_msg()`**, **`robot_pose_msg()`**, **`joint_msg()`** - odometry
    (the truth), the synthesised scan, the true base pose, the joint states.
  - **`pose_msg(name)`** - an object's ground-truth pose; a carried object's quaternion is built
    so its local +z is its actual axis, "so a flipped object really does read as vertical"; a
    lying one is encoded as the SDF encodes it (roll 90 deg, yaw axis + 90).
  - **`contacts_msg(stalled)`** - one contact or none.
  - **`feed()`** - calls every subscription with the current message for its topic: `/odom`,
    `/scan`, `/joint_states`, `/model/*/pose`, `/contact/*`, `/imu`, `/ft/*`.
  - **`_grasp_midpoint()`** - the world midpoint of the two grasp points, from `ik.fk()`.
  - **`_capture(name)`** - freezes the object's pose in the left hand's frame, records where the
    right hand sits in that frame (the span reference) and, once, the angle between the line
    through the hands and the object's true world axis. That last record is "THE CHECK THAT
    WOULD HAVE CAUGHT THE BOX BUG"; it asserts the object has an `axis_deg` rather than
    defaulting, because a harness check once compared a measurement with itself through a
    missing key (STORY §3).
  - **`span_deviation(name)`** - how far the right hand has moved from where it gripped, in the
    left hand's frame.
  - **`_carry()`** - moves every held object rigidly with the left hand. "Averaging the two hands
    instead goes wrong the instant they stop agreeing, which is exactly the fault this harness now
    has to be able to see."
  - **`_object_caps_base(name)`**, **`_fixture_boxes_base()`** - an object's solids and every
    fixture box in the base frame, from the fake's truth.
  - **`_sweep(msg)`** - samples one arm trajectory in joint space, records the largest joint jump
    between consecutive points (`max_raw`) and the closest approach of the arm to each fixture
    (`fixture`, whole arm), each other object (`other`, whole arm) and the object being handled
    once the hands leave it in step 9/9 (`placed, arm` with `ARM_LINKS`, or `placed, whole arm` if
    the trajectory ends parked, i.e. the way home).
  - **`on_publish(topic, msg)`** - the node's outputs: `/cmd_vel` moves the base; an arm
    trajectory is swept, applied and carries held objects; a gripper command applies the stall,
    grips or lets go (recording the release height and tilt in `let_go`); `/attach` and
    `/detach` set the weld (a detach keeps the hold if the fingers still grip).
  - **`grasp_state_msg(name)`** - `attached` while welded, otherwise `detached`.
- **`raise_onto_tables(params, h)`** - "the SURFACE-RELATIVE proof": gives each object
  `surface_z = h` and a fixture `table_<name>` (0.20 x 0.34 m, `h` high, yawed to its azimuth)
  under it. Nothing in the node is told anything else.
- **`run(surface=None)`** - loads `objects.yaml` (`autostart` false), optionally raises it,
  places the objects at 0.30 m on their azimuths, starts the fake parked, imports and builds
  `TaskNode`, presets every grasp state to `detached`, installs the spies, then runs `cycle()`
  for each object and `return_home()` - "Driving only cycle() left return_home() as code no
  offline check ever executed". Exceptions become result strings. Restores
  `ch.yaw_waypoints` so a second run does not "spy on the spy". Nested:
  - **`reachable7(p, R, side)`** - seven-DOF reachability, as in the suite.
  - **`spy_move(pairs, dt)`** - records every unreachable waypoint handed to the node's move,
    calls the real move, then samples the span deviation of every held object.
  - **`spy_yaw(*args, **kw)`** - records the commanded yaw rotation; it reads the two angles by
    position relative to the centre tuple, because "guessing wrong made the harness report an 85
    degree rotation that was never commanded".
  - **`on_pub(topic, msg)`** - the sink: the fake robot, then the grasp-state echo.
- **`main()`** - runs the floor and the 0.10 m tables (`RAISED`), prints `RESULT`, exits 1 on any
  failure.
- **`evaluate(node, robot, results, label, fails, show_log=True)`** - the checks, printed by
  nested **`check(ok, msg)`**:
  - each `cycle()` and `return_home()` returned True;
  - no commanded waypoint unreachable; no object left welded (one of the four original bugs);
  - the largest commanded yaw rotation at most 95 deg (the 148 deg bug);
  - for each object the hands gripped within 6 deg of its true axis **in the world**, "because
    that is the frame the error appears in" (the box bug), and a grasp frame was recorded for
    every object (so that check cannot pass by not running);
  - no `PLAN MISS` line: every leg came from the one whole-cycle plan (a leg solved alone took the
    other wrist branch, `right_j4 off 87.7 deg`, DESIGN_7DOF.md);
  - no handover line (`lower hand opens and withdraws`, `one hand alone completes`, `ONE-HAND
    TORQUE`, `upper hand lowers it`): the switch had been added to the offline path while the
    real `cycle()` kept the handover "for a whole session with 43 offline checks and 12 harness
    checks all passing";
  - per object: the right hand moved under 2 mm relative to the left over every move from grasp to
    release; spans were sampled in steps 4/9-8/9 (lift, yaw, flip, lower, settle); the hands let
    go only at the upright height on its surface (within 5 mm) and under 3 deg of tilt;
  - no joint moved more than 60 deg between trajectory points (the 321 deg spin);
  - every swept clearance at least 5 mm, every fixture was swept, and the way home was checked
    against the object just stood up;
  - no `ERROR` line, no `***` line ("otherwise a cycle could 'succeed' while reporting that the
    grasp closed on air"; `UNMODELLED` is empty - nothing is excluded), and no `WARN` line except
    the recentring `deadband` notice. The comment above that last check still describes an older
    exclusion of `flip did not fully converge`; the code excludes only `deadband`.

### pick-place-7dof: `src/pnp_behavior/test/` and `crosscheck.py`

#### `test_task.py` - the section A offline suite

Offline validation of pick and place: floor to a 0.10 m shelf, three objects, the arms planned
parked to parked in two halves (pick, then place after the base turns to the slot). 77 checks,
about 52 s here including the harness it runs. Its docstring records why it measures bodies and
not points: the first version "passed every check and the section still failed in simulation,
because it modelled each gripper as a POINT", and could not see fingers driven 25-35 mm into the
floor. Many tests carry an E-number from `ERROR_CATALOGUE.txt`, which was written for this
section's redesign. The runner is the same as reorient's; its summary prints the worst clearance
of each planned half and how far the open fingertips reach past the grasp point (0.062 m).

Key constants:
- `REACH = 0.30`, `OPEN_POS = 0.065`, `MIN_CLEARANCE = 0.004`, `HALF_WIDTH = 0.045` m;
  `BASE_RADIUS = 0.1775` m; `SHELF_TOP = PED_TOP = 0.100` m (the shelf came down from 0.17 to
  0.10 m, STORY §12); `PED_HALF_RADIAL = 0.090` m.
- `PICK_PSI = {'bottle': 72.0, 'can': 96.0, 'box': 108.0}` deg in the base frame; `PLACE_PSI =
  90.0` (tangential to the slot, always, because the barrier chamfers run tangentially, E12).
- `OBJECTS`: bottle 0.240 m, `close` 0.047, pick azimuth 0, `axis_yaw` 72, slot 130 deg; can 0.200
  m, pick 55, `axis_yaw` 151, slot 180 deg; box 0.220 m, flat, pick -55, `axis_yaw` 53, slot 230
  deg; all `cz` 0.045 above `surface_z` 0.0, placed on `place_surface_z` 0.100, `grip_dz` 0.025.
  `place_z` (the resting centre on the shelf) is derived, never configured.
- `GRIP_CONTACT_THRESHOLD = 0.001` m, which must match `check_grip()`; `WALL_X, WALL_HALF = 0.46,
  0.45` for the synthetic single-wall scans; `ORDER = ('bottle', 'can', 'box')`.

Helpers:
- **`_binding_half_width(o)`** - the widest part of the object the finger plate reaches (E21: sizing
  `close` from the width at the grasp height gave 0.040 and drove the finger's lower edge 9.9 mm
  into the object - "a body with extent was treated as a single coordinate").
- **`_yaml_float(key)`** - a scalar from the real `targets.yaml`, "so tests cannot drift from the
  run".
- **`_shelf_ramps()`** - rebuilds every barrier's top surface from the shelf SDF in (radial, z):
  foot, crest, pitch, mu, thickness; "Reads the real file rather than repeating the design
  constants".
- **`_node_src()`** - `task_node.py` plus the shared `node_base.py`.
- **`_object_dict_keys()`** - the per-object keys the node sets: the shared `object_params()` in
  `node_base.py` plus this section's additions in `task_node.py`, read from source; returns them
  with the node source.
- **`_world_corners(pose, size)`**, **`_shelf_boxes()`** - the eight world corners of an SDF box
  posed `0 pitch yaw`; every collision box in the shelf model by name.
- **`_placed(name)`** - an object's centre and end points once it lies in its slot.
- **`_s(o)`, `_psi(name)`** - grip half-separation; pick yaw in radians.
- **`_cycle(o, name=None)`** - `ch.full_cycle()` at the pick yaw, placed tangential. With no
  `name` it infers the object from its length (0.240 is the bottle, anything else the box), so
  the three tests that call it without a name run the can at the box's pick yaw (108 deg, not 96).
- **`_reachable7(p, R, side)`** - seven-DOF reachability, as in reorient.
- **`_commanded_curl()`** - `CURL_CLOSED` read from `arm_commander.py`.
- **`_fixtures()`** - the fixtures the config gives the planner: name to (centre, yaw, size).
- **`_to_base(h)`** - a world-to-base rotation for a base facing heading `h`.
- **`_shapes(n, h, placed)`** - one object's solids as the node models it, lying on the floor or
  lying in its slot.
- **`_slot(n)`** - the pedestal fixture under an object's slot centre.
- **`_planned(name)`** - both halves exactly as `TaskNode.plan_half()` makes them: the pick half
  from the parked pose facing the object; the place half from where the pick ended, facing the
  slot, pinned to parked at its end; the world (other objects lying or already placed, walls,
  pedestals, the slot separately) as obstacles; fingers as commanded. Nested **`others(h)`**
  builds the other objects' solids and **`at(legs)`** maps legs to waypoint indices. Cached.

Tests, in file order:
- **`test_fingers_do_not_gouge_into_the_object`** - pad face (`close - 0.006`) penetrates the
  binding width by 1-4 mm. E21.
- **`test_grip_holds_the_object_once_the_weld_is_released`** - during the settle the four finger
  faces must hold the weight plus the downward wedge of a sloped contact (`4 x F x sin(phi)` on a
  round object, none on a flat one) with 15 % to spare. It uses a 3.0 N force and mu 1.0
  written in the test, not read from the URDF as reorient's version does.
- **`test_palm_clears_the_top_of_the_object`** - palm underside (grasp + 0.027 m) 4 mm above the
  top, fingertips below the top by 15 mm and above the floor by 10 mm. E6: aiming at the centre
  put the palm 18 mm into the object and tipped the base; "there is NO object height that fixes
  this while grasping at the centre".
- **`test_shelf_barriers_exist_on_every_slot`** - six ramps, two per slot. "Cylinders roll.
  Removing the barriers is not an acceptable fix."
- **`test_shelf_barriers_are_properly_chamfered`** - every barrier pitched over 20 deg, rising
  away from the slot, its foot flush with the pedestal (no step), 8 mm clear of a correctly
  placed object, capturing 25 mm of error, on the pedestal, and slippery enough to slide down
  (`mu < tan(pitch) - 0.15`). E12(a): flat rails caught the object and the arm pressed on until
  the robot tipped.
- **`test_contact_topics_use_the_name_gazebo_actually_publishes`** - the launch file bridges
  `world/pick_place/model/pnp_bimanual/link/<finger>_link/sensor/<finger>_contact/contact` for
  all four fingers and remaps each to `/contact/<finger>`. Gazebo ignores `<topic>` for contact
  sensors (STORY §2); "A harness cannot catch this - Gazebo is not running - so it is checked
  structurally".
- **`test_sensor_topics_and_subscriptions_agree`** - `/imu`, `/ft/left`, `/ft/right`, `/odom` and
  `/scan` are subscribed and bridged: an unbridged subscription is silent and keeps its default,
  "which is how '0/2 touching' looked like a real measurement".
- **`test_the_headless_harness_passes`** - runs `harness.py` in a subprocess; fails on a non-zero
  exit or any `[FAIL]` line, quoting the first six.
- **`test_the_robot_cannot_see_its_own_arms`** - `lidar_z` (from `robot.urdf.xacro`) is 50 mm
  above the highest travel-pose arm point and above the arms' full upward reach, and both walls
  are taller than the LiDAR. The LiDAR at 0.460 m scanned the wrists at 0.440, the wall fit came
  back at rms 105 mm and `face()` landed 23 deg off (STORY §2).
- **`test_the_lift_has_margin_for_the_aim_correction`** - the lift solves at the aim radius 0.300
  +/- 15 mm, at the pick yaw and at 90 deg, and `reach_max` in the config (0.315) lies inside
  that range. The margin was once 4 mm against a +/-10 mm aim correction (STORY §2).
- **`test_the_object_list_agrees_everywhere`** - the config `order`, the world's spawned models,
  the launch file's bridge loop, the `grasp_joint` welds in `gazebo_plugins.xacro` and the
  verify node's list are one set. A weld left declared for the removed can logged "child model
  could not be found" on every update.
- **`test_task_node_sets_every_object_key_it_reads`** - every `o['key']` the node reads is set by
  `object_params()`. E22: the line that set `grip_dz` silently failed to apply and every object
  died with `KeyError` "before any motion was commanded" while "the tests were testing the tests".
- **`test_every_config_key_is_loaded_and_every_loaded_key_is_configured`** - per-object keys agree
  in both directions: a key the node never loads "is dead config that looks live"; a key the
  YAML lacks runs on a hard-coded default.
- **`test_the_test_objects_match_the_shipped_config`** - eleven keys of every object in `OBJECTS`
  equal `targets.yaml`: "If the two drift, the suite certifies a machine that does not exist."
- **`test_barriers_do_not_reach_into_another_slot`** - no barrier corner above the shelf top lies
  inside a neighbouring slot's footprint, in world coordinates, with over 5 mm to spare, and every
  barrier shares its pedestal's yaw. E12(b): 0.300 m barriers on slots 0.2536 m apart reached 3.6
  mm into the neighbour, 9.4 mm proud, pushing the object away from the slot it was entering;
  "the per-slot chamfer test is structurally unable to see" this.
- **`test_barriers_are_long_enough_to_cradle_their_object`** - every barrier at least as long as
  the longest object, so shortening them for E12 did not go too far.
- **`test_barrier_is_tall_enough_to_stop_a_roll`** - lifting the object over the crest takes more
  than four times the energy of a solid cylinder rolling at 0.15 m/s.
- **`test_hands_never_reach_barrier_height`** - with the distal phalanx: closed (tips curled on a
  round object, straight on the box) the tips stay 5 mm above the shelf top and are either inboard
  of the barrier foot or 5 mm above the crest; letting go, the node opens only to
  `motion.release_closure()` with the tips straight, rises, then opens fully (checked in the
  source), the straight tips stay 3 mm above the chamfer, and that buys over 3 mm against opening
  fully. The old form measured the plate alone and "reported the tips 16 mm above the crest while
  the real, longer finger reached 6 mm BELOW it".
- **`test_weld_is_released_before_the_object_can_touch_a_barrier`** - at release the underside
  (`place_z + place_drop - hw`) is above the crest, `place_drop` is at most 30 mm, and place,
  settle and retreat are continuous. E12b: "A chamfer can only steer a FREE body."
- **`test_every_waypoint_is_reachable`** - `_reachable7` at every waypoint of `_cycle()`.
- **`test_travel_pose_is_collision_free`** - `check_pose()` of the travel pose over 10 mm. E8: the
  old travel-pose test checked limits, radius, height and side while the palms sat 45.7 mm inside
  each other.
- **`test_the_trips_to_and_from_parked_are_planned_and_clear`** - samples the joint-space line
  into every `unpark` and `park` waypoint: over 4 mm. The trip used to be "ONE blind joint-space
  jump that no check looked at".
- **`test_grasp_tolerates_a_few_mm_of_pose_error`** - at least 2 mm of finger over-travel past the
  surface (so a finger still meets the object when the base settles a fraction of a degree off),
  and never past the centre.
- **`test_travel_pose_is_compact_and_on_side`** - joint limits, the hands inside the base radius,
  above 0.20 m and on their own sides. Note: its limit tuple has six entries in the six-joint
  order and `zip()` stops at six, so against the seven-joint pose `j2b` is compared with the
  elbow's limit, `j3` onwards with the next one, and `j6` is not checked; the current pose passes
  either way.
- **`test_collision_model_agrees_with_the_ik`** - as reorient's, seed 4242: "If it drifts, every
  clearance number below is measuring the wrong robot."
- **`test_no_body_collides_anywhere_in_the_cycle`** - both planned halves, every waypoint, over 4
  mm.
- **`test_fingertips_stay_above_the_floor`** - from the grasp height, over 15 mm. E2.
- **`test_arms_start_on_their_own_sides`** - as reorient's: the hands start on their own sides.
- **`test_path_is_continuous`** - `ch.is_continuous()` and no Cartesian step of 80 mm or more. E7.
- **`test_fingers_actually_reach_the_object`** - the face is inside the binding width by 2-10 mm.
  E3: the first `close` left an 8 mm air gap per side and "the weld did all the work".
- **`test_fingers_clear_the_object_while_descending`** - open, the face clears the object by 5 mm.
- **`test_grip_points_lie_within_the_object`** - `0.30 L < s < L/2`.
- **`test_wall_gives_the_true_heading_from_any_orientation`** - a synthetic single-wall scan every
  11 deg round the circle: `heading_from_scan()` within 0.01 deg. The base turns about 530 deg
  per run and odometry drifts (E13).
- **`test_wall_fix_survives_range_noise`** - 2 mm noise within 0.15 deg, 5 mm within 0.30 deg: "It
  has to beat the tolerance it is servoing to".
- **`test_wall_fix_rejects_rubbish_rather_than_guessing`** - an empty scan and a circular one are
  rejected with a reason.
- **`test_corner_gives_the_full_pose_not_just_heading`** - two perpendicular walls from seven
  poses: position within 1 mm, heading 0.01 deg. E14: heading alone left the base translated and
  every object misplaced.
- **`test_corner_fix_survives_noise`** - 5 mm noise every 29 deg: within 5 mm and 0.5 deg.
- **`test_aim_correction_absorbs_the_residual_drift`** - base drift of 5-20 mm in four directions
  at azimuths 0, 130 and 230 deg: the approach and place still solve and clear 4 mm, which is why
  the base is recentred rather than the arm stretched.
- **`test_release_happens_above_the_resting_height`** - `place_drop` 5-20 mm (it is 16): pressing
  a welded object into the shelf lifted the robot.
- **`test_pose_fix_is_never_partially_valid`** - `pose_from_scan()` returns a full pose or None
  with a reason, never a tuple holding None. E18.
- **`test_aim_target_handles_a_missing_fix_without_crashing`** - no fix gives the nominal,
  uncorrected aim; a good fix a corrected aim within 20 mm; a malformed fix raises `ValueError`.
- **`test_a_stale_pose_fix_is_worse_than_none`** - a pose measured facing the shelf reused 60 deg
  later is over 150 mm wrong and unreachable. E17 (`if pose_fix is None` never true again).
- **`test_the_arms_never_swap_ends`** - E19 "as a MECHANISM": a yaw from -40 to +40 deg drives the
  ends through equal y on purpose; no step reaches `s`, the left hand stays on its pinned end,
  and `_stations()` keeps the assignment at other angles. With the old y-sort restored this
  reports a 169.9 mm jump (ERROR_CATALOGUE, corrections).
- **`test_grasp_detection_has_margin`** - the stall over-travel exceeds twice the 1 mm contact
  threshold, or a real grasp "could be reported as closing on air".
- **`test_the_runtime_checks_are_actually_wired_in`** - `check_grip`, `check_lifted`, `check_yaw`,
  `check_placed`, `check_grasp_centring`, `check_localisation`, `settle_arms` and
  `check_both_hands_holding` defined and called, and the threshold in the source equals
  `GRIP_CONTACT_THRESHOLD`.
- **`test_yaw_alignment_actually_reaches_the_slot_angle`** - ends tangential, in steps at most 1.5
  `MAX_STEP` (37.5 mm).
- **`test_pick_yaws_are_inside_the_measured_envelope`** - 5-22 deg off tangential, and the grasp
  clears every body by 8 mm. N1.
- **`test_the_two_objects_bracket_tangential`** - pick yaws on both sides of 90 deg.
- **`test_config_axis_yaw_agrees_with_the_world_spawn_pose`** - N5: each object spawns rolled 90
  deg with axis `spawn yaw - 90` equal to `axis_yaw`, at 0.30 m on its pick azimuth (10 mm), at
  `cz`. "Nothing else in the system can detect a mismatch here."
- **`test_config_grip_dz_matches_the_choreography_constant`** - `grip_dz == ch.GRIP_DZ`.
- **`test_every_choreography_call_in_the_node_has_the_right_arity`** - as reorient's, on
  `task_node.py`; `pick_legs`, `place_legs`, `plan_inputs`, `grip_half_separation` and
  `left_sign` must be among the calls. E23.
- **`test_waypoint_steps_are_bounded`** - largest step at most 1.5 `MAX_STEP`. E7: 67.5 mm steps on
  the lift.
- **`test_hands_stay_on_the_object_along_its_axis`** - each hand at least 25 mm and 8-25 % of the
  length in from its end.
- **`test_the_rotating_object_clears_the_robot_and_placed_objects`** - N2: the disc swept by the
  yaw clears the mast by 20 mm, and the carried underside clears a placed top.
- **`test_carried_object_clears_an_already_placed_one`** - carried underside (`LIFT_Z` 0.34 m -
  hw) 20 mm above any placed top. E10: at 0.30 m it struck the bottle just placed.
- **`test_placed_object_has_real_margin_on_its_pedestal`** - 30 mm of pedestal either side of the
  longest object. E11.
- **`test_placed_objects_do_not_overlap`** - slot centres further apart than the mean length. E9:
  slots 20 deg apart stacked the objects.
- **`test_placed_objects_clear_the_robot_base`** - placed ends 15 mm outside the base radius.
- **`test_placed_objects_sit_on_a_pedestal`** - a pedestal within 20 mm of every slot centre.
- **`test_config_matches_this_file`** - `reach`, `open_pos`, and each object's `cz`,
  `place_surface_z`, `length`, `close`.
- **`test_the_arms_load_already_parked`** - as reorient's, init values and gain 1.9: "This variant
  shipped with gain 6.0 while all twelve arm joints still loaded at 0.0."
- **`test_every_gripper_command_is_as_wide_as_the_controller`** - every `grip_pub.publish(` sends
  as many values as `gripper_controller` declares joints (eight). The 7-DOF port added a distal
  phalanx per finger but the node still published four values, which a ros2_control controller
  rejects, "and every offline check here would still have passed". The parser matches
  parentheses (a `'))'` scan truncated `_curl_for(float(val))` "and this guard reported its own
  parse as a 4-wide command") and anchors on the unindented `gripper_controller:` (the indented
  one counted the arm's seven).
- **`test_shared_files_match_the_manifest`** - group `all`.
- **`test_the_box_is_gripped_round_its_sides_not_at_its_top`** - the Gazebo fault of STORY §12:
  the node sets `curl_this_object = bool(o['round'])`, `round` is parsed by `_as_bool`, every
  object declares it; in `cycle()` hover, settle, descend, settle, gate the jaw, then close;
  `SETTLE_TOL` at most 0.005 rad; and the straight tips reach 30 mm down the box's sides.
- **`test_every_wait_is_on_simulation_time`** - as reorient's, also `drive`.
- **`test_the_node_assigns_every_attribute_it_reads`** - the E22/E23 attribute audit.
- **`test_the_cycle_is_built_only_from_its_legs`** - no phase function or `full_cycle` called
  directly; `ch.pick_legs(` and `ch.place_legs(` once each; every leg (`unpark`, `approach`,
  `lift`; `carry`, `yaw`, `lower`, `settle`, `rise`, `park`) executed.
- **`test_the_planner_is_given_the_world`** - `plan_half()` passes the obstacles, pins, `wide`,
  every other object and `self.fixture_boxes()`.
- **`test_every_height_is_measured_from_a_surface`** - the grasp from `surface_z`, the set-down on
  `place_surface_z`, the rise equal to `motion.rise_clear()` with the tips `TIP_CLEAR` above the
  placed object, and the shelf model's pedestal tops are exactly `SHELF_TOP`.
- **`test_the_fixtures_are_the_world`** - `back_wall`, `side_wall` and `ped1`-`ped3` in the config
  equal the shelf model's boxes, yaw included.
- **`test_the_wall_constants_are_the_faces_in_the_world`** - wall faces from the shelf model, and
  the harness scans `world_wall_faces()`.
- **`test_no_planned_joint_move_spins_the_long_way`** - raw steps within `JOINT_MAX_STEP`, the pick
  half starts and the place half ends at parked, and the place half starts exactly where the pick
  half ended.
- **`test_the_arms_keep_clear_of_the_world_along_the_real_path`** - along the joint-space path, over
  10 mm from every other object and fixture (all links), from the slot pedestal (the arm links
  while the hands work into it, `SLOT_LEGS`), and from the object just placed (the arm links while
  rising off it, all links on the way home).
- **`test_the_arm_never_intersects_itself_on_the_plan`** - self-clearance on the plan no worse than
  -15 mm (the known wrist-unroll bound).
- **`test_the_suction_carry_keeps_the_fingers_out_of_the_object`** - carrying, the pad sits -0.5 to
  +1.5 mm off the surface, and the config says `grasp_mode: suction`, "the same grasp as the
  reorient section".
- **`test_config_masses_are_the_models`** - the config masses equal each model's `<mass>`: the
  `GRASP QUALITY` and `SUCTION` lines are computed from them.
- **`test_the_pad_half_thickness_is_the_urdf`** - `motion.PAD_HALF` is half the URDF pad, because
  it sets the release opening and the carry ease.

#### `harness.py` - the section A headless harness

The real pick-place `TaskNode` against a fake robot: all three objects from the floor to the 0.10
m shelf, then home. 44 checks, about 8 s here. It has no `raise_onto_tables` (the shelf is in
the world).

- **Same code as reorient's harness**, with `pnp_behavior` in place of `reorient_behavior`
  (documented there): **`_ns`** (with **`M`**, **`M.__init__`**), **`_Vec`**, **`_Quat`**,
  **`_Pose`**, **`_Twist`**, **`_Logger`** (**`_emit`**, **`info`**, **`warn`**, **`error`**),
  **`_Param`**, **`_Pub`** (**`publish`**), **`FakeNode`** (**`get_logger`**, **`get_clock`**,
  **`get_parameter`**, **`create_publisher`**, **`create_subscription`**, **`create_timer`**), the
  stub classes' **`__init__`**, **`install_stubs`** (**`mod`**), **`_fake_sleep`**,
  **`load_params`**, and the `FakeRobot` methods **`odom_msg`**, **`scan_msg`**,
  **`robot_pose_msg`**, **`joint_msg`**, **`pose_msg`**, **`contacts_msg`**,
  **`_grasp_midpoint`**, **`_capture`**, **`span_deviation`**, **`_carry`**,
  **`_object_caps_base`**, **`_fixture_boxes_base`**, **`grasp_state_msg`**.

Key constants: `ROBOT_MODEL = 'pnp_bimanual'` (the ground-truth topic); `BIND = 0.045 + 0.006` m,
where a finger stalls: "its pad face meets the 45 mm surface when the finger is at half_width +
PAD_HALF. Letting go opens to motion.release_closure(), 4 mm past that, so a fake that stalled
any wider would think the hands were still holding and lift the object off the shelf with them on
the way up."

What differs:
- **`world_wall_faces()`** (nested **`box`**) - reads the walls from the shelf model
  (`pnp_gazebo/models/shelf/model.sdf`), "the walls are part of the shelf model in this section".
- **`FakeRobot`** - `__init__` adds `slot`, the pedestal the current object is being put on.
  - **`feed()`** - the robot's pose topic uses `ROBOT_MODEL`; the contact condition uses `BIND`.
  - **`_sweep(msg)`** - fixtures are measured with the whole arm, except the slot's pedestal
    while the hands work into it (step 7/8, and 8/8 until the trajectory ends parked), which is
    measured with the arm links only and recorded as `slot, arm`; the object being handled is
    measured only in step 8/8 (`placed, arm` / `placed, whole arm`).
  - **`on_publish(topic, msg)`** - a `/cmd_vel` also calls `_carry()`: "THE BASE TURNS WITH THE
    OBJECT HELD in this section - to face the shelf - so a held object has to go round with it";
    the stall uses `BIND`; `let_go` also records where the object was left (`xy`).
- **`run()`** - `targets.yaml`; objects at 0.30 m on their `pick_azimuth`, at `surface_z + cz`.
  Nested **`reachable7`**, **`spy_move`**, **`spy_yaw`**, **`on_pub`** as reorient's, plus
  **`slot_of(name)`**, the fixture box (under 0.5 m tall) containing the slot centre, set as
  `robot.slot` before each object's cycle.
- **`main()`** - one run, "floor to a 0.10 m shelf".
- **`evaluate(...)`** (nested **`check`**) - reorient's checks except the handover-line check, with
  the phases held two-handed being 4/8, 6/8 and 7/8 (lift, carry and yaw, lower and settle), the
  let-go condition "it lay ON the shelf, in its slot" (resting height within 5 mm, still lying:
  tilt over 85 deg, within 10 mm of the slot centre), and the fixture check accepting `slot, arm`.

#### `crosscheck.py` - the error catalogue re-derived from the shipped files

Not a test: a report that walks `ERROR_CATALOGUE.txt` entry by entry and re-derives each from the
shipped files ("Every check reads the SHIPPED files, not test fixtures"). It imports
`test_task.py` to reuse `_object_dict_keys()` and `_planned()`, uses paths relative to the
working directory, so it must be run from `src/pnp_behavior`, prints one `[ok ]` / `[OPEN]` line
per entry and `N/M clear, K open`, and always exits 0. The catalogue holds the output of an
earlier version ("32/33 clear, 1 open", with E29 open); the current file reports 43/43, covering
E1-E29, N1, N2, N5, the box fault of 28 September (`BOX`), the manifest (`SHARED`) and the
planned cycles (`CYCLE`). Several entries (E5, E8, E13, E19, E20, E25) are string-presence checks
on the source; the measured versions are in the suite. Part 7 documents it in full.
- **`chk(eid, what, ok, detail)`** - appends one result row.
- **`yaml_f(key, block=None)`** - a scalar from `targets.yaml`, optionally inside one object's
  block; None if absent.

### perceive-7dof: `src/perceive_behavior/test/`

#### `test_perceive.py` - the section C offline suite

Offline validation of seeing and deciding, plus the one-robot checks. 26 checks, about 16 s here
including the harness; one needs NumPy and OpenCV. Its docstring is the post-mortem of "it could
not detect any objects" (STORY §13): the perception node died on the first object it saw
(`lying_cz` and `upright_cz` read and never loaded, a `KeyError` inside the image callback); the
measurement assumed a flat rectangle, so from a camera 71 deg down a standing bottle "1.7x longer
than wide" read as lying, 59 mm off; and the robot's parked hands hid the near half of anything in
front. "Every check below that is about perception drives it with what the camera REALLY sees."
The runner is the same pattern and ends with `N checks, M failed`.

Key constants: `REACH = 0.30`, `OPEN_POS = 0.065`, `MIN_CLEARANCE = 0.004` m; `OBJECTS` bottle
(0.240 m, `upright_cz` 0.120), can (0.200 m, 0.100) and box (0.220 m, 0.110, flat), all `cz`
0.045, `close` 0.048, each with the model's colour `rgb`; `CAMERA` = the workspace camera,
`CameraModel.from_fov((0.05, 0.0, 0.62), 1.244, 1.204, 640, 480)` (position, pitch 71.3 deg,
horizontal field 69 deg, image size); the paths `CFG` (`config/task.yaml`), `WORLD`, `URDF`,
`LAUNCH`.

Helpers:
- **`_src(*names)`** - the named files of `perceive_behavior/` concatenated.
- **`_node_src()`** - what the running task node is made of: `task_node.py`, `sense_task.py`,
  `flip_task.py`, `node_base.py`.
- **`_cfg_block(node)`** - one node's block (`perception_node`, `task_node`, `verify_node`) of
  `task.yaml` as text.
- **`_world_objects()`** - every `<include>` of `perceive.sdf`: name to `[x, y, z, roll, pitch,
  yaw]`.
- **`_param_reader(node)`** - a `get(key, default)` over one node's block, inline maps included
  (`bottle: {hsv_lo: [...], ...}` becomes `bottle.hsv_lo`).
- **`_hsv(rgb)`** - an RGB colour in 0-1 as OpenCV HSV (H 0-180, S and V 0-255).
- **`_plan(name)`** - the stand-up of a perceived object planned as the node plans it, facing it,
  with the other objects and the two walls (written here as boxes) in the world. Nested
  **`base(wx, wy)`** rotates world into the base frame.

Tests, in file order:
- **`test_camera_projection_inverts`** - `to_pixel()` then `to_plane()` returns the point to 1e-9
  over a grid of the workspace at both object heights, "or every measurement is wrong".
- **`test_perception_recovers_every_pose_from_its_true_silhouette`** - the round trip on what the
  camera sees: for every object, both resting states, ten random poses (seed 7) at 0.27-0.33 m and
  +/-8 deg, the solid's outline is projected and snapped to whole pixels (`vision.observe`) and
  fed to `vision.fit()`. The state must come back right with over 10 px of margin over the wrong
  one, the position within 3 mm (8 mm for a standing box) and a lying axis within 1.5 deg.
- **`test_a_standing_bottle_is_not_read_as_lying`** - "THE FAULT BEHIND THE CRASH, pinned": the
  standing bottle at 0.30 m reads upright within 2 mm, and its silhouette really is elongated
  (moments ratio over 1.4).
- **`test_the_image_pipeline_finds_every_object`** - the whole path on an image: `render.render()`
  ray-casts one object (five cases covering all three objects and both states) with the
  look-pose arms drawn in,
  and the node's own `detect.detect()` must find it whole, in the right state, within 3 mm, and
  find nothing else. Needs NumPy and OpenCV; without them it prints `(skipped: ...)` and returns.
- **`test_the_colour_windows_contain_the_models_and_exclude_the_robot`** - each object's HSV window
  in the perception config holds its colour at 35, 50, 75 and 100 % light, and no window holds
  any `<color rgba>` of the robot URDF at 35 or 100 %, "or an arm in view would be detected as an
  object".
- **`test_the_camera_config_is_the_urdf`** - the perception config's `cam_x`, `cam_y`, `cam_z`,
  `cam_pitch`, `horizontal_fov`, `image_width`, `image_height` equal `workspace_cam_joint` and the
  sensor in `mast_sensors.xacro`; the sensor topic is `workspace_cam` and it is bridged.
- **`test_the_perception_node_loads_every_key_it_uses`** - "THE CRASH, as a test": every `sp['key']`
  that `detect.py` reads is loaded by `object_specs()`, and `perception_node.py` no longer reads
  `d['lying_cz']` or `self.dims`.
- **`test_one_bad_frame_does_not_kill_perception`** - `on_image()` wraps `detect()` in
  `try ... except Exception`: an exception in the callback is logged and skipped rather than
  leaving `spin()`.
- **`test_the_parked_arms_hide_the_view_and_the_look_pose_does_not`** - "WHY THE ARMS MOVE TO
  LOOK": over test poses at three radii and three bearings, every object standing and lying at
  60/90/120 deg, the sight lines from the camera to 12 outline points pass through a parked arm
  (clearance below zero) but clear both arms in the look pose by over 20 mm. Nested
  **`worst(ql, qr)`** returns the smallest sight-line clearance for one arm pose. If the parked
  arms stopped blocking, the look pose would be unnecessary, so that is asserted too.
- **`test_the_look_move_is_clear`** - the look pose is within 50 deg of parked on every joint and
  inside all seven joint limits, and 41 samples of the straight joint-space move keep arm-arm
  over 40 mm, base and mast over 20 mm, floor over 50 mm and self-clearance above -1 mm (the
  fingertip passes its own forearm at +0.3 mm near parked; "bounded, not zero").
- **`test_stale_or_clipped_detections_are_refused`** - in `sense_task.py`: `sense()` accepts only
  frames stamped after `after` and not clipped, `sense_all()` refuses clipped blobs, and
  `observe()` and `observe_all()` move to the look pose, sense, then go back to parked, in that
  order.
- **`test_the_axis_gate_is_the_stand_up_envelope`** - `max_axis_dev_deg` is 20, and the angle
  between an object's axis and the line to it is shown invariant under a rotation of the base, so
  a base that can only turn cannot fix it: such an object is reported, not tried (STORY §14:
  "That is why perceive has to refuse objects lying the wrong way").
- **`test_shared_files_match_the_manifest`** - groups `all`, `flip` and `sense`, fourteen files.
- **`test_the_stand_up_is_the_shared_one`** - `TaskNode(SenseTask)` returns `self.stand_up(`,
  `SenseTask(FlipTask)`, and `task_node.py` calls nothing in `ch.`: "This section decides; the
  reorient section's code acts."
- **`test_the_node_assigns_every_attribute_it_reads`** - the attribute audit over the four node
  files.
- **`test_every_wait_is_on_simulation_time`** - `sense`, `send_pair`, `settle_arms`, `grippers`,
  `set_grasp`, `check_grip`.
- **`test_the_config_holds_no_object_positions`** - each object's config block holds only
  `look_azimuth`, `length`, `half_width`, `round`, `mass`, `surface_z`, `cz`, `upright_cz`,
  `close`, and those equal `OBJECTS`: "Where an object is, and how it lies, is for the camera to
  say."
- **`test_the_world_is_what_the_stand_up_was_verified_for`** - the world's objects are this set,
  each at 0.30 m (5 mm), within 3 deg of its `look_azimuth`, at its resting height, a lying one
  within the 20 deg envelope, and the objects at least 60 deg apart. The README records why they
  are 65 deg apart: at 55 deg the right palm passed a standing neighbour by 15 mm.
- **`test_the_fixtures_are_the_world`** - the config's fixtures equal `perceive.sdf`'s wall boxes
  (centre and size).
- **`test_the_wall_constants_are_the_faces_in_the_world`** - `wall_ref`'s constants are the faces
  of `perceive.sdf`'s walls. Nested **`box(name)`** finds one wall. The README: the world "had no
  LiDAR walls, so localisation had nothing to fit. It is now reorient's world."
- **`test_the_object_list_agrees_everywhere`** - the config's three lists (task, perception,
  verify), the world, the launch bridge loop and the suction joints are one set, and every model
  carries a `PosePublisher` (the README: the object models "published no ground truth, so the
  verification was blind").
- **`test_every_sensor_the_nodes_subscribe_to_is_bridged`** - the launch file bridges
  `/workspace_cam`, `/workspace_cam_info`, `/imu`, `/ft/left`, `/ft/right`, `/scan`, `/odom`,
  `/clock` and the robot's pose, and starts `perception_node`.
- **`test_the_stand_up_plans_for_every_lying_object_in_this_world`** - `_plan()` for the can and
  the box: bodies over 4 mm at every waypoint, and along the joint-space path every other object
  over 20 mm and every wall over 10 mm.
- **`test_every_gripper_command_is_as_wide_as_the_controller`** - the shared publish sends as many
  values as `gripper_controller` has joints.
- **`test_the_arms_load_already_parked`** - every arm joint's `init=` is the travel pose.
  Pick-place, perceive and navigate all still had the startup-windmill fault "long after
  reorient was fixed" (STORY §3).
- **`test_the_headless_harness_passes`** - runs `harness.py`; fails on a non-zero exit or any
  `[FAIL]`.

#### `harness.py` - the section C headless harness, with a fake camera

The real perceive `TaskNode` - survey, sense, decide, stand up - against the fake robot plus a
fake camera, in the world file's layout: a bottle standing, a can and a box lying. 38 checks,
about 9 s here. The docstring states the camera's point: "every frame, each object's true
silhouette is projected through the same camera model the node uses (vision.outline_points), any
outline point whose sight line the robot's OWN ARMS block is hidden - exactly what a parked hand
does to a real image - and the blob is fitted by the node's own vision.fit(). If the node ever
looked with its arms in the way, its measurement would be off and its own PERCEPTION CHECK would
say so. Object positions come from the WORLD FILE, since the config holds none."

What it does not model: there is no image. The fake publishes `/targets` - the perception node's
output - directly, so `perception_node.py`, the colour thresholds and `detect.detect()` do not run
here; they are checked by the suite on rendered images, where OpenCV is installed. Objects do not
hide one another in this fake (navigate's does).

- **Same code as reorient's harness**, with `perceive_behavior` (documented there): **`_ns`**
  (**`M`**, **`M.__init__`**), **`_Vec`**, **`_Quat`**, **`_Pose`**, **`_Twist`**, **`_Logger`**
  (**`_emit`**, **`info`**, **`warn`**, **`error`**), **`_Param`**, **`_Pub`** (**`publish`**),
  **`FakeNode`** (**`get_logger`**, **`get_clock`**, **`get_parameter`**,
  **`create_publisher`**, **`create_subscription`**, **`create_timer`**), **`install_stubs`**
  (**`mod`**), **`_fake_sleep`**, **`load_params`**, and the `FakeRobot` methods (all except the
  two new ones below and `__init__`): **`odom_msg`**, **`scan_msg`**, **`robot_pose_msg`**, **`joint_msg`**, **`pose_msg`**,
  **`contacts_msg`**, **`feed`**, **`_grasp_midpoint`**, **`_capture`**, **`span_deviation`**,
  **`_carry`**, **`_object_caps_base`**, **`_fixture_boxes_base`**, **`_sweep`**,
  **`on_publish`**, **`grasp_state_msg`**. There is no `raise_onto_tables`.

What differs:
- **`world_wall_faces()`** (nested **`box`**) - reads `perceive.sdf`.
- **`FakeRobot`** - **`__init__`** adds `occluded` (outline points of the object being measured
  that the arms hid) and `sensing` (the object the node is measuring now).
  - **`targets_msg()`** - one camera frame: the arms' fine capsules from the current joint
    states; for each object its true centre and axis in the base frame, `vision.outline_points()`
    of the solid, each point projected with `CAMERA.to_pixel()`. A point outside the frame marks
    the blob clipped and is dropped; within 3 px of the edge it marks it clipped; a point whose
    sight line passes inside an arm capsule is hidden (counted in `occluded` if that object is
    being sensed). Under six points is `found: False`; otherwise `vision.fit()` with the clipped
    flag. Published as JSON `{'stamp': SIM_T, 'objects': ...}`, the format `perception_node`
    publishes.
  - **`publish_targets()`** - hands one frame to every `/targets` subscription.
- **`world_objects()`** - the objects as `perceive.sdf` places them.
- **`load_block(path, block)`** - `load_params()` for another node's block of the same YAML: it
  copies the file from that block onward to a temporary file with the block renamed `task_node:`
  (the only file any harness writes, in the system temp directory).
- **`run()`** - `task.yaml`; `CAMERA` (a module global) from the `perception_node` block; the
  objects from the world file (a lying body's axis is spawn yaw - 90 deg; one with roll under 0.1
  is standing, axis vertical). Nested **`reachable7`**, **`spy_move`**, **`spy_yaw`** and
  **`on_pub`** as reorient's, plus **`spy_sense(name, after, camera='near')`**: "THE CAMERA RUNS
  WHILE THE NODE WAITS" - it sets `sensing`, publishes `sense_frames + 1` frames at 15 Hz of
  simulated time with the arms wherever the node has put them, then calls the real `sense()`. It
  runs `before_cycles()` (the survey) and records what it saw, then `cycle()` per object and
  `return_home()`.
- **`main()`** - one run.
- **`evaluate(...)`** (nested **`check`**) - adds, to reorient's checks: the survey saw every object;
  no outline point of the object being measured was hidden behind an arm, "the node looks with
  the arms out of the way"; the standing bottle never moved and the node logged `[bottle] already
  UPRIGHT`, decided from what it saw; the two-hand, phase and let-go checks for the lying objects
  only; grasp frames for exactly the two lying objects; and at least three `PERCEPTION CHECK`
  lines, all `accurate`.

#### `render.py` - a ray-caster for rendered-image tests

Test-only, NumPy (imported at module level, so the tests import it only after checking NumPy and
OpenCV exist). "It exists so the whole perception path - colour threshold, contour, silhouette fit
- can be run on an IMAGE offline, not only on geometry." The objects are the exact solids (capped
cylinders, boxes) in the models' colours, lit by a sun and an ambient term over a grey floor, and
the robot's arms can be drawn in. Each pixel's ray is the same pinhole ray `vision.CameraModel.ray`
uses, "so the image and the measurement agree on the camera by construction; what this checks is
everything BETWEEN them". Used by `test_perceive.py` and `test_navigate.py` (byte-identical copy).

Key constants: `FLOOR_RGB = (0.85, 0.85, 0.85)`, `ARM_RGB = (0.42, 0.45, 0.50)`, `SUN` the unit
vector of (-0.4, 0.2, -0.9), `AMBIENT = 0.35`.
- **`_rays(camera)`** - one unit ray per pixel in the base frame: camera-frame direction
  `(1, -(u - cu)/fx, -(v - cv)/fy)` rotated by the camera pitch.
- **`_frame(axis_angle, upright)`** - an object's three axes: the long axis first (vertical if
  upright, horizontal at `axis_angle` if lying).
- **`_hit_box(o, d, centre, frame, half)`** - slab intersection in the box's own frame; returns
  the ray distance (inf on a miss) and the world normal of the face hit.
- **`_hit_cylinder(o, d, centre, frame, half_len, r)`** - a capped cylinder along `frame[0]`: the
  side from the quadratic, the caps from the two planes, nearest wins; distance and normal.
- **`render(camera, objects, arms=())`** - the RGB `uint8` image: the floor plane at
  `max(AMBIENT, -SUN_z)`; each object (`centre, axis_angle, upright, length, half_width, round,
  rgb`) Lambert-shaded, `AMBIENT + (1 - AMBIENT) max(0, -n . SUN)`, nearest surface wins; each arm
  capsule `(p0, p1, r)` drawn as a flat grey capped cylinder.

### navigate-7dof: `src/navigate_behavior/test/`

#### `test_navigate.py` - the section D offline suite

Offline validation of the whole job in a 5 m room: room localisation, the two cameras' ranges, the
approach geometry, routes, the drive law, the world, and - carried over from perceive - the
seeing and the one-robot checks. 42 checks, about 66 s here, most of it the harness it runs; four
need NumPy and OpenCV. Its docstring lists what has to be true for the run to work, ending "And
the headless harness runs the real node, first scan to last, in three different rooms." The
runner is perceive's.

Key constants: as perceive's, plus `MAST`, the mast camera,
`CameraModel.from_fov((-0.075, 0.0, 0.42), 0.2618, 1.204, 640, 480)` (15 deg down). From
`navigation.py`, which the tests read rather than restate: `FAR_MIN` 1.0 m and `FAR_MAX` 2.4 m
(the mast camera's trusted range), `NEAR_MAX` 0.45 m and `NEAR_STANDING_MAX` 0.35 m (the
workspace camera's), `LOOK_REACH` 1.15 m, `STAGE_REACH` 0.42 m, `REACH` 0.30 m, `BASE_RADIUS`
0.1775 m, `ARM_RADIUS` 0.26 m, `OBJECT_CLEAR` 0.10 m, `WALL_CLEAR` 0.12 m.

Helpers:
- **`_src`, `_node_src`, `_cfg_block`, `_world_objects`, `_param_reader`, `_hsv`** - the same code
  as perceive's (with `navigate_behavior` and `navigate.sdf`).
- **`_xacro_props()`** - every `<xacro:property>` of `robot.urdf.xacro`, so `${name}` values in
  the sensors file can be resolved.
- **`_room()`** - `room_ref.Room` from the config's `room: [x_min, x_max, y_min, y_max]`.
- **`_world_obstacles()`** - the world's objects as the route planner sees them
  (`navigation.footprint`, lying or standing).
- **`_park(name)`** - the approach the node would choose from the scan point
  (`navigation.plan_approach`); asserts there is one.
- **`_plan(name)`** - the shared stand-up planned as the node plans it **at the park pose it
  drives to**, with the other objects and the four room walls in the world; it asserts that the
  park pose puts the object 0.30 m dead ahead with its axis exactly across. Nested **`base(wx,
  wy)`** transforms world into the parked base frame.
- **`_whole(cam, name, r, bdeg, adeg, up, v_max=None, arms=None)`** - True if all 16 outline
  points of an object at range `r`, bearing `bdeg` and axis `adeg` project inside the frame with 3
  px to spare, above `v_max - 3`, and with no sight line blocked by an arm.

Tests with the same code as perceive's (each described there; here they run on navigate's own
files):
- **`test_camera_projection_inverts`** - the workspace camera's projection inverts.
- **`test_perception_recovers_every_pose_from_its_true_silhouette`** - the silhouette round trip
  near the robot.
- **`test_a_standing_bottle_is_not_read_as_lying`** - the fault behind perceive's crash, pinned.
- **`test_the_image_pipeline_finds_every_object`** - `detect()` on rendered workspace-camera
  images. Needs NumPy and OpenCV.
- **`test_the_colour_windows_contain_the_models_and_exclude_the_robot`** - each colour window
  holds its object lit and shaded, and no robot colour.
- **`test_the_perception_node_loads_every_key_it_uses`** - the `KeyError` crash, as a test.
- **`test_one_bad_frame_does_not_kill_perception`** - the image callback is guarded.
- **`test_the_parked_arms_hide_the_view_and_the_look_pose_does_not`** - why the arms move to
  look (nested **`worst`**).
- **`test_the_look_move_is_clear`** - parked to the look pose, checked along the joint-space line.
- **`test_stale_or_clipped_detections_are_refused`** - only fresh, whole detections, taken in the
  look pose.
- **`test_the_axis_gate_is_the_stand_up_envelope`** - `max_axis_dev_deg` is 20 and a turning base
  cannot change the axis angle (navigate's base drives round instead, so it parks square).
- **`test_the_node_assigns_every_attribute_it_reads`** - the attribute audit.
- **`test_the_object_list_agrees_everywhere`** - one object set in config, world, launch and
  suction joints, and ground truth on every model.
- **`test_every_gripper_command_is_as_wide_as_the_controller`** - gripper publish width.
- **`test_the_arms_load_already_parked`** - the startup windmill guard.

Tests of its own, or changed for this section, in file order:
- **`test_the_cameras_are_the_urdf`** - for both cameras (`workspace_cam_joint` / `workspace_cam`
  and `camera_joint` / `camera`, config keys with and without `far_`) the config's pose, pitch,
  field of view and image size equal the URDF (nested **`val(v)`** resolves `${property}`), each
  topic is as named and bridged, the suite's `CAMERA` and `MAST` equal the config ("the harness
  and the tests use the same numbers"), and `far_camera: true`.
- **`test_shared_files_match_the_manifest`** - groups `all`, `flip` and `sense`, as perceive's.
- **`test_the_stand_up_is_the_shared_one`** - as perceive's, with `ok = self.stand_up(`.
- **`test_every_wait_is_on_simulation_time`** - perceive's list plus `sense_all` and `drive_to`.
- **`test_the_config_holds_no_object_positions`** - as perceive's, and not even a `look_azimuth`:
  "Where an object is, how it lies, even which way to look for it: the scan says."
- **`test_the_world_spreads_the_objects_out`** - "The job as asked": every object 1.3-2.1 m
  (`FAR_MIN + 0.3` to `FAR_MAX - 0.3`) from the scan point, at least 1 m from every wall, at
  least 2 m from each other, and exactly two lying.
- **`test_the_fixtures_are_the_world`** - the config's fixtures (`wall_n`, `wall_s`, `wall_e`,
  `wall_w`) equal `navigate.sdf`'s boxes by name.
- **`test_the_room_is_the_world`** - the config's `room` is the inner FACES of the four walls "not
  their centres: the ten-millimetre mistake the fixed-base sections once made with their L"
  (nested **`box(name)`**); the walls are over 0.1 m taller than `lidar_z` and every object is
  below it.
- **`test_every_sensor_the_nodes_subscribe_to_is_bridged`** - perceive's list plus `/camera`,
  `/camera_info` and `/cmd_vel`, and the robot's pose as `navigate_bimanual`.
- **`test_the_stand_up_plans_for_every_lying_object_in_this_world`** - perceive's assertions (bodies
  4 mm, other objects 20 mm, walls 10 mm along the path), at every park pose the node drives to.
- **`test_the_room_fix_finds_the_pose_anywhere_in_the_room`** - 120 random poses (seed 3) within
  +/-2.1 m at any heading, a prior 8 cm and 8 deg out, 3 mm of range noise: `pose_in_room()`
  within 2 mm and 0.1 deg. (The README quotes the results as within 1 mm and 0.02 deg.)
- **`test_the_room_fix_ignores_clutter_and_refuses_what_it_cannot_place`** - two clutter segments
  at LiDAR height are dropped, not fitted (fix within 2 mm); a scan with only the east and west
  walls - one coordinate unknown - gives no pose, rejected as `parallel`, "rather than half of
  one" (the room version of E18).
- **`test_the_mast_camera_measures_across_the_room`** - every object at 1.0-2.4 m, bearings -20/0/20
  deg, lying at four axes or standing, through `MAST`: whole and above row 327, the state right,
  position within 15 mm per metre and 5 mm out to 1.6 m, axis within max(4, 3.5 r) deg - the
  limits the node's mast perception check allows.
- **`test_the_camera_ranges_are_what_the_approach_uses`** - "WHY THE APPROACH HAS A BLIND LEG,
  measured", arms in the look pose: the mast camera sees every object whole at `FAR_MIN` at every
  bearing and axis tried, and not at `FAR_MIN - 0.2` ("then FAR_MIN is too cautious"); the
  workspace camera sees a lying object whole at `NEAR_MAX` and a standing one at
  `NEAR_STANDING_MAX`, and not 0.1 m / 0.07 m further; and `REACH < STAGE_REACH <= NEAR_MAX -
  0.02`, `FAR_MIN + 0.1 <= LOOK_REACH <= FAR_MAX`, `NEAR_MAX < FAR_MIN` - the blind stretch is
  real (STORY §14, README).
- **`test_the_look_pose_clears_the_mast_camera_above_far_v_max`** - the cut-off row
  `far_v_max` (330) is where the look-pose arms begin: no ray in rows 0-330 meets an arm, a ray
  10 rows lower does, and the parked arms block the middle of the view (row 150) - "why the scan
  looks with the arms out". Nested **`blocked(ql, qr, v, step=4)`** casts every fourth pixel of
  row `v` 3 m out against both arms.
- **`test_the_image_pipeline_finds_objects_across_the_room`** - the whole path on mast-camera
  images: five cases at 1.05-2.0 m rendered with the look-pose arms, through `detect()` with the
  far minimum area and the arm band; found whole, the state right, within 10 mm. Needs NumPy and
  OpenCV.
- **`test_an_object_partly_behind_another_is_refused_and_the_front_one_kept`** - a standing box
  at 1.90 m half behind a standing bottle at 1.20 m: the box's blob is found but refused as
  clipped with `behind == ['bottle']`, and the bottle is kept, within 10 mm. Guards the fault
  offline running found: a box half hidden behind the bottle fitted to a pose 288 mm from the
  truth (STORY §14). Needs NumPy and OpenCV.
- **`test_a_blob_into_the_arm_band_is_clipped`** - a synthetic image with a can-blue rectangle:
  reaching below row 330 it is clipped, above it it is not ("an arm cuts it short without
  touching the edge"). Needs NumPy and OpenCV.
- **`test_the_parked_arms_are_inside_the_base_below_object_height`** - "THE FOOTPRINT THE ROUTES
  USE": every part of the parked arms below 0.30 m (above the tallest object) lies inside
  `BASE_RADIUS`, and their whole reach inside `ARM_RADIUS`.
- **`test_a_park_pose_puts_the_object_where_the_stand_up_was_verified`** - 200 random objects
  (seed 5), both sides: each approach pose puts the object at (`REACH`, 0) in the base frame with
  its axis across, and `park_error()` reads zero. The stand-up is verified only there (STORY §14:
  "The goal is inherited").
- **`test_routes_keep_clear_and_go_round`** - 60 random start and goal pairs (seed 11) in the
  world: every clear pair has a route, the base edge stays `OBJECT_CLEAR` from objects and the
  parked arms `WALL_CLEAR` from walls, at least three routes had to go round something ("the test
  proves nothing" otherwise), and a goal 0.1 m from the bottle has no route.
- **`test_every_lying_object_in_this_world_can_be_approached`** - each lying object has a look
  point, and its park, staging and look poses are clear of everything else, the park exactly
  `REACH` from it.
- **`test_the_drive_law_arrives_without_overshooting`** - `drive_command()` simulated on a
  differential base at 20 Hz from six starts (0.04-1.23 m, off-line and turned, one in reverse):
  never over 0.15 m/s, never past the goal by 2 mm, and within 3 mm plus 5 % of the lateral offset.
- **`test_the_scan_sees_the_whole_room`** - with `scan_headings` (8) and the mast camera's field,
  half the heading spacing plus the widest object's half-angle at `FAR_MIN` fits inside half the
  field with 3 deg to spare, and every world object lies within half a spacing of some heading.
- **`test_the_base_only_drives_with_the_arms_parked`** - read from the source: `cycle()` and
  `return_home()` call `travel_pose()` before `go_to(`, and `observe()` / `observe_all()` end by
  moving back to the parked pose.
- **`test_the_backup_clears_the_object_before_any_turn`** - `REACH + backup - half_width -
  ARM_RADIUS` at least 0.10 m (0.345 m with `backup` 0.35 m): turning next to a just-stood object
  would sweep the parked hands past it.
- **`test_the_headless_harness_passes`** - runs `harness.py` (three rooms); fails on a non-zero
  exit or any `[FAIL]`.

#### `harness.py` - the section D headless harness: a base that drives, two cameras, three rooms

The real navigate `TaskNode` - scan, drive, look, park, stand up, back up, rescan, home - against
a fake robot that drives on wrong odometry and two fake cameras, in three rooms. 55 + 55 + 56 =
166 checks, about 56 s here. Its docstring: "It answers one question: does the code do what it
thinks it does, the whole run from the first scan to the final one? Anything about contact
dynamics or wheel slip in earnest still needs Gazebo."

**What the fake models, beyond reorient's:**
- **A base that really drives.** `/cmd_vel` is held until the next command, "as DiffDrive holds
  it", and every simulated sleep moves the base on by that time (`advance`, 10 ms steps).
- **Odometry that is wrong the way wheels are**: 3 % more turn than happened
  (`ODOM_TURN_ERR`), 2 % less distance (`ODOM_DIST_ERR`), and 4 mm of sideways creep per radian
  turned in place (`TURN_CREEP`). "These are gentler than that [29 deg of heading error measured
  over a real run] and still far past what the park can absorb, so a node that trusted odometry
  would miss." Over the three rooms it ends 146, 128 and 231 mm out after 7.3, 5.1 and 9.1 m.
- **A room scan**: `room_ref.synth_scan()` of the four walls whose faces are read from the world
  file (`room_from_world()`), from the true pose - "not from the config the node reads".
- **Two cameras** (`near`, the workspace camera, on `/targets`; `far`, the mast camera, on
  `/targets_far`), both built from the perception config. A point behind an arm is silently
  missing from the blob; a point behind another object, or a blob touching the frame edge or (mast
  camera) reaching below `far_v_max`, marks the blob clipped; a blob under the camera's minimum
  area is not found. If a blob with arm-hidden points is still handed over as whole, that is
  counted in `occluded` and the harness fails on it.
- **The record of the drive**: the closest the base edge came to every object, the closest the
  parked arms came to a wall, every phase in which the base moved with the arms out of parked,
  and the path travelled.
- **Three rooms** (`LAYOUTS`): the world file (bottle standing, can and box lying); the can near
  the north wall and the box on the west side, so "the side nearer the robot is too near it and
  the approach must go round"; and the box behind the standing bottle from the scan point,
  expected to log `scanning again from the side` - "each section was correct alone... That is why
  the harness runs three rooms and not one" (STORY §14).

**What it does not model** (README, "Not modelled offline"): real wheel slip under acceleration,
Gazebo's lighting on the mast camera at 2 m, LiDAR noise, the contact physics of the grasp - and,
as in every harness, no image (the cameras publish fitted silhouettes), no gravity and no
controller lag.

Key constants: `WORLD_SDF`, `ROOM`, `CAMERAS`, `FAR_V_MAX` (330 from the config), `FAR_MIN_AREA`
(120 px), `NEAR_MIN_AREA` (250 px), the three odometry errors above, `ROBOT` (the fake the clock
moves), `LAYOUTS`.

- **Same code as perceive's harness**, with `navigate_behavior` (documented there and under
  reorient): **`_ns`** (**`M`**, **`M.__init__`**), **`_Vec`**, **`_Quat`**, **`_Pose`**,
  **`_Twist`**, **`_Logger`** (**`_emit`**, **`info`**, **`warn`**, **`error`**), **`_Param`**,
  **`_Pub`** (**`publish`**), **`FakeNode`** (**`get_logger`**, **`get_clock`**,
  **`get_parameter`**, **`create_publisher`**, **`create_subscription`**, **`create_timer`**),
  **`install_stubs`** (**`mod`**), **`load_params`**, **`load_block`**, and the `FakeRobot`
  methods **`robot_pose_msg`**, **`joint_msg`**, **`pose_msg`**, **`contacts_msg`**, **`feed`**
  (robot `navigate_bimanual`), **`_grasp_midpoint`**, **`_capture`**, **`span_deviation`**,
  **`_carry`**, **`_object_caps_base`**, **`_fixture_boxes_base`**, **`grasp_state_msg`**.

What differs:
- **`_fake_sleep(s=0.0, ...)`** - advances `SIM_T` and also calls `ROBOT[0].advance(dt)`, so the
  base moves while the node waits.
- **`room_from_world()`** - `room_ref.Room` from the inner faces of `wall_w`, `wall_e`, `wall_s`,
  `wall_n` in `navigate.sdf`.
- **`FakeRobot`**:
  - **`__init__(objects, fixtures=None)`** - adds the held velocity, the odometry pose, the path,
    the base and wall records, `moved_unparked`, the scan cache, `occluded`, `sensing`.
  - **`odom_msg()`** - "What the WHEELS say - not where the base is."
  - **`scan_msg()`** - the room from the true pose, a new message only when the base moved.
  - **`arms_parked()`** - every arm joint at its travel angle (1e-6 rad).
  - **`advance(dt)`** - integrates the held velocity: true pose by the midpoint heading, with the
    creep when turning in place, odometry with its errors; records motion with the arms unparked,
    the path and the clearances, then feeds the node.
  - **`footprints()`** - every object not held, as a `navigation.footprint` from the fake's truth.
  - **`_track_clearance()`** - the base edge (`BASE_RADIUS`) to each footprint, and the parked
    arms' reach (`ARM_RADIUS`) to the nearest wall; keeps the closest of each.
  - **`targets_msg(camera='near')`** - one frame of one camera, as described above, fitted with
    `vision.fit()`; area from the convex hull of the visible pixels.
  - **`publish_targets(camera='near')`** - to `/targets` or `/targets_far`.
  - **`_sweep(msg)`** - as reorient's, with a fourth category: the object being worked on,
    outside steps 2/9-8/9 (while the arms go to and from the look pose at the staging and park
    poses), is `looked at` and measured against the whole arm.
  - **`on_publish(topic, msg)`** - as reorient's, except that `/cmd_vel` only stores the velocity:
    "the clock moves the base".
- **`world_objects()`** - the objects as `navigate.sdf` places them.
- **`run(layout=None)`** - `task.yaml`; both cameras, `far_v_max` and the minimum areas from the
  perception block; the objects from `layout` or the world file, their start recorded; the fake
  parked; the real node. Nested:
  - **`reachable7`**, **`spy_move`**, **`on_pub`** - as reorient's; **`spy_yaw`** reads the two
    angles at positions 1 and 2.
  - **`frames(camera)`** - `sense_frames + 1` frames of one camera at 15 Hz simulated, through
    `_fake_sleep`, "taken with the arms wherever the node has put them and the base wherever it
    is".
  - **`spy_sense(name, after, camera='near')`**, **`spy_sense_all(after, camera='near')`** -
    publish frames, then call the real `sense()` / `sense_all()`.
  - **`spy_run_cycle(n)`** - marks the object being worked on around the real `run_cycle()`.
  It then runs what `run()` does: `travel_pose()`, `before_cycles()`, `cycles()` (scan to scan)
  and `return_home()`.
- **`main()`** - every room, or only those given as digits on the command line (`harness.py 3`);
  the node log is printed for room 1, or for every room with `-v`; the failures are listed at the
  end.
- **`evaluate(node, robot, results, label, fails, show_log=True, expect=())`** (nested **`check`**)
  - **the job**: every expected line was logged; the first scan found every object in the right
    state and nothing `NOT FOUND`; a later scan saw all three standing and the node logged `ALL
    STANDING`; it stood up exactly the lying objects, each once; the standing object never moved;
    each lying one now stands where it lay (tilt under 3 deg, height within 5 mm, moved at most 30
    mm); it ended within 20 mm and 1 deg of where it started;
  - **driving**: the base edge never within 30 mm of an object, the parked arms never within 50
    mm of a wall, the base never moved with the arms out, each lying object TRULY parked (from the
    node's ground-truth `park_report`) within 10 mm of reach, 10 mm of the centreline and 5 deg of
    square; odometry wrong by over 20 mm by the end, "so every arrival above came from the wall
    fix, not from the wheels"; over 3 m driven;
  - **seeing**: no detection handed over with hidden outline; both cameras used; for each lying
    object the log shows `MAST camera sees it whole`, `NEITHER camera` and `WORKSPACE camera takes
    over` - the camera handover; at least six `PERCEPTION CHECK` lines, all `accurate`; every
    `LOCALISATION CHECK` accurate;
  - **the stand-up, as the other sections hold it**: reorient's checks - IK, welds, yaw, grasp
    frames (for exactly the lying objects), `PLAN MISS`, no handover line, two hands through
    4/9-8/9, let go upright, joint jumps, swept clearances, fixtures, the way home, and no
    `ERROR`, `***` or `WARN` line.

#### `render.py` - identical to perceive's

Byte-identical to `perceive-7dof/src/perceive_behavior/test/render.py` (md5
`2198419b62d48547d02f8820f3a49c7e` for both), documented above under perceive. Defs: `_rays`,
`_frame`, `_hit_box`, `_hit_cylinder`, `render`.

### How to run everything

Each suite and harness is a plain script: no ROS, no Gazebo, no pytest. Run each from its
package directory (the paths inside are relative to the file, except `crosscheck.py`, which is
relative to the working directory).

```bash
# section B, reorient - its suite does NOT run the harness, so run both
cd ~/Desktop/project/reorient-7dof/src/reorient_behavior
python3 test/test_flip.py && python3 test/harness.py

# section A, pick-place - the suite runs the harness itself; crosscheck must run from here
cd ~/Desktop/project/pick-place-7dof/src/pnp_behavior
python3 test/test_task.py && python3 test/harness.py && python3 crosscheck.py

# section C, perceive
cd ~/Desktop/project/perceive-7dof/src/perceive_behavior
python3 test/test_perceive.py && python3 test/harness.py

# section D, navigate
cd ~/Desktop/project/navigate-7dof/src/navigate_behavior
python3 test/test_navigate.py && python3 test/harness.py     # all three rooms
python3 test/harness.py 3 -v                                # room 3 only, with the node log

# after touching a shared file: the four manifests must still be one file
cd ~/Desktop/project
md5 reorient-7dof/SHARED_FILES.sha256 pick-place-7dof/SHARED_FILES.sha256 \
    perceive-7dof/SHARED_FILES.sha256 navigate-7dof/SHARED_FILES.sha256   # md5sum on Linux
```

A suite prints `PASS name` or `FAIL name: message` per test and exits 1 on any failure; a
harness prints `[ok ]` or `[FAIL]` per check and `RESULT: N failure(s)`. Because each suite only
checks its own copies of the shared files, a change to a shared file is verified by running every
section in that file's group, not just the one edited.

Measured for this guide (macOS, Python 3.14, no NumPy or OpenCV):

| command | checks | time |
|---|---|---|
| reorient `test_flip.py` | 56 | 13 s |
| reorient `harness.py` | 31 (floor) + 33 (tables) | 14 s |
| pick-place `test_task.py` | 77, harness included | 52 s |
| pick-place `harness.py` | 44 | 8 s |
| pick-place `crosscheck.py` | 43 entries | 6 s |
| perceive `test_perceive.py` | 26, harness included | 16 s |
| perceive `harness.py` | 38 | 9 s |
| navigate `test_navigate.py` | 42, harness included | 66 s |
| navigate `harness.py` | 55 + 55 + 56 | 56 s |

Everything takes about 4 minutes in sequence; the four suites plus reorient's harness and the
crosscheck, which cover the same ground, about 3 minutes.

**Dependencies.** The suites and harnesses need only the Python standard library.
`arm_commander.py` imports `builtin_interfaces`, so outside ROS it can be imported only inside a
harness (whose stubs provide it); the suites read it as text instead. NumPy and OpenCV are needed
by five tests, all of which call `render.py` or `detect()` on an image: perceive's
`test_the_image_pipeline_finds_every_object`, and navigate's copy of it plus
`test_the_image_pipeline_finds_objects_across_the_room`,
`test_an_object_partly_behind_another_is_refused_and_the_front_one_kept` and
`test_a_blob_into_the_arm_band_is_clipped`. Without them each prints `(skipped: no numpy/cv2
here - it runs where ROS is installed)` and returns - and because the skip is a plain `return`,
the runner counts it as `PASS`. The counts above include them. The tests note that both
libraries are there under ROS, so run the perceive and navigate suites there before trusting the
image path.

**Then Gazebo.** Each README gives the run: `rm -rf build install log` (Gazebo loads from
`install/`, and a stale tree runs silently, E30), `colcon build --symlink-install`,
`source install/setup.bash`, `QT_QPA_PLATFORM=xcb ros2 launch <pkg>_gazebo <name>.launch.py`, and
the lines to read in the log in order (`LOCALISATION CHECK`, `ARMS SETTLED`, `CENTRING`,
`GRIP CHECK`, `PERCEPTION CHECK`, `PARK CHECK`, the stand checks, the verify table).

### Mutation testing

The project checks that its checks can fail by breaking the thing each one watches and
confirming it fires. The rule came from four checks that could not fail, each of which reported
success on a run that had already failed (STORY §3): `check_handover` measured an object welded
to the other hand, `BIMANUAL CHECK` counted contacts the weld had blinded, `REGRASP HELD` compared
slip against a reference just re-captured, and a harness check compared a measurement with itself
through a dict key that did not exist. "A check that cannot fail is worse than no check, because
it manufactures confidence. Every guard added since has been broken on purpose to confirm it
fires." (STORY §3; §4 lesson 2: "Break every guard on purpose.") For the fixed-base sections it was done
by hand, and the record is in the design notes and READMEs. Navigate's mutations are scripted,
in `navigate-7dof/src/navigate_behavior/test/mutate.py`, so they can be run again.

**Faults deliberately introduced, and what caught them:**
- **The four bugs the harness was built for**, re-introduced one at a time
  (SESSION/SESSION2_HANDOVER.txt): a 148 deg yaw (`IKError: wrist centre 0.388 m beyond reach
  0.320`), the weld left attached (`no object left welded at the end`), a string passed as `dt`
  (`TypeError`), an attribute never assigned (`AttributeError: no attribute 'place_drop'`).
- **Reorient, 27 September, round 1** (DESIGN_7DOF.md §4): the wall constants back at 0.46
  (`LOCALISATION` -10/-10 mm, `CENTRING` 7.1 mm), the one-handed set-down (the right hand moved
  186 mm relative to the left), the fingers opened before the settle (let go 10 mm up). "The
  suite's new guards were broken the same way."
- **Reorient, 27 September, round 2**: wrapped joint steps, a wall-clock deadline, a sideways
  back-out at floor height, the blind jump home ("the harness then sees a 153 deg joint jump"),
  an unpinned plan, no settle at the hover.
- **Reorient, 28 September**: no slide-off before the wrists turn, the clutter climb measured
  from the floor, the flip station ignoring the surface, bottles modelled as capsules again, the
  node ignoring `surface_z` ("the harness sees the object never set down on its table").
- **Pick-place, 28 September** (README): the box curl ungated, no settle at the hover, opening
  fully at the release, a wall-clock wait, no fixtures given to the planner, the rise computed
  wrongly, a stale shelf height in the config, the planned trip home removed.
- **E19 in pick-place** (ERROR_CATALOGUE, corrections): with the old y-sort restored in
  `_stations()`, `test_the_arms_never_swap_ends` reports a 169.9 mm jump, "the same signature
  section B produced".
- **A guard that failed its own negative test** (SESSION2_HANDOVER): a divergence check asserted
  `'RIDGE_W' in mine`, which still passed with the property renamed away because references to it
  kept the string present - "A substring test where a declaration test was needed. Found by
  negative-testing." The same lesson is written into `test_the_curl_is_disabled_for_flat_sided_objects`,
  which checks the `_as_bool(` call site rather than the helper's existence.

**Navigate: `test/mutate.py`.** Each mutation is applied to a scratch copy of the source,
never to the tree, and the named check must then fail. `python3 test/mutate.py` runs them all,
in a few minutes; `python3 test/mutate.py M1 M4` runs just those.

| mutation | what is broken | caught by |
|---|---|---|
| M1 | steer by odometry, not the wall fix | harness: arrivals miss, the rescan does not see all three standing |
| M2 | scan with the arms parked | harness: 330 outline points hidden behind the arms |
| M3 | no arm band on the mast camera (`far_v_max` 479) | `test_the_look_pose_clears_the_mast_camera_above_far_v_max` |
| M4 | no vantage points | harness, third room: the hidden box is never found |
| M5 | accept any park (`park_tol` 1.0) | **not caught, and harmless**: the first park is already within a few mm |
| M5b | never drive the last leg to the park | harness: the stand-up is refused, the job not done |
| M6 | no slow-down in the drive law | `test_the_drive_law_arrives_without_overshooting` (3.8 mm past the goal) |
| M7 | routes ignore objects | `test_routes_keep_clear_and_go_round` |
| M8 | the room at the wall centres, not the faces | harness: the first scan finds nothing |
| M9 | back up only 0.05 m | `test_the_backup_clears_the_object_before_any_turn` |
| M10 | stage at 0.52 m, past the workspace view | `test_the_camera_ranges_are_what_the_approach_uses` |
| D1 | no arm band in `detect()` (needs OpenCV) | `test_a_blob_into_the_arm_band_is_clipped` |
| D2 | no "behind" rule in `detect()` (needs OpenCV) | `test_an_object_partly_behind_another_is_refused_and_the_front_one_kept` |

Three of these were first MISSED, and each miss improved a test:
- M6 hid behind goal distances that happened to be whole multiples of the step, so the drive
  test was sharpened.
- M3 and M10 turned out to be caught by unit tests that the first mutation run had not called.

#### `navigate-7dof/src/navigate_behavior/test/mutate.py` - the mutations, scripted

- **`MUTS`** (the list) - one entry per mutation: a name, the file, the exact source text to
  replace, what replaces it, and the check that must then fail. The mutations are either the
  harness, a room number to run it in, or `test_navigate.py:<test>`. An entry whose target text
  has changed stops with an assertion saying so, instead of silently mutating nothing.
- **`has_cv()`** - whether NumPy and OpenCV import. The D1/D2 image-pipeline mutations are skipped
  without them, and say so.
- **`main()`** - for each selected mutation:
  1. copy `src/` to a fresh temporary directory (without caches and build trees);
  2. apply the one replacement;
  3. run the named check in the copy;
  4. print `CAUGHT` or `MISSED` with the first failing line;
  5. delete the copy.

  The source tree is never touched.

**Navigate: an adversarial fake as well as a list of mutations.** The navigate section's record
(STORY §14, README) is of a harness built so that the node cannot pass by a shortcut. Its
odometry is wrong on purpose (3 % on turns, 2 % on distance, sideways creep), and the harness
asserts it ended over 20 mm wrong, "so every arrival above came from the wall fix, not from the
wheels": it ends 128-231 mm out, yet every arrival is within 1 mm by the wall fix and every
true park, from ground truth, within 1.2 mm of reach, 2.4 mm of the centreline and 0.6 deg of
square (README). The walls it scans come from the world file, not the config. Its second room
forces a route round an object near a wall; its third hides the box behind the bottle, and the
check `this room makes it: "scanning again from the side"` fails unless the rescan path runs.
Running the real node through those rooms found three faults no single section had shown (STORY
§14): an object not yet seen crashed the shared stand-up (its world model was empty and the
clearance report took a minimum over it - perceive would have crashed the same way), a box half
hidden behind the bottle was measured anyway (288 mm from the truth; now refused by `detect()`
and guarded by `test_an_object_partly_behind_another_is_refused_and_the_front_one_kept`), and a
hidden object stayed hidden (now a rescan from 0.8 m to the side).

**Checks written to prove they can fail.** Many tests carry a second assertion whose only job is
to show the first is not vacuous:
- `test_the_seventh_axis_is_necessary_and_so_is_the_thinner_forearm` removes each change and
  requires the cycle to fail; `test_the_flip_is_impossible_at_4_and_5_dof_and_solvable_at_6`
  requires the reduced arms to fail; `test_the_solver_can_reach_the_parked_pose` requires the
  first shoulder solution alone to fail.
- `test_slip_is_measured_in_a_frame_that_rotates_with_the_object` requires a real 12 mm shift to
  read 12 mm; `test_the_curl_is_disabled_for_flat_sided_objects` requires a flat face to be bitten
  over 10 mm, "or this test is no longer demonstrating why".
- The arity checks require the key calls to be found, and the gripper-width check at least one
  publish ("this test cannot detect anything" otherwise).
- `test_the_parked_arms_hide_the_view_and_the_look_pose_does_not` requires the parked arms to
  block; `test_the_camera_ranges_are_what_the_approach_uses` requires each camera NOT to see
  whole just outside its range; `test_the_look_pose_clears_the_mast_camera_above_far_v_max`
  requires the rows below the cut-off to be blocked; `test_routes_keep_clear_and_go_round`
  requires at least three detours.
- In the harnesses: a grasp frame recorded for every object, every fixture swept, the way home
  checked, both cameras used, the odometry wrong, over 3 m driven - and `_capture()` asserts the
  object has a configured axis rather than falling back to the measurement.

Two practical notes from the record: "assert the OUTCOME (the test count went up), not the
edit" - written after patch edits that never landed went unnoticed twice (SESSION2_HANDOVER; E22
is the same habit, `str.replace` "reports nothing when it matches nothing"); and clear `__pycache__` after
restoring a broken file, because "a stale __pycache__ made a restored file look broken and
briefly suggested a negative test had corrupted something" (SESSION2_HANDOVER).

---

## Part 9 — Working on the project

### 9.1 The one-robot rule

The four 7-DOF sections are one robot. The files that make them so are shared **byte for byte**,
in three groups. Every section root holds the same `SHARED_FILES.sha256`, and each section's suite
fails if its copy of a file in one of its groups differs from the listed hash.

| group | files | sections | source of truth |
|---|---|---|---|
| `all` | `ik.py`, `collision.py`, `arm_commander.py`, `wall_ref.py`, `motion.py`, `node_base.py` | all four | `reorient-7dof/src/reorient_behavior/reorient_behavior/` |
| `flip` | `choreography.py`, `flip_task.py`, `verify_node.py` | reorient, perceive, navigate | the same |
| `sense` | `vision.py`, `detect.py`, `looking.py`, `perception_node.py`, `sense_task.py` | perceive, navigate | `perceive-7dof/src/perceive_behavior/perceive_behavior/` |

**To change a shared file:**
1. Edit it in its source-of-truth folder, and only there.
2. Copy it to every section in its group.
3. Run `python3 update_shared_manifest.py` from the project folder. It refuses to write while any
   copy differs.
4. Run every affected section's suite and harness.
5. For a change meant to leave behaviour alone, compare each section's harness output **byte for
   byte** with the output before the change. That is how every shared-file refactor so far was
   proven harmless.

**Why the rule exists (STORY §12).** pick-place-7dof began as a copy of reorient's code from
before a month of fixes. It still waited on the wall clock, closed its fingers before the arms
arrived, and curled its fingertips into a flat box. Two copies of working code are one working copy
and one quietly going stale.

**What stays per section:**
- the task node's cycle, its config, its world, its launch file, its tests and harness;
- parts of the robot description. `base.xacro`, `arm.xacro`, `ros2_control.xacro` and
  `controllers.yaml` are byte-identical in all four sections, but:
  - `mast_sensors.xacro` carries the workspace camera only in perceive and navigate, the
    sections that look;
  - `gazebo_plugins.xacro` declares a suction grasp joint only for the objects in that
    section's world;
  - package names and the robot's model name differ.

These description files are kept consistent by hand, and are not in the manifest.

### 9.2 Running things

Offline first. None of these need ROS or Gazebo:

```bash
cd <section>/src/<pkg>_behavior
python3 test/test_*.py      # the suite: geometry, config and world consistency, source-reading checks
python3 test/harness.py     # the REAL task node against a fake robot; navigate runs three rooms
```

The rendered-image tests need NumPy and OpenCV. They are skipped, with a message, where those are
missing, and are always present under ROS.

Then Gazebo:

```bash
cd <section> && rm -rf build install log
colcon build --symlink-install && source install/setup.bash
QT_QPA_PLATFORM=xcb ros2 launch <pkg>_gazebo <world>.launch.py      # autostart:=false to hold the task
```

- `--symlink-install` is not optional: a stale install cost two debugging rounds.
- `rm -rf build install log` after renaming or adding files.
- Each run ends with the verify node's PASS/FAIL table, scored from Gazebo's ground truth. **That
  table, and the log, are the result — not the video.**

### 9.3 Reading a run's log

One stand-up, in the order its lines appear. The meanings are in Parts 5 and 6.

```
PLAN: N waypoints solved as one continuous path, parked to parked     <- no PLAN MISS may follow
CLEARANCE [obj]: <other> +NN mm at the closest (<arm>, <leg> leg)    <- every object and fixture
ARMS SETTLED [obj]: worst joint 0.00x rad ...                          <- before anything touches it
JAW / GRIP CHECK / CENTRING / LOAD CHECK / BASE CHECK / GRASP QUALITY / SUCTION
LIFT CHECK, YAW CHECK, FLIP PROGRESS x3, SELF-COLLISION x3, BIMANUAL CHECK
FLIP CHECK, STAND CHECK (at release / after settling), DRIFT CHECK
DIGEST [obj]: nothing abnormal reported this cycle                     <- or the *** lines, in order
```

Perceive and navigate add the camera's own lines:
- `SURVEY` or `SCAN`, then `PERCEPTION CHECK` (the measurement against Gazebo's truth), then `SENSED`;
- navigate also logs `ROUTE`, `ARRIVED`, `CAMERA`, `BLIND LEG`, `PARK CHECK`, `PARKED` (the true
  park, from ground truth), `ALL STANDING` and the `NAVIGATION SUMMARY`.

Two lines every section prints:
- `LOCALISATION CHECK`: the wall fit against the robot's true pose, every cycle;
- `wall fix: true pose (...)`: what the LiDAR measured, and how far odometry had drifted.

### 9.4 Making common changes safely

**Adding an object:**
1. `<pkg>_gazebo/models/<name>/`, with a PosePublisher so it has ground truth. Copy an existing
   model.
2. The world file: include it, with roll 1.5708 and yaw = axis + 90° to lie it down.
3. The config: the task node's `order`, and a block with `length`, `half_width`, `round`, `mass`,
   `surface_z`, `cz`, `upright_cz`, `close`. Also the perception node's `objects` and colour window,
   and the verify node's `objects`.
4. `gazebo_plugins.xacro`: a `grasp_joint obj="<name>"` line.
5. The launch file: the object loop that bridges its grasp and pose topics.

The suites check that the object list agrees in all of these places
(`test_the_object_list_agrees_everywhere`). A new colour window must pass
`test_the_colour_windows_contain_the_models_and_exclude_the_robot`.

**Adding a shelf or table:**
- Declare it as a box under `fixtures` (centre, size, yaw, exactly as the SDF writes it), and set
  the object's `surface_z`.
- The planner then keeps every arm off it, and every height moves with it.
- `test_the_fixtures_are_the_world` compares the config with the SDF.
- Reorient's envelope at reach 0.30 is a surface of about 0.14 m.

**Changing the robot:**
- Change the xacro. The constants the code needs (link lengths, pad thickness, finger reach,
  camera pose, wall faces) are **read from the URDF or the world by the tests**, which fail when
  two files disagree (STORY §5, the "derive, never restate" rule).
- Update `collision.py`'s mirrored dimensions, and let the tests tell you what else moved.

**A new section:**
- Copy the closest one.
- Keep the shared files as they are and add the section to `update_shared_manifest.py`.
- Write only the task node's cycle, and a harness that runs the real node.

### 9.5 The rules the project learned

Each of these rules cost at least one Gazebo run to learn:

1. **Check the margin, not the sign.** 0.98×, 4 mm, 3 mm: nearly every failure was a quantity that
   was positive but too small (STORY §4).
2. **A check that cannot fail is worse than none.** Break every guard on purpose. The suites and
   the navigate mutation tests do exactly that (STORY §3, §14).
3. **Derive constants, never restate them.** Read them from the file that builds the robot
   (STORY §5).
4. **Run the code, not just the arithmetic.** The harness runs the real node (STORY §3).
5. **Never measure in the frame you are checking.** The fake LiDAR scanned walls placed at the
   code's own constant; the centring check used the wall fit it was meant to judge (STORY §10).
6. **Plan everything the robot does, and check the path, not the points** (STORY §11).
7. **One copy of each piece of code** (STORY §8, §12).
8. **Test the design on the case it was not built for**: a 0.10 m table, a hidden object, a
   second room (STORY §12, §14).
9. **Wait on simulation time.** The simulator is slower than the wall clock (STORY §11).
10. **Keep the calculation next to the numbers** (STORY §15).

### 9.6 Where things stand, and what is open

Each section's own README states its last result. The open items:
- navigate-7dof has not yet been run in Gazebo.
- Recommended in `MASS_BUDGET_7DOF.md` §18 and not yet applied:
  - a deceleration limit on the base;
  - a software reach limit for loaded poses;
  - the counterbalance spring, in hardware;
  - counting the mast, sensors and suction in the payload (0.45 kg of headroom).
- The size envelope of what two hands can stand up (short objects, below about 0.14 m) is not
  written down, and there is no single-arm mode.
- The domains `MASS_BUDGET_7DOF.md` §16 lists as unspecified: control architecture, safety,
  calibration, a verification matrix.


The plan for all of this, phased and with acceptance tests, is `tasks/TACTICAL_NEXT_STEPS.md`.

### 9.7 Known issues found while writing this guide

Writing this guide meant reading every line against its comments. These are what that turned up
in the **current** (7-DOF) code. Each is also noted where it occurs in Parts 4–8. **None has
been fixed yet**; the list is the next developer's first job.

**Checks that cannot fail, or do not act** (the project's first rule, 9.5.2):
- **`REGRASP HELD` compares against the reference `regrasp()` has just re-taken**, so it reads
  about zero whatever happened (Part 5). This is the same fault STORY §3 lists.
- **No motion is re-sent after a stop.** `send_pair()` says "caller re-issues the motion", but no
  caller does, so after a protective or slip stop the cycle goes on to the next leg (Part 5).
- **`stand_up()` returns True whenever it runs to its end**, whatever its checks said. `TASK
  COMPLETE ... ok` therefore means "ran", and only the verify table means "stands" (Part 5).
- **The harnesses' fake contact sensor reports contact whether or not an object is there.**
  The condition is `... and any(...) is not None`, which is always true (Part 8).
- **Two reorient tests index the 7-DOF joints as if there were six** (Parts 4, 8).
  `test_the_flip_is_impossible_at_4_and_5_dof_and_solvable_at_6` reads `q[3]`/`q[5]` (now the
  elbow and wrist pitch) where it means the wrist and tool rolls, `q[4]`/`q[6]`. Read correctly it
  reproduces STORY §1's figures exactly. `test_the_flip_needs_the_wrist_pitch_it_was_given` reads
  the roll. Both pass either way, which is the fault.
- **pick-place's `test_travel_pose_is_compact_and_on_side` checks limits in the 6-joint order**,
  so j2b is checked against the elbow's limit and j6 not at all. Its `_cycle()` also guesses the
  object from its length and plans the can at the box's pick yaw (Part 8).
- **`_look_move` logs its clearance and moves anyway; `check_perception` logs and is never acted
  on** (Part 6). Both are checks-only by design, but nothing escalates a starred result.
- **Image tests skipped without OpenCV count as passes** in the suite totals (Part 8).
- **No test compares the four manifests with each other**; each suite checks only its own
  (Part 8). `update_shared_manifest.py` writes them identically.

**Dead code and unused names** — `check_slip`, `last_left_q` (read, never set),
`contacts_are_filtered` (set, never cleared), `CLEAR_OUT`, `_tool_at`, `full_cycle`,
`is_continuous`, `PSI_MARGIN`, `HOME_MARGIN`, `BASE_BODY_TOP`, `ik.DOWN`, `TIP_JOINTS`,
`ik.reachable`, `object_capsule` (no caller in the nodes), `PAD_HALF_LEN` (tests only)
(Parts 4, 5).

**Comments that no longer match the code:**
- `ik.py`: `D_MIN` is 0.108 m, not the 0.096 of 0.160 m links. The parked-pose figures are now
  (0.159, ±0.064, 0.395) and +87.5 mm. It points to `collision.best_psi()` and
  `test_psi_zero_matches_six_dof`, neither of which exists.
- `wall_ref.py`: the LiDAR is at 0.68 m, not 0.46.
- `arm_commander.py`: `_curl_for()` is in `node_base.py`.
- `node_base.py`: the friction budget is 15 N / 22.5 N, not 12 / 18.
- `verify_node.py`: it no longer subscribes to `/model_poses`.
- The SELF-COLLISION warning still cites a 6-DOF fault in DESIGN.txt.
- The finger-pad comment says 0.060 m; the pad is 0.040 m.
- `pick_place.sdf` calls the can "deliberately absent" and then includes it.
- `settle_recheck_s` sits in reorient's verify block, where nothing reads it.
- Three `package.xml` files still describe the old 5-DOF / 4-DOF arms.

(Parts 4, 5, 7.)

**Not bugs, but surprising:**
- The four robot descriptions are not identical: only perceive and navigate carry the workspace
  camera, and each section declares grasp joints only for its own objects (9.1).
- The old generation's faults recorded nowhere else are in Parts 1 and 3. For example,
  navigate-new's `nav_node` never read the `clipped` flag its perception published.

---

## Glossary

- **reach / station** — The object's centre is 0.30 m dead ahead of the base centre: the geometry
  the stand-up is verified at.
- **flip station** — The height the object is rotated at, at least 0.24 m and higher on a raised
  surface (`flip_height`).
- **LATERAL** — The axis the stand-up needs in the base frame, 90°: across the reach, so each arm
  takes one end.
- **psi_pick** — The object's axis in the base frame as it lies. The yaw leg turns it to LATERAL
  before the flip.
- **parked / travel pose** — The arms folded, hands at (0.16, ±0.06, 0.40). Every cycle starts
  and ends here, and the arms load in it.
- **look pose** — The arms spread to (0.14, ±0.24, 0.32), clear of both cameras' view. The base
  never moves in it.
- **swivel (ψ)** — The seventh axis's freedom: for one hand pose the elbow may sit anywhere on a
  circle. The planner chooses ψ along the path.
- **second shoulder solution** — The IK branch that tips the upper arm back over the shoulder.
  Needed to reach the parked pose (`wide`).
- **whole-cycle plan** — The entire stand-up solved as one path, parked to parked, before any arm
  moves. A leg not found in it is a **PLAN MISS**.
- **CARRY / LEAVE / HOME legs** — The parts of the cycle with the object held, being let go, and
  going home. They decide the finger closure and the obstacles at each waypoint.
- **surface_z, cz, upright_cz** — The height of what an object lies on; its centre height above it
  lying; its centre height standing.
- **fixtures** — The static world (walls, shelves, pedestals) as boxes for the planner.
- **wall fix** — The pose measured from the LiDAR walls: an L of two walls (`wall_ref`), or the
  room (`room_ref`).
- **LOCALISATION CHECK** — The wall fix against Gazebo's ground truth; checks only.
- **capture window** — How far off-centre a grasp can land and still work: ±3 mm for the pads, ±15
  mm for the jaw.
- **settle gate** — `settle_arms`: no finger closes until every joint is within 0.004 rad of its
  command.
- **suction / weld / friction** — The grasp modes. Suction (the default) is a DetachableJoint on
  the left palm.
- **distal phalanx / curl** — The 30 mm hinged fingertip. It curls on round objects and never on
  flat ones.
- **near / far camera** — The workspace camera (`/targets`) and the mast camera (`/targets_far`).
- **clipped / behind** — A blob refused because part of the object is out of view: at the frame
  edge, in the mast camera's arm band, or behind another object.
- **staging / look point / blind leg / park** — Navigate's approach: re-measure at 1.15 m, drive
  blind to 0.42 m, measure, drive to 0.30 m.
- **vantage point** — Where navigate scans again from, 0.8 m to the side, when an object is
  hidden.
- **DIGEST** — The end-of-cycle list of every `***` line, in the order they happened.

---

## Appendix A — every function, class and method, folder by folder

Generated from the source with Python's `ast` (the first line of each docstring is quoted). A file byte-identical to one listed earlier is not repeated: it says which copy it is. The **Part** column is where the file is explained in full.

### `DEV/bimanual_ws`

- `src/kobuki_bimanual_behavior/kobuki_bimanual_behavior/arm_commander.py` — Part 1, 52 lines, 6 defs
    - `_duration`
    - `_point`
    - `joint_traj` — Joint-space trajectory through q_list, dt seconds apart.
    - `pair_trajs` — IK-solve [(left_wp, right_wp), ...] into two synced trajectories.
    - `final_positions`
    - `total_time`
- `src/kobuki_bimanual_behavior/kobuki_bimanual_behavior/board_detect.py` — Part 1, 95 lines, 4 defs
    - `norm_ang`
    - `find_board` — Return ((bearing, range), rejects) - bearing/range of the nearest
        - `rng (nested)`
        - `stands_out (nested)`
- `src/kobuki_bimanual_behavior/kobuki_bimanual_behavior/choreography.py` — Part 1, 107 lines, 6 defs
    - `_stations` — Hand grasp points for object center (cx, 0, cz) at axis angle phi.
    - `grasp_waypoints` — Approach from above: hover -> descend to grasp height.
    - `flip_waypoints` — Lift-and-flip arc, returns list of (left_wp, right_wp).
    - `place_waypoints` — Move the upright object from the flip hover down to the shelf.
    - `clear_waypoints` — After release: straight vertical clearance (object stays on shelf).
    - `all_arm_waypoints` — Every cartesian waypoint of one object cycle (for validation).
- `src/kobuki_bimanual_behavior/kobuki_bimanual_behavior/ik.py` — Part 1, 121 lines, 5 defs
    - class `IKError`
    - `shoulder` — side: +1 = left arm, -1 = right arm.
    - `fk` — Forward kinematics of the grasp point.
    - `solve` — Inverse kinematics. Returns [q1, q2, q3, q4] (elbow-up preferred).
    - `reachable`
- `src/kobuki_bimanual_behavior/kobuki_bimanual_behavior/mission_node.py` — Part 1, 790 lines, 30 defs
    - `norm_ang`
    - class `MissionNode`
        - `__init__`
        - `_on_det`
        - `_on_odom`
        - `_on_js`
        - `_on_scan`
        - `log`
        - `cmd`
        - `stop`
        - `fresh`
        - `grippers` — Command finger positions. The controller drives all four finger
        - `set_grasp` — Command the DetachableJoint and WAIT for its state topic to
        - `send_pair`
        - `move_arms`
        - `tuck`
        - `wait_odom`
        - `rotate_by` — Rotate delta rad (odom-integrated). Optionally record which
        - `rotate_until_found`
        - `center_on`
        - `drive_odom` — Straight drive by odometry (negative = reverse).
        - `goto` — Turn-drive-turn to an odometry pose.
        - `_board_cluster` — Find the shelf back-board in the forward LiDAR sector.
        - `_dock_servo` — Servo onto a validated board cluster. Returns 'docked', 'lost'
        - `dock_to_shelf` — Closed-loop shelf docking with retries. NEVER leaves the robot at
        - `approach` — Visual servo until the stop gate, then odom creep to the grasp
        - `pick_flip_place`
        - `_safe_run`
        - `run`
    - `main`
- `src/kobuki_bimanual_behavior/kobuki_bimanual_behavior/perception_node.py` — Part 1, 171 lines, 6 defs
    - class `PerceptionNode`
        - `__init__`
        - `on_info`
        - `ground_range` — Horizontal camera->floor-point distance for image row v.
        - `on_image`
    - `main`
- `src/kobuki_bimanual_behavior/test/test_board_detect.py` — Part 1, 87 lines, 6 defs
    - `synth` — Build a 360-beam scan: a flat board of given width at given distance,
    - `test_board_found_at_docking_distance`
    - `test_board_found_from_far_when_odometry_drifted` — THE REGRESSION. The robot stopped ~1 m short, so the board was at
    - `test_board_found_off_axis`
    - `test_bare_wall_is_rejected` — A wall with nothing in front must never be accepted as the shelf.
    - `test_empty_scan_is_safe`
- `src/kobuki_bimanual_behavior/test/test_ik.py` — Part 1, 105 lines, 6 defs
    - `check_roundtrip`
    - `test_roundtrip_grid`
    - `test_unreachable_raises`
    - `_flip_waypoints_unused`
    - `test_mission_choreography_reachable`
    - `test_tuck_pose_within_limits`
- `src/kobuki_bimanual_gazebo/launch/sim.launch.py` — Part 1, 153 lines, 2 defs
    - `generate_launch_description`
        - `spawner (nested)`

### `reorient`

- `src/reorient_behavior/_b1.py` — Part 2, 187 lines, 1 defs
    - `sub`
- `src/reorient_behavior/reorient_behavior/arm_commander.py` — Part 2, 111 lines, 8 defs
    - `_duration`
    - `_velocities` — Central-difference joint velocities, zero at both ends.
    - `joint_traj` — Build a JointTrajectory, splining through the waypoints by default.
    - `pair_trajs` — waypoint_pairs: [((p_left, R_left), (p_right, R_right)), ...]
    - `solve_pairs` — Just the joint solutions, for offline checking without building messages.
    - `final_positions`
    - `total_time`
    - `hold` — A one-point trajectory commanding the joints to stay exactly where they are.
- `src/reorient_behavior/reorient_behavior/choreography.py` — Part 2, 515 lines, 23 defs
    - `_rot_about` — Rotation matrix about an arbitrary unit axis (Rodrigues).
    - `grip_half_separation` — Half the distance between the hands, derived from the object's length.
    - `left_sign` — Which end of the object the LEFT arm grips, decided ONCE at theta = 0.
    - `_ends` — The two hand poses gripping the object's ends, with the object rotated by
    - `_leg` — Interpolate positions between two station pairs, excluding the start.
    - `parked_right` — The single definition of where the withdrawn lower hand waits.
    - `_withdrawn` — Where the lower hand retreats to once the object is upright.
    - `_hold_left_move_right` — Move only the right hand while the left holds the object perfectly still.
    - `_hold_right_move_left` — Move only the left hand while the right stays parked out of the way.
    - `approach_waypoints` — Hover above the lying object, then descend onto its two ends.
    - `lift_waypoints` — Lift the still-horizontal object to the flip station, from the grasp pose.
    - `yaw_waypoints` — Rotate the held object about the VERTICAL, to a canonical axis for the flip.
    - `flip_waypoints` — THE COLLABORATIVE FLIP: both hands rotate the object together.
    - `finish_flip_waypoints` — The WELDED hand alone completes the rotation to upright.
    - `clear_waypoints` — Withdraw the LOWER (right) hand sideways so the object can be set down.
    - `lower_waypoints` — Lower the upright object with the LEFT hand alone until its base touches.
    - `settle_waypoints` — The last few millimetres onto the floor, AFTER the weld is released.
    - `release_waypoints` — After release, draw the left hand straight up off the standing object.
    - `_tool_at` — The tool rotation at flip angle ``theta``, position handled separately.
    - `retreat_to_travel_waypoints` — Lift the left hand high enough that the trip home cannot sweep the object.
    - `full_cycle` — Every waypoint of one reorientation cycle, for offline validation.
    - `left_ends_on_top` — True if the flip leaves the WELDED (left) hand above the object.
    - `is_continuous` — True if no consecutive waypoints jump - a jump reads as a lurch in sim.
- `src/reorient_behavior/reorient_behavior/collision.py` — Part 2, 338 lines, 18 defs
    - `_half_diag` — Radius of a capsule enclosing a rectangular cross-section a x b.
    - `_add`
    - `_sub`
    - `_scale`
    - `_dot`
    - `_norm`
    - `_apply` — Apply a (R, t) transform to a point.
    - `_compose` — Compose transforms: result = A then B applied in A's frame.
    - `segment_distance` — Shortest distance between two 3D line segments.
    - `link_frames` — World transforms of every arm link frame, following arm.xacro exactly.
    - `arm_capsules` — World-frame capsules for one arm: ``[(name, p0, p1, radius), ...]``.
    - `object_capsule` — Capsule for a held object of given length along its axis.
    - `arm_arm_clearance` — Worst signed clearance between the two arms, and which pair caused it.
    - `floor_clearance` — Worst signed clearance between any capsule and the floor plane.
    - `base_clearance` — Worst signed clearance between any capsule and the base cylinder.
    - `mast_clearance` — Worst signed clearance against the sensor mast.
    - `check_pose` — Full clearance report for one instant of the motion.
    - `check_waypoints` — Run :func:`check_pose` over a whole waypoint sequence.
- `src/reorient_behavior/reorient_behavior/ik.py` — Part 2, 221 lines, 15 defs
    - class `IKError`
    - `mat_mul`
    - `mat_vec`
    - `transpose`
    - `rot_x`
    - `rot_y`
    - `rot_z`
    - `cross`
    - `frame` — Build a tool rotation matrix from an approach axis and a finger axis.
    - `_unit`
    - `tool_down_fingers_along` — Hand pointing straight down, fingers closing across a horizontal object
    - `shoulder` — side: +1 left arm, -1 right arm.
    - `solve` — Inverse kinematics.
    - `fk` — Forward kinematics. Returns (grasp point, tool rotation).
    - `reachable`
- `src/reorient_behavior/reorient_behavior/task_node.py` — Part 2, 1328 lines, 51 defs
    - `norm_ang`
    - class `TaskNode`
        - `__init__`
        - `_on_odom`
        - `_on_js`
        - `log`
        - `grippers_side` — Command ONE hand's fingers, holding the other where it is.
        - `grippers` — Command both hands' fingers, RAMPED rather than stepped.
        - `_on_truth`
        - `_axis_vec` — The object's long axis as a world unit vector (its local +z).
        - `_tilt_deg` — Angle between the object's axis and vertical, in degrees.
        - `_on_imu` — Base roll/pitch from the IMU, as a single angle from level.
        - `overload` — Is the robot pressing on something it should not be? Returns a reason or None.
        - `check_base_level` — Did the base stay flat? This is the lift-off fault, as a number.
        - `check_wrist_load` — What are the wrists actually carrying?
        - `check_grip` — Did the fingers close on SOMETHING, and did BOTH hands?
        - `check_lifted` — Did the object come up with the hands, or is it still on the floor?
        - `check_yaw` — Did the yaw alignment actually TURN the object, or did it slip in the grip?
        - `_on_contact` — Stamp the moment contact was last reported for one finger.
        - `touching` — Is this finger touching something RIGHT NOW, rather than ever having?
        - `_obj_in_base` — The object's centre in the BASE frame, or None without ground truth.
        - `_obj_in_left_hand` — The object's centre expressed in the LEFT HAND'S OWN FRAME.
        - `capture_grasp_reference` — Record where the object sits relative to the hands, at the grasp.
        - `slip_mm` — How far the object has moved in the grip since the grasp, in metres.
        - `report_single_hand_torque` — Can the remaining hand out-torque gravity for the rest of the way?
        - `friction_margin` — Is there enough friction to carry this object, before we lift it?
        - `check_slip` — Report slip since the grasp, and say whether it is acceptable.
        - `regrasp` — Open slightly, close deeper, and re-reference. What a gripper does on slip.
        - `engage_grasp` — Take hold of the object, by friction or by weld depending on the mode.
        - `release_grasp` — Let go, and undo a rescue weld if one was engaged.
        - `weld_rescue_now` — Last resort: engage the weld so the object is not dropped, and say so.
        - `hand_contact` — How many of this hand's two fingers are touching anything, right now.
        - `check_both_hands_holding` — Are BOTH hands still on the object partway through the rotation?
        - `check_handover` — Did the lower hand actually have hold of it before it let go?
        - `check_upright` — The central claim of this section: is the object's axis VERTICAL?
        - `check_stands` — Upright AND still standing, checked TWICE.
        - `release_all` — Drop anything held and open the hands. Safe to call at any time.
        - `relocalise` — Measure the TRUE pose off the two walls and update the odometry bias.
        - `base_frame_yaw` — Convert an angle known in WORLD terms into the base frame.
        - `heading_now` — Best available heading: the measured one, else bias-corrected odometry.
        - `aim` — Base-frame position of a target known in WORLD terms.
        - `set_grasp`
        - `send_pair`
        - `move`
        - `travel_pose`
        - `face` — Rotate until the MEASURED heading matches ``azimuth``, iterating.
        - `cycle`
        - `_safe_run`
        - `return_home` — Put the robot back where it started: parked arms, original heading.
        - `run`
    - `main`
- `src/reorient_behavior/reorient_behavior/verify_node.py` — Part 2, 210 lines, 10 defs
    - `axis_from_quat` — The object's long axis in world coordinates.
    - `_matches` — Does this TF frame belong to the model called ``name``?
    - class `VerifyNode`
        - `__init__`
        - `_on_model_pose` — Primary source. Unambiguous: the topic name identifies the object.
        - `pose_of` — Best available pose, and where it came from. Primary wins.
        - `_first_check` — Say early whether ground truth is flowing, rather than at the end.
        - `_on_poses`
        - `report`
    - `main`
- `src/reorient_behavior/reorient_behavior/wall_ref.py` — Part 2, 373 lines, 10 defs
    - `scan_points` — Valid returns as ``[(x, y, bearing, range), ...]`` in the LiDAR frame.
    - `fit_line` — Total-least-squares line fit. Returns ``(normal_bearing, distance)``.
    - `wall_fit_quality` — RMS distance of the points from the fitted line, metres.
    - `heading_from_scan` — Absolute robot heading from a scan of the back wall.
    - `_fit_rms` — Fit a line and return ``(bearing, distance, rms)``, or None.
    - `pose_from_scan` — Full robot pose ``(x, y, heading)`` from two perpendicular reference walls.
        - `angdiff (nested)`
    - `aim_target` — Where to aim, in the base frame, given a pose fix that may be absent.
    - `world_to_base` — Express a world point in the robot's base frame, given its pose.
    - `synth_scan` — Synthetic 360-degree scan of one or two flat walls.
- `src/reorient_behavior/test/harness.py` — Part 2, 688 lines, 49 defs
    - `_ns` — A message-like object: attributes, default-constructed.
        - `__init__ (nested)`
    - class `_Vec`
        - `__init__`
    - class `_Quat`
        - `__init__`
    - class `_Pose`
        - `__init__`
    - class `_Twist`
        - `__init__`
    - class `_Logger`
        - `__init__`
        - `_emit`
        - `info`
        - `warn`
        - `error`
    - class `_Param`
        - `__init__`
    - class `_Pub`
        - `__init__`
        - `publish`
    - class `FakeNode` — Just enough rclpy.node.Node for the task node to construct and run.
        - `__init__`
        - `get_logger`
        - `get_parameter`
        - `create_publisher`
        - `create_subscription`
        - `create_timer`
    - `install_stubs` — Put fake ROS modules into sys.modules BEFORE task_node is imported.
        - `mod (nested)`
    - `load_params` — Flatten the task_node block of the YAML the way ROS would present it.
    - class `FakeRobot` — A robot that is wrong in the ways the real one is, and right about nothing else.
        - `__init__`
        - `odom_msg`
        - `scan_msg`
        - `joint_msg`
        - `pose_msg`
        - `contacts_msg`
        - `feed`
        - `_grasp_midpoint` — Midpoint of the two grasp points, for deciding what is between the hands.
        - `_carry` — Move any WELDED object with the hand it is welded to.
        - `on_publish`
        - `grasp_state_msg`
    - `run`
        - `spy_move (nested)`
        - `spy_yaw (nested)`
        - `on_pub (nested)`
    - `main`
        - `check (nested)`
- `src/reorient_behavior/test/test_flip.py` — Part 2, 854 lines, 40 defs
    - `_s`
    - `_psi`
    - `_cycle` — Full cycle: grasp at the object's real yaw, yaw-align, then flip and place.
    - `_binding_half_width` — Widest part of the object the FINGER PLATE can reach.
    - `test_palm_clears_the_object_in_both_orientations` — The section A palm fault, which section B had too.
    - `test_fingers_do_not_gouge_into_the_object`
    - `test_grip_holds_the_object_after_the_weld_is_released` — During the settle only ONE hand holds it, by friction, with the weld off.
    - `test_the_two_handed_phase_stops_at_the_handover_angle` — The collaboration must be real, and must be most of the rotation.
    - `test_the_finish_phase_moves_only_the_welded_hand` — Once the lower hand has withdrawn it must stay put, and the object must
    - `test_the_node_assigns_every_attribute_it_reads` — The fault that shipped this section with an AttributeError waiting in it.
    - `test_the_runtime_checks_are_actually_wired_in` — A check that is defined but never called reads as reassurance.
    - `test_every_choreography_call_has_the_right_arity` — A wrong argument list that only fails at runtime, checked against real signatures.
    - `test_pick_yaws_bracket_the_canonical_axis` — Both objects on the same side would leave one branch of left_sign() untested.
    - `test_the_flip_only_ever_runs_at_the_canonical_axis` — The flip envelope is ONE-SIDED, so it must not be handed an arbitrary yaw.
    - `test_yaw_alignment_reaches_the_canonical_axis`
    - `test_flip_direction_matches_the_hand_that_must_end_on_top` — FLIP_DIR = -sign_left, or the welded hand ends up UNDERNEATH.
    - `test_every_waypoint_is_reachable`
    - `test_the_flip_needs_the_wrist_pitch_it_was_given` — The design justification, kept as a regression test.
    - `test_the_welded_hand_ends_up_on_top` — Invariant 3: only the left palm holds the object, so it must be the upper one.
    - `test_the_arms_never_swap_targets` — Invariant 2: the left/right assignment is pinned, not re-sorted.
    - `test_no_hand_is_ever_under_the_object_when_it_is_set_down` — Invariant 1: at the moment of release nothing is beneath the object.
    - `test_collision_model_agrees_with_the_ik`
    - `test_no_body_collides_anywhere_in_the_cycle`
    - `test_fingertips_stay_above_the_floor`
    - `test_path_is_continuous`
    - `test_arms_start_on_their_own_sides`
    - `test_fingers_actually_reach_the_object`
    - `test_upright_height_is_half_the_length`
    - `test_config_matches_this_file`
    - `test_the_arms_load_already_parked` — Every arm joint's initial_value must equal its travel-pose angle.
    - `test_the_grasp_frame_is_resolved_after_the_turn` — psi_pick and the aim point must be computed AFTER face(), never before.
    - `test_the_retreat_does_not_sweep_the_standing_object` — The trip home must not take the hand around the object it just stood up.
        - `tip_state (nested)` — Fingertip position, its distance from the object's axis, and its bearing.
        - `tip_clearance (nested)`
    - `test_slip_is_measured_in_a_frame_that_rotates_with_the_object` — A held object must read as stationary through the whole flip.
        - `rel_at (nested)`
    - `test_one_hand_can_hold_it_from_the_handover_to_the_floor` — After the lower hand lets go, the remaining hand must out-torque gravity.
        - `const (nested)`
        - `prop (nested)`
    - `test_the_arm_xacro_divergence_from_the_other_sections_is_deliberate` — reorient's gripper is intentionally not the one the other five sections use.
- `src/reorient_gazebo/launch/reorient.launch.py` — Part 2, 169 lines, 2 defs
    - `generate_launch_description`
        - `spawner (nested)`

### `reorient-new`

- `src/reorient_behavior/reorient_behavior/arm_commander.py` — Part 2, 141 lines, 8 defs
    - `_duration`
    - `_velocities` — Central-difference joint velocities, zero at both ends.
    - `joint_traj` — Build a JointTrajectory, splining through the waypoints by default.
    - `pair_trajs` — waypoint_pairs: [((p_left, R_left), (p_right, R_right)), ...]
    - `solve_pairs` — Just the joint solutions, for offline checking without building messages.
    - `final_positions`
    - `total_time`
    - `hold` — A one-point trajectory commanding the joints to stay exactly where they are.
- `src/reorient_behavior/reorient_behavior/choreography.py` — Part 2, 533 lines, 23 defs
    - `_rot_about` — Rotation matrix about an arbitrary unit axis (Rodrigues).
    - `grip_half_separation` — Half the distance between the hands, derived from the object's length.
    - `left_sign` — Which end of the object the LEFT arm grips, decided ONCE at theta = 0.
    - `_ends` — The two hand poses gripping the object's ends, with the object rotated by
    - `_leg` — Interpolate positions between two station pairs, excluding the start.
    - `parked_right` — The single definition of where the withdrawn lower hand waits.
    - `_withdrawn` — Where the lower hand retreats to once the object is upright.
    - `_hold_left_move_right` — Move only the right hand while the left holds the object perfectly still.
    - `_hold_right_move_left` — Move only the left hand while the right stays parked out of the way.
    - `approach_waypoints` — Hover above the lying object, then descend onto its two ends.
    - `lift_waypoints` — Lift the still-horizontal object to the flip station, from the grasp pose.
    - `yaw_waypoints` — Rotate the held object about the VERTICAL, to a canonical axis for the flip.
    - `flip_waypoints` — THE COLLABORATIVE FLIP: both hands rotate the object together.
    - `finish_flip_waypoints` — The WELDED hand alone completes the rotation to upright.
    - `clear_waypoints` — Withdraw the LOWER (right) hand sideways so the object can be set down.
    - `lower_waypoints` — Lower the upright object with the LEFT hand alone until its base touches.
    - `settle_waypoints` — The last few millimetres onto the floor, AFTER the weld is released.
    - `release_waypoints` — After release, draw the left hand straight up off the standing object.
    - `_tool_at` — The tool rotation at flip angle ``theta``, position handled separately.
    - `retreat_to_travel_waypoints` — Lift the left hand high enough that the trip home cannot sweep the object.
    - `full_cycle` — Every waypoint of one reorientation cycle, for offline validation.
    - `left_ends_on_top` — True if the flip leaves the WELDED (left) hand above the object.
    - `is_continuous` — True if no consecutive waypoints jump - a jump reads as a lurch in sim.
- `src/reorient_behavior/reorient_behavior/collision.py` — Part 2, 488 lines, 23 defs
    - `_half_diag` — Radius of a capsule enclosing a rectangular cross-section a x b.
    - `finger_reach` — How far the fingertip reaches past the wrist, for a given distal curl (rad).
    - `_add`
    - `_sub`
    - `_scale`
    - `_dot`
    - `_norm`
    - `_apply` — Apply a (R, t) transform to a point.
    - `_compose` — Compose transforms: result = A then B applied in A's frame.
    - `segment_distance` — Shortest distance between two 3D line segments.
    - `link_frames` — World transforms of every arm link frame, following arm.xacro exactly.
    - `arm_capsules` — World-frame capsules for one arm: ``[(name, p0, p1, radius), ...]``.
    - `object_capsule` — Capsule for a held object of given length along its axis.
    - `_row` — Capsules along a..b filling a (thin x wide) cross-section.
    - `arm_capsules_fine` — Like arm_capsules, but flat links are decomposed so the thin axis is honest.
    - `_body_rank`
    - `self_clearance` — Worst clearance between NON-ADJACENT bodies of ONE arm, and the pair responsible.
    - `arm_arm_clearance` — Worst signed clearance between the two arms, and which pair caused it.
    - `floor_clearance` — Worst signed clearance between any capsule and the floor plane.
    - `base_clearance` — Worst signed clearance between any capsule and the base cylinder.
    - `mast_clearance` — Worst signed clearance against the sensor mast.
    - `check_pose` — Full clearance report for one instant of the motion.
    - `check_waypoints` — Run :func:`check_pose` over a whole waypoint sequence.
- `src/reorient_behavior/reorient_behavior/ik.py` — identical to `reorient/src/reorient_behavior/reorient_behavior/ik.py`
- `src/reorient_behavior/reorient_behavior/task_node.py` — Part 2, 1559 lines, 56 defs
    - `norm_ang`
    - `_as_bool` — Parse a config boolean without falling for bool('false') being True.
    - class `TaskNode`
        - `__init__`
        - `_on_odom`
        - `_on_js`
        - `log`
        - `_curl_for` — How far the distal phalanx should be curled for a given closure command.
        - `grippers_side` — Command ONE hand's fingers, holding the other where it is.
        - `grippers` — Command both hands' fingers, RAMPED rather than stepped.
        - `_on_truth`
        - `_axis_vec` — The object's long axis as a world unit vector (its local +z).
        - `_tilt_deg` — Angle between the object's axis and vertical, in degrees.
        - `_on_imu` — Base roll/pitch from the IMU, as a single angle from level.
        - `overload` — Is the robot pressing on something it should not be? Returns a reason or None.
        - `check_base_level` — Did the base stay flat? This is the lift-off fault, as a number.
        - `check_wrist_load` — What are the wrists actually carrying?
        - `check_grip` — Did the fingers close on SOMETHING, and did BOTH hands?
        - `check_lifted` — Did the object come up with the hands, or is it still on the floor?
        - `check_yaw` — Did the yaw alignment actually TURN the object, or did it slip in the grip?
        - `_on_contact` — Stamp the moment contact was last reported for one finger.
        - `touching` — Is this finger touching something RIGHT NOW, rather than ever having?
        - `_obj_in_base` — The object's centre in the BASE frame, or None without ground truth.
        - `_obj_in_left_hand` — The object's centre expressed in the LEFT HAND'S OWN FRAME.
        - `capture_grasp_reference` — Record where the object sits relative to the hands, at the grasp.
        - `slip_mm` — How far the object has moved in the grip since the grasp, in metres.
        - `report_self_collision` — Does the arm intersect ITSELF at this point in the flip?
        - `report_abnormal_digest` — Everything that went wrong this cycle, in order, in one place.
        - `report_single_hand_torque` — Can the remaining hand out-torque gravity for the rest of the way?
        - `friction_margin` — Is there enough friction to carry this object, before we lift it?
        - `check_slip` — Report slip since the grasp, and say whether it is acceptable.
        - `regrasp` — Open slightly, close deeper, and re-reference. What a gripper does on slip.
        - `engage_grasp` — Take hold of the object, by friction or by weld depending on the mode.
        - `release_grasp` — Let go, and undo a rescue weld if one was engaged.
        - `weld_rescue_now` — Last resort: engage the weld so the object is not dropped, and say so.
        - `hand_contact` — How many of this hand's two fingers are touching anything, right now.
        - `check_both_hands_holding` — Are BOTH hands still on the object partway through the rotation?
        - `check_handover` — Did the lower hand actually have hold of it before it let go?
        - `check_flip_progress` — Is the object ACTUALLY turning, and by how much, part-way through the flip?
        - `check_upright` — The central claim of this section: is the object's axis VERTICAL?
        - `check_stands` — Upright AND still standing, checked TWICE.
        - `release_all` — Drop anything held and open the hands. Safe to call at any time.
        - `relocalise` — Measure the TRUE pose off the two walls and update the odometry bias.
        - `base_frame_yaw` — Convert an angle known in WORLD terms into the base frame.
        - `heading_now` — Best available heading: the measured one, else bias-corrected odometry.
        - `aim` — Base-frame position of a target known in WORLD terms.
        - `set_grasp`
        - `send_pair`
        - `move`
        - `travel_pose`
        - `face` — Rotate until the MEASURED heading matches ``azimuth``, iterating.
        - `cycle`
        - `_safe_run`
        - `return_home` — Put the robot back where it started: parked arms, original heading.
        - `run`
    - `main`
- `src/reorient_behavior/reorient_behavior/verify_node.py` — identical to `reorient/src/reorient_behavior/reorient_behavior/verify_node.py`
- `src/reorient_behavior/reorient_behavior/wall_ref.py` — identical to `reorient/src/reorient_behavior/reorient_behavior/wall_ref.py`
- `src/reorient_behavior/test/harness.py` — Part 2, 697 lines, 49 defs
    - `_ns` — A message-like object: attributes, default-constructed.
        - `__init__ (nested)`
    - class `_Vec`
        - `__init__`
    - class `_Quat`
        - `__init__`
    - class `_Pose`
        - `__init__`
    - class `_Twist`
        - `__init__`
    - class `_Logger`
        - `__init__`
        - `_emit`
        - `info`
        - `warn`
        - `error`
    - class `_Param`
        - `__init__`
    - class `_Pub`
        - `__init__`
        - `publish`
    - class `FakeNode` — Just enough rclpy.node.Node for the task node to construct and run.
        - `__init__`
        - `get_logger`
        - `get_parameter`
        - `create_publisher`
        - `create_subscription`
        - `create_timer`
    - `install_stubs` — Put fake ROS modules into sys.modules BEFORE task_node is imported.
        - `mod (nested)`
    - `load_params` — Flatten the task_node block of the YAML the way ROS would present it.
    - class `FakeRobot` — A robot that is wrong in the ways the real one is, and right about nothing else.
        - `__init__`
        - `odom_msg`
        - `scan_msg`
        - `joint_msg`
        - `pose_msg`
        - `contacts_msg`
        - `feed`
        - `_grasp_midpoint` — Midpoint of the two grasp points, for deciding what is between the hands.
        - `_carry` — Move any WELDED object with the hand it is welded to.
        - `on_publish`
        - `grasp_state_msg`
    - `run`
        - `spy_move (nested)`
        - `spy_yaw (nested)`
        - `on_pub (nested)`
    - `main`
        - `check (nested)`
- `src/reorient_behavior/test/test_flip.py` — Part 2, 1346 lines, 57 defs
    - `_pad_reach` — How far the pad's inner face stands proud of the commanded finger position.
    - `_s`
    - `_psi`
    - `_cycle` — Full cycle: grasp at the object's real yaw, yaw-align, then flip and place.
    - `_binding_half_width` — Widest part of the object the FINGER PLATE can reach.
    - `test_palm_clears_the_object_in_both_orientations` — The section A palm fault, which section B had too.
    - `test_fingers_do_not_gouge_into_the_object`
    - `test_grip_holds_the_object_after_the_weld_is_released` — During the settle only ONE hand holds it, by friction, with the weld off.
    - `test_the_two_handed_phase_stops_at_the_handover_angle` — The collaboration must be real, and must be most of the rotation.
    - `test_the_finish_phase_moves_only_the_welded_hand` — Once the lower hand has withdrawn it must stay put, and the object must
    - `test_the_node_assigns_every_attribute_it_reads` — The fault that shipped this section with an AttributeError waiting in it.
    - `test_the_runtime_checks_are_actually_wired_in` — A check that is defined but never called reads as reassurance.
    - `test_every_choreography_call_has_the_right_arity` — A wrong argument list that only fails at runtime, checked against real signatures.
    - `test_pick_yaws_bracket_the_canonical_axis` — Both objects on the same side would leave one branch of left_sign() untested.
    - `test_the_flip_only_ever_runs_at_the_canonical_axis` — The flip envelope is ONE-SIDED, so it must not be handed an arbitrary yaw.
    - `test_yaw_alignment_reaches_the_canonical_axis`
    - `test_flip_direction_matches_the_hand_that_must_end_on_top` — FLIP_DIR = -sign_left, or the welded hand ends up UNDERNEATH.
    - `test_every_waypoint_is_reachable`
    - `test_the_flip_needs_the_wrist_pitch_it_was_given` — The design justification, kept as a regression test.
    - `test_the_welded_hand_ends_up_on_top` — Invariant 3: only the left palm holds the object, so it must be the upper one.
    - `test_the_arms_never_swap_targets` — Invariant 2: the left/right assignment is pinned, not re-sorted.
    - `test_no_hand_is_ever_under_the_object_when_it_is_set_down` — Invariant 1: at the moment of release nothing is beneath the object.
    - `test_collision_model_agrees_with_the_ik`
    - `test_no_body_collides_anywhere_in_the_cycle`
    - `test_fingertips_stay_above_the_floor`
    - `test_path_is_continuous`
    - `test_arms_start_on_their_own_sides`
    - `test_fingers_actually_reach_the_object`
    - `test_upright_height_is_half_the_length`
    - `test_config_matches_this_file`
    - `test_the_arms_load_already_parked` — Every arm joint's initial_value must equal its travel-pose angle.
    - `test_the_grasp_frame_is_resolved_after_the_turn` — psi_pick and the aim point must be computed AFTER face(), never before.
    - `test_the_retreat_does_not_sweep_the_standing_object` — The trip home must not take the hand around the object it just stood up.
        - `tip_state (nested)` — Fingertip position, its distance from the object's axis, and its bearing.
        - `tip_clearance (nested)`
    - `test_slip_is_measured_in_a_frame_that_rotates_with_the_object` — A held object must read as stationary through the whole flip.
        - `rel_at (nested)`
    - `_urdf_dir`
    - `_finger_efforts` — (left, right) finger force, read where the arms are actually instantiated.
    - `_pad_half_length` — Half the pad's extent ALONG the object axis - the gravity-tipping lever arm.
    - `_pad_mu`
    - `test_one_hand_can_hold_it_once_the_support_hand_withdraws` — From the handover to the floor, the holding hand must out-torque gravity.
    - `test_the_support_hand_is_too_weak_to_fight_the_holding_hand` — The grip asymmetry is the design, not an oversight.
    - `test_the_reported_constants_match_the_hardware` — Every number the run PRINTS must be the number the robot actually has.
        - `const (nested)`
    - `_object_mu`
    - `test_the_distal_phalanx_wraps_below_the_object_equator` — The fingertips must reach UNDER the widest part of the object.
    - `test_the_pad_does_not_overhang_the_end_of_the_object` — With margin for the tracking error that actually occurs, not a nominal 5 mm.
    - `test_the_distal_curl_is_actually_commanded` — A second phalanx that is never driven is decoration.
    - `test_the_flip_is_impossible_at_4_and_5_dof_and_solvable_at_6` — The repeatable proof that the sixth axis is a requirement, not a luxury.
    - `test_nothing_on_the_pad_stands_proud_of_its_face` — Pad, suction cup and curled tip must all bear at once.
    - `test_the_fingertips_clear_the_floor_with_the_hand_OPEN` — The finger is at its LONGEST when open, and that is when it descends.
    - `_commanded_curl`
    - `test_the_gripper_parts_do_not_interfere_or_exceed_their_limits` — Dimensional cross-check of the gripper as a whole.
        - `num (nested)`
    - `test_the_curl_is_disabled_for_flat_sided_objects` — A flat face must not be wrapped. The pad already bears over its full height.
    - `test_self_collision_is_measured_and_its_state_is_known` — KNOWN OPEN FAULT - the finger intersects its own forearm during the flip.
- `src/reorient_gazebo/launch/reorient.launch.py` — identical to `reorient/src/reorient_gazebo/launch/reorient.launch.py`

### `faster-pick-place`

- `src/pnp_behavior/crosscheck.py` — Part 2, 246 lines, 2 defs
    - `chk`
    - `yaml_f`
- `src/pnp_behavior/pnp_behavior/arm_commander.py` — identical to `reorient/src/reorient_behavior/reorient_behavior/arm_commander.py`
- `src/pnp_behavior/pnp_behavior/choreography.py` — Part 2, 218 lines, 14 defs
    - `grip_half_separation` — Half the distance between the two hands, for an object of this length.
    - `left_sign` — Which end the LEFT arm takes, decided ONCE from the pick yaw. See E19.
    - `_stations` — The two hand poses gripping the ends of an object at (cx, cy, cz), axis ``psi``.
    - `_n_for` — Sample count for a straight leg, from the larger of the two hands' travel.
    - `_leg` — Interpolate between two station pairs, EXCLUDING the start.
    - `approach_waypoints` — Hover above the lying object, then descend onto its two ends.
    - `lift_waypoints` — Straight vertical lift to carry height, starting FROM the grasp pose.
    - `yaw_waypoints` — THE YAW ALIGNMENT: both arms rotate the held object about the vertical.
    - `place_waypoints` — Lower from carry height to ``drop`` above the resting height.
    - `settle_waypoints` — The last few millimetres, AFTER the weld is released, fingers still closed.
    - `retreat_waypoints` — Lift the opened hands straight up off the placed object, FROM the release pose.
    - `full_cycle` — Every waypoint of one cycle, for offline validation.
    - `max_step` — Largest distance either hand moves between consecutive waypoints.
    - `is_continuous` — True if no hand jumps more than ``max_jump`` between consecutive waypoints.
- `src/pnp_behavior/pnp_behavior/collision.py` — identical to `reorient/src/reorient_behavior/reorient_behavior/collision.py`
- `src/pnp_behavior/pnp_behavior/ik.py` — identical to `reorient/src/reorient_behavior/reorient_behavior/ik.py`
- `src/pnp_behavior/pnp_behavior/task_node.py` — Part 2, 956 lines, 35 defs
    - `norm_ang`
    - class `TaskNode`
        - `__init__`
        - `_on_odom`
        - `_on_js`
        - `log`
        - `stop_base`
        - `grippers` — Command the fingers, RAMPING to the target instead of stepping to it.
        - `_grippers_step`
        - `_on_truth`
        - `_axis_deg` — Horizontal angle of a lying body's long axis, from its quaternion.
        - `_on_imu` — Base roll/pitch from the IMU, as a single angle from level.
        - `overload` — Is the robot pressing on something it should not be? Returns a reason or None.
        - `check_base_level` — Did the base stay flat? This is the lift-off fault, as a number.
        - `check_wrist_load` — What are the wrists actually carrying?
        - `check_grip` — Did the fingers actually CLOSE ON SOMETHING, and did BOTH hands?
        - `check_lifted` — Did the object actually come up with the hands?
        - `check_yaw` — Did the yaw alignment actually turn the object?
        - `check_placed` — Where did it actually end up, split the way the shelf cares about.
        - `set_grasp` — Command the weld and WAIT for the plugin to confirm. A dropped
        - `send_pair`
        - `move_arms`
        - `travel_pose`
        - `relocalise` — Measure the TRUE heading off the back wall and update the odometry bias.
        - `drive` — Drive straight by ``dist`` metres using the corner fix, not odometry.
        - `recentre` — Drive the base back to the world origin.
        - `averaged_fix` — Mean (x, y) over several corner fixes, or None if too few succeed.
        - `aim` — Base-frame position and axis of a target known in WORLD terms.
        - `face` — Rotate until the MEASURED heading matches ``azimuth``, iterating.
        - `base_frame_yaw` — Convert an angle known in WORLD terms into the base frame.
        - `release_all` — Drop anything held and open the hands. Safe to call at any time.
        - `cycle`
        - `_safe_run`
        - `run`
    - `main`
- `src/pnp_behavior/pnp_behavior/verify_node.py` — Part 2, 234 lines, 11 defs
    - `axis_from_quat` — Horizontal angle of the object's long axis, from its orientation quaternion.
    - `_matches` — Does this TF frame belong to the model called ``name``?
    - class `VerifyNode`
        - `__init__`
        - `_on_model_pose` — Primary source. Unambiguous: the topic name identifies the object.
        - `_on_poses` — Fallback source: the world-level scene-broadcaster stream.
        - `pose_of` — Best available pose, and where it came from. Primary wins.
        - `_first_check` — One-shot: say early whether ground truth is flowing, not at the end.
        - `_on_run`
        - `report`
    - `main`
- `src/pnp_behavior/pnp_behavior/wall_ref.py` — identical to `reorient/src/reorient_behavior/reorient_behavior/wall_ref.py`
- `src/pnp_behavior/test/harness.py` — Part 2, 533 lines, 48 defs
    - `_ns` — A message-like object: attributes, default-constructed.
        - `__init__ (nested)`
    - class `_Vec`
        - `__init__`
    - class `_Quat`
        - `__init__`
    - class `_Pose`
        - `__init__`
    - class `_Twist`
        - `__init__`
    - class `_Logger`
        - `__init__`
        - `_emit`
        - `info`
        - `warn`
        - `error`
    - class `_Param`
        - `__init__`
    - class `_Pub`
        - `__init__`
        - `publish`
    - class `FakeNode` — Just enough rclpy.node.Node for the task node to construct and run.
        - `__init__`
        - `get_logger`
        - `get_parameter`
        - `create_publisher`
        - `create_subscription`
        - `create_timer`
    - `install_stubs` — Put fake ROS modules into sys.modules BEFORE task_node is imported.
        - `mod (nested)`
    - `load_params` — Flatten the task_node block of the YAML the way ROS would present it.
    - class `FakeRobot` — A robot that is wrong in the ways the real one is, and right about nothing else.
        - `__init__`
        - `odom_msg`
        - `scan_msg`
        - `joint_msg`
        - `pose_msg`
        - `contacts_msg`
        - `feed`
        - `_carry` — Move any WELDED object to wherever the hands now are.
        - `on_publish`
        - `grasp_state_msg`
    - `run`
        - `spy_move (nested)`
        - `spy_yaw (nested)`
        - `on_pub (nested)`
    - `main`
        - `check (nested)`
- `src/pnp_behavior/test/test_task.py` — Part 2, 1533 lines, 71 defs
    - `_binding_half_width` — The widest part of the object that the FINGER PLATE can reach.
    - `test_fingers_do_not_gouge_into_the_object` — The finger's lower edge must not be driven into a curved shoulder.
    - `test_grip_holds_the_object_once_the_weld_is_released` — During the settle the weld is off, so friction alone carries the object.
    - `test_palm_clears_the_top_of_the_object` — The pickup lift: the palm was being driven into the object.
    - `_yaml_float` — Read a scalar out of the real config, so tests cannot drift from the run.
    - `_shelf_ramps` — Reconstruct every barrier's top surface from the SDF, in (radial, z).
    - `test_shelf_barriers_exist_on_every_slot` — Cylinders roll. Removing the barriers is not an acceptable fix.
    - `test_shelf_barriers_are_properly_chamfered` — No barrier may present a horizontal face or a square edge to the object.
    - `_object_dict_keys` — The keys task_node actually puts into each object's dict, read from source.
    - `test_contact_topics_use_the_name_gazebo_actually_publishes` — Gazebo IGNORES <topic> for contact sensors and names them itself.
    - `test_sensor_topics_and_subscriptions_agree` — Every topic the node subscribes to must be bridged, and vice versa.
    - `test_the_headless_harness_passes` — Runs the REAL task_node cycle against a fake robot, in this process.
    - `test_the_robot_cannot_see_its_own_arms` — The fault that made "rotate to an angle" fail for four days.
    - `test_the_lift_has_margin_for_the_aim_correction` — The regression that cost a run: the lift had FOUR mm of margin.
    - `test_the_object_list_agrees_everywhere` — Four files name the object set, and a mismatch is silent and expensive.
    - `test_task_node_sets_every_object_key_it_reads` — Guards the failure that killed section A outright.
    - `test_every_config_key_is_loaded_and_every_loaded_key_is_configured` — The config and the node must agree in BOTH directions.
    - `test_the_test_objects_match_the_shipped_config` — This file's OBJECTS dict must mirror targets.yaml.
    - `_world_corners` — All eight world corners of an SDF box whose pose is ``0 pitch yaw``.
    - `_shelf_boxes`
    - `test_barriers_do_not_reach_into_another_slot` — A barrier must not stand above the surface inside a NEIGHBOUR's landing zone.
    - `test_barriers_are_long_enough_to_cradle_their_object` — Shortening them to clear the neighbour must not leave them shorter than the
    - `test_barrier_is_tall_enough_to_stop_a_roll` — Escaping the slot means lifting the object's centre of mass by the crest height.
    - `test_hands_never_reach_barrier_height` — The fingers must not be able to touch a barrier - in EITHER axis.
    - `test_weld_is_released_before_the_object_can_touch_a_barrier` — A chamfer can only move an object that is free to move.
    - `_placed` — Centre and the two end points of an object once it is on the shelf.
    - `_s`
    - `_psi`
    - `_cycle` — Full cycle at this object's real pick yaw, placed tangential to its slot.
    - `test_every_waypoint_is_reachable`
    - `test_travel_pose_is_collision_free` — The check whose absence let the arms overlap from the moment the model loaded.
    - `test_transition_from_travel_to_grasp_is_collision_free` — The controller interpolates in JOINT space between poses.
    - `test_grasp_tolerates_a_few_mm_of_pose_error` — The grip must survive the base settling a fraction of a degree off.
    - `test_travel_pose_is_compact_and_on_side`
    - `test_collision_model_agrees_with_the_ik` — The capsule model's kinematics must match ``ik.fk`` exactly.
    - `test_no_body_collides_anywhere_in_the_cycle` — The check the old suite did not have.
    - `test_fingertips_stay_above_the_floor` — The specific failure that broke the first run, as its own check.
    - `test_arms_start_on_their_own_sides`
    - `test_path_is_continuous` — No waypoint-to-waypoint jump. A jump is a velocity step, i.e. a jerk.
    - `test_fingers_actually_reach_the_object` — ``close`` must put the finger face INSIDE the surface, not short of it.
    - `test_fingers_clear_the_object_while_descending`
    - `test_grip_points_lie_within_the_object`
    - `test_wall_gives_the_true_heading_from_any_orientation` — The measurement that replaces drifting odometry.
    - `test_wall_fix_survives_range_noise` — It has to beat the tolerance it is servoing to, or it buys nothing.
    - `test_wall_fix_rejects_rubbish_rather_than_guessing` — A bad fix must fail loudly. Silently returning a wrong heading is worse than
    - `test_corner_gives_the_full_pose_not_just_heading` — Heading alone was not enough.
    - `test_corner_fix_survives_noise`
    - `test_aim_correction_absorbs_the_residual_drift` — After recentring, the arm must cope with whatever drift is left.
    - `test_release_happens_above_the_resting_height` — The arm must not press the object into the shelf.
    - `test_pose_fix_is_never_partially_valid` — A pose fix must be a COMPLETE pose or absent - never a tuple holding None.
    - `test_aim_target_handles_a_missing_fix_without_crashing` — The decision that both runtime bugs lived in, tested directly.
    - `test_a_stale_pose_fix_is_worse_than_none` — Regression: a pose measured at one heading must never be reused after turning.
    - `test_the_arms_never_swap_ends` — E19, tested as a MECHANISM rather than at the shipped angles.
    - `test_grasp_detection_has_margin` — The runtime grip check infers contact from how far short the finger stalls.
    - `test_the_runtime_checks_are_actually_wired_in` — A check that is never called is worse than none - it reads as reassurance.
    - `test_yaw_alignment_actually_reaches_the_slot_angle` — The object must finish tangential, or the cradle chamfers cannot hold it.
    - `test_pick_yaws_are_inside_the_measured_envelope` — Rotating the axis away from tangential swings one end towards the robot.
    - `test_the_two_objects_bracket_tangential` — Both objects off the SAME side would only half-test the general path.
    - `test_config_axis_yaw_agrees_with_the_world_spawn_pose` — N5: if the config and the SDF disagree, every grasp is offset by the difference.
    - `test_config_grip_dz_matches_the_choreography_constant` — The choreography converts carry height to grasp height with its OWN constant.
    - `test_every_choreography_call_in_the_node_has_the_right_arity` — E23's class: a wrong argument list that only fails at runtime.
    - `test_waypoint_steps_are_bounded` — E7: a fixed sample count put 67.5 mm between waypoints on the 0.27 m lift.
    - `test_hands_stay_on_the_object_along_its_axis` — The palm is 0.040 long along the object's axis, so it must not hang off the end.
    - `test_the_rotating_object_clears_the_robot_and_placed_objects` — N2: yaw-rotating a held object sweeps a disc, not a point.
    - `test_carried_object_clears_an_already_placed_one` — The robot rotates with the object at the SAME radius the slots are on.
    - `test_placed_object_has_real_margin_on_its_pedestal` — A pedestal barely wider than the object dangles it off the edge.
    - `test_placed_objects_do_not_overlap` — Three objects on an arc need real separation.
    - `test_placed_objects_clear_the_robot_base` — A long object on an arc swings its ends inward; they must miss the base.
    - `test_placed_objects_sit_on_a_pedestal` — Every slot must actually have shelf under it.
    - `test_config_matches_this_file` — Guard against the config and the test drifting apart.
    - `test_the_arms_load_already_parked` — Every arm joint's initial_value must equal its travel-pose angle, and the gain
- `src/pnp_gazebo/launch/pnp.launch.py` — Part 2, 174 lines, 2 defs
    - `generate_launch_description`
        - `spawner (nested)`

### `pick-place-new`

- `src/pnp_behavior/crosscheck.py` — identical to `faster-pick-place/src/pnp_behavior/crosscheck.py`
- `src/pnp_behavior/pnp_behavior/arm_commander.py` — identical to `reorient/src/reorient_behavior/reorient_behavior/arm_commander.py`
- `src/pnp_behavior/pnp_behavior/choreography.py` — identical to `faster-pick-place/src/pnp_behavior/pnp_behavior/choreography.py`
- `src/pnp_behavior/pnp_behavior/collision.py` — identical to `reorient/src/reorient_behavior/reorient_behavior/collision.py`
- `src/pnp_behavior/pnp_behavior/ik.py` — identical to `reorient/src/reorient_behavior/reorient_behavior/ik.py`
- `src/pnp_behavior/pnp_behavior/task_node.py` — Part 2, 953 lines, 35 defs
    - `norm_ang`
    - class `TaskNode`
        - `__init__`
        - `_on_odom`
        - `_on_js`
        - `log`
        - `stop_base`
        - `grippers` — Command the fingers, RAMPING to the target instead of stepping to it.
        - `_grippers_step`
        - `_on_truth`
        - `_axis_deg` — Horizontal angle of a lying body's long axis, from its quaternion.
        - `_on_imu` — Base roll/pitch from the IMU, as a single angle from level.
        - `overload` — Is the robot pressing on something it should not be? Returns a reason or None.
        - `check_base_level` — Did the base stay flat? This is the lift-off fault, as a number.
        - `check_wrist_load` — What are the wrists actually carrying?
        - `check_grip` — Did the fingers actually CLOSE ON SOMETHING, and did BOTH hands?
        - `check_lifted` — Did the object actually come up with the hands?
        - `check_yaw` — Did the yaw alignment actually turn the object?
        - `check_placed` — Where did it actually end up, split the way the shelf cares about.
        - `set_grasp` — Command the weld and WAIT for the plugin to confirm. A dropped
        - `send_pair`
        - `move_arms`
        - `travel_pose`
        - `relocalise` — Measure the TRUE heading off the back wall and update the odometry bias.
        - `drive` — Drive straight by ``dist`` metres using the corner fix, not odometry.
        - `recentre` — Drive the base back to the world origin.
        - `averaged_fix` — Mean (x, y) over several corner fixes, or None if too few succeed.
        - `aim` — Base-frame position and axis of a target known in WORLD terms.
        - `face` — Rotate until the MEASURED heading matches ``azimuth``, iterating.
        - `base_frame_yaw` — Convert an angle known in WORLD terms into the base frame.
        - `release_all` — Drop anything held and open the hands. Safe to call at any time.
        - `cycle`
        - `_safe_run`
        - `run`
    - `main`
- `src/pnp_behavior/pnp_behavior/verify_node.py` — identical to `faster-pick-place/src/pnp_behavior/pnp_behavior/verify_node.py`
- `src/pnp_behavior/pnp_behavior/wall_ref.py` — identical to `reorient/src/reorient_behavior/reorient_behavior/wall_ref.py`
- `src/pnp_behavior/test/harness.py` — identical to `faster-pick-place/src/pnp_behavior/test/harness.py`
- `src/pnp_behavior/test/test_task.py` — Part 2, 1502 lines, 70 defs
    - `_binding_half_width` — The widest part of the object that the FINGER PLATE can reach.
    - `test_fingers_do_not_gouge_into_the_object` — The finger's lower edge must not be driven into a curved shoulder.
    - `test_grip_holds_the_object_once_the_weld_is_released` — During the settle the weld is off, so friction alone carries the object.
    - `test_palm_clears_the_top_of_the_object` — The pickup lift: the palm was being driven into the object.
    - `_yaml_float` — Read a scalar out of the real config, so tests cannot drift from the run.
    - `_shelf_ramps` — Reconstruct every barrier's top surface from the SDF, in (radial, z).
    - `test_shelf_barriers_exist_on_every_slot` — Cylinders roll. Removing the barriers is not an acceptable fix.
    - `test_shelf_barriers_are_properly_chamfered` — No barrier may present a horizontal face or a square edge to the object.
    - `_object_dict_keys` — The keys task_node actually puts into each object's dict, read from source.
    - `test_contact_topics_use_the_name_gazebo_actually_publishes` — Gazebo IGNORES <topic> for contact sensors and names them itself.
    - `test_sensor_topics_and_subscriptions_agree` — Every topic the node subscribes to must be bridged, and vice versa.
    - `test_the_headless_harness_passes` — Runs the REAL task_node cycle against a fake robot, in this process.
    - `test_the_robot_cannot_see_its_own_arms` — The fault that made "rotate to an angle" fail for four days.
    - `test_the_lift_has_margin_for_the_aim_correction` — The regression that cost a run: the lift had FOUR mm of margin.
    - `test_the_object_list_agrees_everywhere` — Four files name the object set, and a mismatch is silent and expensive.
    - `test_task_node_sets_every_object_key_it_reads` — Guards the failure that killed section A outright.
    - `test_every_config_key_is_loaded_and_every_loaded_key_is_configured` — The config and the node must agree in BOTH directions.
    - `test_the_test_objects_match_the_shipped_config` — This file's OBJECTS dict must mirror targets.yaml.
    - `_world_corners` — All eight world corners of an SDF box whose pose is ``0 pitch yaw``.
    - `_shelf_boxes`
    - `test_barriers_do_not_reach_into_another_slot` — A barrier must not stand above the surface inside a NEIGHBOUR's landing zone.
    - `test_barriers_are_long_enough_to_cradle_their_object` — Shortening them to clear the neighbour must not leave them shorter than the
    - `test_barrier_is_tall_enough_to_stop_a_roll` — Escaping the slot means lifting the object's centre of mass by the crest height.
    - `test_hands_never_reach_barrier_height` — The fingers must not be able to touch a barrier - in EITHER axis.
    - `test_weld_is_released_before_the_object_can_touch_a_barrier` — A chamfer can only move an object that is free to move.
    - `_placed` — Centre and the two end points of an object once it is on the shelf.
    - `_s`
    - `_psi`
    - `_cycle` — Full cycle at this object's real pick yaw, placed tangential to its slot.
    - `test_every_waypoint_is_reachable`
    - `test_travel_pose_is_collision_free` — The check whose absence let the arms overlap from the moment the model loaded.
    - `test_transition_from_travel_to_grasp_is_collision_free` — The controller interpolates in JOINT space between poses.
    - `test_grasp_tolerates_a_few_mm_of_pose_error` — The grip must survive the base settling a fraction of a degree off.
    - `test_travel_pose_is_compact_and_on_side`
    - `test_collision_model_agrees_with_the_ik` — The capsule model's kinematics must match ``ik.fk`` exactly.
    - `test_no_body_collides_anywhere_in_the_cycle` — The check the old suite did not have.
    - `test_fingertips_stay_above_the_floor` — The specific failure that broke the first run, as its own check.
    - `test_arms_start_on_their_own_sides`
    - `test_path_is_continuous` — No waypoint-to-waypoint jump. A jump is a velocity step, i.e. a jerk.
    - `test_fingers_actually_reach_the_object` — ``close`` must put the finger face INSIDE the surface, not short of it.
    - `test_fingers_clear_the_object_while_descending`
    - `test_grip_points_lie_within_the_object`
    - `test_wall_gives_the_true_heading_from_any_orientation` — The measurement that replaces drifting odometry.
    - `test_wall_fix_survives_range_noise` — It has to beat the tolerance it is servoing to, or it buys nothing.
    - `test_wall_fix_rejects_rubbish_rather_than_guessing` — A bad fix must fail loudly. Silently returning a wrong heading is worse than
    - `test_corner_gives_the_full_pose_not_just_heading` — Heading alone was not enough.
    - `test_corner_fix_survives_noise`
    - `test_aim_correction_absorbs_the_residual_drift` — After recentring, the arm must cope with whatever drift is left.
    - `test_release_happens_above_the_resting_height` — The arm must not press the object into the shelf.
    - `test_pose_fix_is_never_partially_valid` — A pose fix must be a COMPLETE pose or absent - never a tuple holding None.
    - `test_aim_target_handles_a_missing_fix_without_crashing` — The decision that both runtime bugs lived in, tested directly.
    - `test_a_stale_pose_fix_is_worse_than_none` — Regression: a pose measured at one heading must never be reused after turning.
    - `test_the_arms_never_swap_ends` — E19, tested as a MECHANISM rather than at the shipped angles.
    - `test_grasp_detection_has_margin` — The runtime grip check infers contact from how far short the finger stalls.
    - `test_the_runtime_checks_are_actually_wired_in` — A check that is never called is worse than none - it reads as reassurance.
    - `test_yaw_alignment_actually_reaches_the_slot_angle` — The object must finish tangential, or the cradle chamfers cannot hold it.
    - `test_pick_yaws_are_inside_the_measured_envelope` — Rotating the axis away from tangential swings one end towards the robot.
    - `test_the_two_objects_bracket_tangential` — Both objects off the SAME side would only half-test the general path.
    - `test_config_axis_yaw_agrees_with_the_world_spawn_pose` — N5: if the config and the SDF disagree, every grasp is offset by the difference.
    - `test_config_grip_dz_matches_the_choreography_constant` — The choreography converts carry height to grasp height with its OWN constant.
    - `test_every_choreography_call_in_the_node_has_the_right_arity` — E23's class: a wrong argument list that only fails at runtime.
    - `test_waypoint_steps_are_bounded` — E7: a fixed sample count put 67.5 mm between waypoints on the 0.27 m lift.
    - `test_hands_stay_on_the_object_along_its_axis` — The palm is 0.040 long along the object's axis, so it must not hang off the end.
    - `test_the_rotating_object_clears_the_robot_and_placed_objects` — N2: yaw-rotating a held object sweeps a disc, not a point.
    - `test_carried_object_clears_an_already_placed_one` — The robot rotates with the object at the SAME radius the slots are on.
    - `test_placed_object_has_real_margin_on_its_pedestal` — A pedestal barely wider than the object dangles it off the edge.
    - `test_placed_objects_do_not_overlap` — Three objects on an arc need real separation.
    - `test_placed_objects_clear_the_robot_base` — A long object on an arc swings its ends inward; they must miss the base.
    - `test_placed_objects_sit_on_a_pedestal` — Every slot must actually have shelf under it.
    - `test_config_matches_this_file` — Guard against the config and the test drifting apart.
- `src/pnp_gazebo/launch/pnp.launch.py` — identical to `faster-pick-place/src/pnp_gazebo/launch/pnp.launch.py`

### `perceive-new`

- `src/perceive_behavior/perceive_behavior/arm_commander.py` — identical to `reorient/src/reorient_behavior/reorient_behavior/arm_commander.py`
- `src/perceive_behavior/perceive_behavior/choreography.py` — Part 3, 369 lines, 20 defs
    - `graspable_axis` — Is this object's axis close enough to tangential for a two-handed grip?
    - `_rot_about`
    - `left_sign` — Which end the LEFT arm grips, decided once at theta = 0 and never re-sorted.
    - `_ends` — Both hand poses gripping an object's ends, rotated by ``theta``.
    - `_leg` — Interpolate positions between two station pairs, excluding the start.
    - `_left_only` — Move the left hand while the right stays parked.
    - `_upright_hand` — The left hand's pose holding an upright object at ``centre + s`` up its axis.
    - `parked_right` — Where the lower hand waits after withdrawing. One definition, used everywhere.
    - `approach_lying` — Two hands hover above a lying object, then descend onto its two ends.
    - `lift_lying` — Lift the still-horizontal object to the flip station, from the grasp pose.
    - `flip_waypoints` — The collaborative flip: both hands rotate the object to the handover angle.
    - `finish_flip_waypoints` — The upper hand alone completes the rotation from the handover to upright.
    - `stow_lower_hand` — Move the withdrawn lower hand on to its standby pose, left hand holding still.
    - `clear_lower_hand` — Withdraw the lower hand sideways so the object can be carried and set down.
    - `approach_upright` — The LEFT hand alone closes on an already-upright object, near its top.
    - `carry_waypoints` — Bring the held object in to the carry pose before the base turns.
    - `place_waypoints` — Move out from the carry pose and lower the object onto the pedestal.
    - `retreat_waypoints` — Lift the opened hand straight up off the placed object.
    - `full_cycle` — Every waypoint of one section-C cycle, for offline validation.
    - `is_continuous` — True if no waypoint-to-waypoint jump. A jump is a velocity step, i.e. a jerk.
- `src/perceive_behavior/perceive_behavior/collision.py` — identical to `reorient/src/reorient_behavior/reorient_behavior/collision.py`
- `src/perceive_behavior/perceive_behavior/ik.py` — identical to `reorient/src/reorient_behavior/reorient_behavior/ik.py`
- `src/perceive_behavior/perceive_behavior/perception_node.py` — Part 3, 153 lines, 6 defs
    - class `PerceptionNode`
        - `__init__`
        - `on_info`
        - `on_image`
        - `measure` — Turn a blob into the grasp-target contract.
    - `main`
- `src/perceive_behavior/perceive_behavior/task_node.py` — Part 3, 384 lines, 19 defs
    - `norm_ang`
    - class `TaskNode`
        - `__init__`
        - `_on_targets`
        - `_on_odom`
        - `_on_js`
        - `log`
        - `sense` — Read a FRESH measurement of one object. Returns the target dict or
        - `grippers_side` — Command ONE hand's fingers, holding the other where it is.
        - `grippers`
        - `set_grasp`
        - `send_pair`
        - `move`
        - `travel_pose`
        - `face`
        - `cycle`
        - `_safe_run`
        - `run`
    - `main`
- `src/perceive_behavior/perceive_behavior/verify_node.py` — Part 3, 138 lines, 7 defs
    - `long_axis` — World direction of the object's long axis. Every object model is authored
    - `_matches` — Does this TF frame belong to the model called ``name``?
    - class `VerifyNode`
        - `__init__`
        - `_on_poses`
        - `report`
    - `main`
- `src/perceive_behavior/perceive_behavior/vision.py` — Part 3, 238 lines, 12 defs
    - class `CameraModel` — A pinhole camera rigidly mounted on the base, pitched down about +y.
        - `__init__`
        - `from_fov` — Build from the SDF's ``<horizontal_fov>`` and image size.
        - `ray` — Unit-ish direction in BASE coordinates for the ray through pixel (u, v).
        - `to_plane` — Intersect the ray through (u, v) with the horizontal plane z = plane_z.
        - `to_pixel` — Project a base-frame point to pixels. Inverse of :meth:`to_plane`.
        - `metres_per_pixel` — Approximate scale at the plane, for sanity checks and error budgets.
    - `rect_long_axis_pixels` — Direction (radians, image coords) and length of a rotated rect's LONG side.
    - `measure` — Turn a pixel rectangle into the grasp-target contract.
        - `at_plane (nested)`
    - `footprint_corners` — The four corners of what the camera sees looking down at an object.
    - `min_area_rect_from_points` — A pure-Python ``cv2.minAreaRect`` for pixel points, for offline testing.
- `src/perceive_behavior/test/test_perceive.py` — Part 3, 314 lines, 17 defs
    - `test_camera_projection_inverts` — ``to_pixel`` and ``to_plane`` must be inverses, or every measurement is wrong.
    - `test_measurement_recovers_a_known_pose` — The round trip that the first version had no way to perform.
    - `test_squat_objects_are_not_misread_as_upright` — The exact case the old aspect-ratio threshold got wrong.
    - `test_perception_accuracy_meets_the_grasp_budget` — Position error must stay inside the finger clearance it has to feed.
    - `test_camera_resolution_is_enough`
    - `test_axis_gate_accepts_tangential_and_rejects_radial` — The constraint that defines section D.
    - `test_rotating_the_base_cannot_fix_a_bad_axis` — Stated as a claim in the code; asserted here.
    - `test_collision_model_agrees_with_the_ik`
    - `_cycle`
    - `test_both_paths_are_reachable`
    - `test_no_body_collides_in_either_path`
    - `test_both_paths_are_continuous`
    - `test_the_two_paths_converge_on_the_same_hold` — After a flip and after an upright grasp the hand must hold identically.
    - `test_fingertips_stay_above_the_floor` — From the GRASP HEIGHT, which is GRIP_DZ above the object's axis.
    - `test_fingers_actually_reach_the_object`
    - `test_placed_objects_do_not_overlap` — Placed UPRIGHT, so each occupies only its width - but they still must clear.
    - `test_config_matches_this_file`
- `src/perceive_gazebo/launch/perceive.launch.py` — Part 3, 136 lines, 2 defs
    - `generate_launch_description`
        - `spawner (nested)`

### `navigate-new`

- `src/navigate_behavior/navigate_behavior/approach_geometry.py` — Part 3, 137 lines, 6 defs
    - `norm_pi`
    - `goal_poses` — The two ideal base poses for grasping this object.
    - `best_goal` — Pick the reachable goal pose nearest the robot's current position.
    - `base_pose_clear` — Does the base body fit at this pose?
    - `evaluate` — Score an ACHIEVED base pose against the grasp requirement.
    - `shelf_goal` — Base pose for placing at the shelf.
- `src/navigate_behavior/navigate_behavior/arm_commander.py` — Part 3, 61 lines, 6 defs
    - `_duration`
    - `joint_traj`
    - `pair_trajs` — waypoint_pairs: [((p_left, R_left), (p_right, R_right)), ...]
    - `final_positions`
    - `total_time`
    - `hold` — A one-point trajectory commanding the joints to stay exactly where they are.
- `src/navigate_behavior/navigate_behavior/board_detect.py` — identical to `DEV/bimanual_ws/src/kobuki_bimanual_behavior/kobuki_bimanual_behavior/board_detect.py`
- `src/navigate_behavior/navigate_behavior/choreography.py` — Part 3, 174 lines, 11 defs
    - `graspable_axis` — True if the object's axis is close enough to tangential for a two-hand
    - `_ends` — The two hand poses gripping the object's ends, after rotating the object
    - `_rot_about`
    - `approach_waypoints`
    - `lift_waypoints`
    - `flip_waypoints` — The collaborative 90 deg rotation, both hands holding throughout.
    - `carry_to_waypoints` — Translate the held object between two points IN FRONT of the robot, at
    - `normalize_waypoints` — Move the HELD object to the canonical flip pose.
    - `place_waypoints`
    - `retreat_waypoints`
    - `full_cycle` — place_xy must also be in FRONT of the robot: the base rotates to face
- `src/navigate_behavior/navigate_behavior/ik.py` — identical to `reorient/src/reorient_behavior/reorient_behavior/ik.py`
- `src/navigate_behavior/navigate_behavior/nav_node.py` — Part 3, 418 lines, 23 defs
    - `norm_pi`
    - class `NavNode`
        - `__init__`
        - `_on_odom`
        - `_on_js`
        - `_on_scan`
        - `_on_far`
        - `_on_near`
        - `log`
        - `stop`
        - `front_min` — Closest return in the FORWARD sector.
        - `park_arms`
        - `wait_odom`
        - `rotate_to`
        - `drive` — Straight drive by odometry. Coarse by design; the pose is corrected
        - `goto_pose` — Turn-drive-turn. Coarse: gets us close enough to SEE the target.
        - `sense` — A FRESH reading only. Acting on stale data is how a robot drives to
        - `approach_object` — Find the object, drive to a graspable pose, then refine from sensing.
        - `report`
        - `dock_shelf` — Drive to the shelf, then close the loop on the LiDAR board.
        - `_safe_run`
        - `run`
    - `main`
- `src/navigate_behavior/navigate_behavior/perception_node.py` — Part 3, 209 lines, 11 defs
    - class `Cam` — Intrinsics plus pose for one camera.
        - `__init__`
        - `update_info`
    - class `PerceptionNode`
        - `__init__`
        - `ground_range` — Forward-looking range by back-projecting an image row onto the floor.
        - `to_plane` — Ray through a pixel intersected with a horizontal plane. Used by the
        - `on_image`
        - `measure_far` — Bearing and range only - no angle. See the module docstring.
        - `measure_near` — Precise centre and axis from the downward view.
    - `main`
- `src/navigate_behavior/navigate_behavior/verify_node.py` — Part 3, 171 lines, 9 defs
    - `long_axis` — World direction of an object's long axis (models are authored with it
    - class `VerifyNode`
        - `__init__`
        - `_on_poses`
        - `_on_parked`
        - `_on_shelf`
        - `report_shelf` — The historical failure: the robot believed it had reached the shelf
        - `report`
    - `main`
- `src/navigate_behavior/test/test_approach.py` — Part 3, 143 lines, 6 defs
    - `test_goal_pose_satisfies_the_grasp_requirement` — The core claim: reach the computed goal and the object is graspable.
    - `test_two_sides_and_blocked_side_rejected`
    - `test_criterion_can_fail` — A success criterion that cannot fail is worthless.
    - `test_driving_error_tolerance` — How much error may the final approach leave? This is what the
    - `test_shelf_goal_faces_the_shelf` — Shelf at (-1, 0) with its front facing +x: the robot must stand on the
    - `test_randomized_scene_always_has_an_approach` — With objects kept clear of walls, at least one approach side should be
- `src/navigate_behavior/test/test_board_detect.py` — Part 3, 87 lines, 6 defs
    - `synth` — Build a 360-beam scan: a flat board of given width at given distance,
    - `test_board_found_at_docking_distance`
    - `test_board_found_from_far_when_odometry_drifted` — THE REGRESSION. The robot stopped ~1 m short, so the board was at
    - `test_board_found_off_axis`
    - `test_bare_wall_is_rejected` — A wall with nothing in front must never be accepted as the shelf.
    - `test_empty_scan_is_safe`
- `src/navigate_gazebo/launch/navigate.launch.py` — Part 3, 132 lines, 2 defs
    - `generate_launch_description`
        - `spawner (nested)`

### `reorient-7dof`

- `src/reorient_behavior/reorient_behavior/arm_commander.py` — Part 4, 168 lines, 8 defs
    - `_duration`
    - `_velocities` — Central-difference joint velocities, zero at both ends.
    - `joint_traj` — Build a JointTrajectory, splining through the waypoints by default.
    - `pair_trajs` — waypoint_pairs: [((p_left, R_left), (p_right, R_right)), ...]
    - `solve_pairs` — Just the joint solutions, for offline checking without building messages.
    - `final_positions`
    - `total_time`
    - `hold` — A one-point trajectory commanding the joints to stay exactly where they are.
- `src/reorient_behavior/reorient_behavior/choreography.py` — Part 5, 544 lines, 22 defs
    - `_ends` — The two hand poses gripping the object's ends, with the object rotated by
    - `_leg` — Interpolate positions between two station pairs, excluding the start.
    - `approach_waypoints` — Hover above the lying object, then descend onto its two ends.
    - `lift_waypoints` — Lift the still-horizontal object to the flip station, from the grasp pose.
    - `yaw_waypoints` — Rotate the held object about the VERTICAL, to a canonical axis for the flip.
    - `flip_waypoints` — THE COLLABORATIVE FLIP: both hands rotate the object together.
    - `_upright` — Both hands on the STANDING object, its centre at height ``cz``.
    - `lower_waypoints` — BOTH hands lower the upright object from the flip station towards the surface.
    - `settle_waypoints` — The last ``drop`` onto the surface, with BOTH hands, after the suction lets go.
    - `backout_distance` — How far the lower hand must back out for its fingertips to clear the object.
    - `release_waypoints` — Both hands, now open, slide straight up - the upper off the top, the lower along the side.
    - `clear_waypoints` — The lower hand, now above the surface's clutter, backs straight out along its approach axis.
    - `_tool_at` — The tool rotation at flip angle ``theta``, position handled separately.
    - `retreat_waypoints` — Both hands rise clear of the standing object, wrists still rolled, before going home.
    - `slide_off_distance` — How far the upper hand slides along its fingers to take them off the object's top.
    - `withdraw_waypoints` — The upper (left) hand slides along its own approach axis off the top; the lower stays.
    - `flip_height` — Object centre height for the flip, above a surface at ``surface_z``.
    - `cycle_legs` — THE CYCLE, parked to parked, as ``[(leg_name, waypoints), ...]`` in execution order.
    - `full_cycle` — Every waypoint of one cycle, flattened - exactly what the robot is sent.
    - `left_ends_on_top` — True if the flip leaves the WELDED (left) hand above the object.
    - `is_continuous` — True if no consecutive waypoints jump - a jump reads as a lurch in sim.
    - `plan_inputs` — Per-waypoint finger closure and obstacles for planning a cycle, from its leg names.
- `src/reorient_behavior/reorient_behavior/collision.py` — Part 4, 1226 lines, 60 defs
    - `_half_diag` — Radius of a capsule enclosing a rectangular cross-section a x b.
    - `finger_reach` — How far the fingertip reaches past the wrist, for a given distal curl (rad).
    - `_add`
    - `_sub`
    - `_scale`
    - `_dot`
    - `_norm`
    - `_apply` — Apply a (R, t) transform to a point.
    - `_compose` — Compose transforms: result = A then B applied in A's frame.
    - `segment_distance` — Shortest distance between two 3D line segments.
    - `_seg_dist` — segment_distance() with the vector helpers inlined - the planner calls this millions
    - `_sphere` — Bounding sphere of a capsule: (centre, radius).
    - `_min_gap` — Smallest capsule-to-capsule gap between two lists, EXACT below ``cap``.
    - `_self_min` — self_clearance() (fine model, capsule radii) exact below ``cap``, far pairs skipped.
    - `_pose_clearance_capped` — pose_clearance() for the PATH SEARCH: exact below ``cap``, and ``cap`` otherwise.
        - `shoulders (nested)`
    - `box_obstacle` — A solid box obstacle. ``size`` is the FULL extent along its own x, y, z.
    - `cylinder_obstacle` — A solid cylinder obstacle - a bottle, a can - with flat ends, EXACT.
    - `is_box`
    - `is_cylinder`
    - `is_solid` — A box or a cylinder, as opposed to a capsule obstacle ``(p0, p1, radius)``.
    - `_entries` — Normalise obstacle entries to (shape, links, margin).
    - `_in_box`
    - `_box_sdf` — Signed distance from a point (box frame) to the box: negative inside.
    - `segment_box_distance` — Signed distance between a line segment and a solid box, negative inside it.
        - `sd (nested)`
    - `_cyl_sdf` — Signed distance from a point to a solid cylinder with flat ends: negative inside.
    - `segment_cylinder_distance` — Signed distance between a line segment and a solid cylinder, negative inside it.
        - `f (nested)`
    - `solid_sdf` — Signed distance from a point to a box or cylinder obstacle.
    - `segment_solid_distance` — Signed distance between a segment and a box or cylinder obstacle.
    - `_solid_gap` — Smallest capsule-to-solid gap, exact below ``cap``; far capsules skipped by sphere.
    - `link_frames` — World transforms of every arm link frame, following arm.xacro exactly.
    - `arm_capsules` — World-frame capsules for one arm: ``[(name, p0, p1, radius), ...]``.
    - `object_capsule` — Capsule for a held object of given length along its axis.
    - `_row` — Capsules along a..b filling a (thin x wide) cross-section.
    - `arm_capsules_fine` — Like arm_capsules, but flat links are decomposed so the thin axis is honest.
    - `_body_rank`
    - `self_clearance` — Worst clearance between NON-ADJACENT bodies of ONE arm, and the pair responsible.
    - `arm_arm_clearance` — Worst signed clearance between the two arms, and which pair caused it.
    - `floor_clearance` — Worst signed clearance between any capsule and the floor plane.
    - `base_clearance` — Worst signed clearance between any capsule and the base cylinder.
    - `mast_clearance` — Worst signed clearance against the sensor mast.
    - `obstacle_clearance` — Worst gap between an arm's capsules and one obstacle: a capsule ``(p0, p1, radius)``,
    - `object_capsules` — An object as obstacle shapes, EXACT: a solid cylinder, or a box for a cuboid.
    - `pose_clearance` — Worst of every clearance that applies to one arm. Fine model in, so flat links
    - `_joint_step` — The largest distance any joint must TRAVEL between two arm states.
    - `_config_step` — Raw travel on the configuration joints - see _joint_step for why not modulo 360.
    - `_arm_options` — Every arm available at one hand pose, as (q, clearance), over psi x branch.
    - `line_capsules` — Capsules at n+1 evenly spaced points of the straight joint-space line q0 -> q1.
    - `home_line_clearance` — Worst floor / base / mast / arm-arm / object clearance along the joint line q -> q_home.
    - `home_move_report` — What a joint-space move (to or from parked) will clear, for the log and the tests.
    - `_penalty`
    - `_best_chain` — Pick one arm per waypoint: the chain with the smallest summed penalty (see
    - `solve_path` — Joint solutions for a whole waypoint list, swivel and wrist branch both resolved.
        - `options (nested)`
        - `pinned (nested)`
    - `nearest_objects` — How close the planned arms come to each named object, and where.
    - `check_pose` — Full clearance report for one instant of the motion.
    - `check_waypoints` — Run :func:`check_pose` over a whole waypoint sequence.
- `src/reorient_behavior/reorient_behavior/flip_task.py` — Part 5, 342 lines, 8 defs
    - class `FlipTask` — TaskBase plus the stand-up: the flip's parameters, its checks and the cycle.
        - `__init__`
        - `object_params` — The shared keys, plus how tall it stands.
        - `check_flip_progress` — Is the object ACTUALLY turning, and by how much, part-way through the flip?
        - `check_upright` — The central claim of this section: is the object's axis VERTICAL?
        - `check_stands` — Upright AND still standing, checked TWICE.
        - `plan_cycle` — Plan the WHOLE cycle, parked to parked, in one call; each leg is sent from it.
        - `stand_up` — Stand one object up where it lies, BOTH hands on it from the grasp to its surface.
- `src/reorient_behavior/reorient_behavior/ik.py` — Part 4, 420 lines, 19 defs
    - class `IKError`
    - `mat_mul`
    - `mat_vec`
    - `transpose`
    - `rot_x`
    - `rot_y`
    - `rot_z`
    - `cross`
    - `frame` — Build a tool rotation matrix from an approach axis and a finger axis.
    - `_unit`
    - `tool_down_fingers_along` — Hand pointing straight down, fingers closing across a horizontal object
    - `shoulder` — side: +1 left arm, -1 right arm.
    - `solve6` — Inverse kinematics.
    - `fk6` — Forward kinematics. Returns (grasp point, tool rotation).
    - `elbow_circle` — Centre, radius and basis of the circle the elbow may lie on.
    - `solve` — SEVEN-DOF inverse kinematics. psi is the elbow swivel in radians.
    - `solve_branches` — Every valid arm for this hand pose and swivel - one entry per wrist branch (and per
    - `fk` — SEVEN-DOF forward kinematics. Returns (grasp point, tool rotation).
    - `reachable`
- `src/reorient_behavior/reorient_behavior/motion.py` — Part 4, 177 lines, 9 defs
    - `rot_about` — Rotation matrix about an arbitrary unit axis (Rodrigues).
    - `grip_half_separation` — Half the distance between the hands, derived from the object's length.
    - `left_sign` — Which end of the object the LEFT arm grips, decided ONCE from the pick yaw.
    - `rise_clear` — How far OPEN hands rise off the top of a LYING object before going anywhere else.
    - `release_closure` — A finger command that stands each pad ``gap`` off an object's surface.
    - `parked_pair` — Both hands' poses at the parked joint vectors.
    - `slerp` — Rotation a fraction ``f`` of the way from R0 to R1, about the single axis between them.
    - `transit_waypoints` — Both hands from ``start`` to ``end``: straight in position, slerped in orientation.
    - `fixture_obstacles` — World-frame fixture boxes as base-frame planner obstacles.
- `src/reorient_behavior/reorient_behavior/node_base.py` — Part 5, 1600 lines, 73 defs
    - `norm_ang`
    - `_as_bool` — Parse a config boolean without falling for bool('false') being True.
    - class `TaskBase` — What every section's task node is made of.
        - `__init__`
        - `param` — A parameter's value, or ``default`` if it is unset.
        - `object_params` — The per-object keys every section reads. A section extends the dict.
        - `fixture_params` — The static world: ``{name: (centre_xyz, yaw_rad, size_xyz)}``, WORLD frame.
        - `fixture_boxes` — Every fixture as a planner obstacle in the BASE frame, from the current pose.
        - `start` — Launch the task, unless autostart is off. Call last in a section's __init__.
        - `_on_odom`
        - `_on_js`
        - `_now` — Simulation time in seconds once /clock is running, wall time before that.
        - `_sleep` — Wait ``dt`` seconds of SIMULATION time.
        - `log`
        - `_curl_for` — How far the distal phalanx should be curled for a given closure command.
        - `grippers` — Command both hands' fingers, RAMPED rather than stepped.
        - `_on_robot_truth`
        - `check_localisation` — Is the wall fit where Gazebo says the base is? Every grasp is aimed from it.
        - `_on_truth`
        - `_axis_vec` — The object's long axis as a world unit vector (its local +z).
        - `_tilt_deg` — Angle between the object's axis and vertical, in degrees.
        - `_on_imu` — Base roll/pitch from the IMU, as a single angle from level.
        - `overload` — Is the robot pressing on something it should not be? Returns a reason or None.
        - `check_base_level` — Did the base stay flat? This is the lift-off fault, as a number.
        - `check_wrist_load` — What are the wrists actually carrying?
        - `check_grip` — Did the fingers close on SOMETHING, and did BOTH hands?
        - `check_lifted` — Did the object come up with the hands, or is it still lying where it was?
        - `check_yaw` — Did the yaw alignment actually TURN the object, or did it slip in the grip?
        - `_on_contact` — Stamp the moment contact was last reported for one finger.
        - `touching` — Is this finger touching something RIGHT NOW, rather than ever having?
        - `_obj_in_base` — The object's centre in the BASE frame, or None without ground truth.
        - `_obj_in_left_hand` — The object's centre expressed in the LEFT HAND'S OWN FRAME.
        - `capture_grasp_reference` — Record where the object sits relative to the hands, at the grasp.
        - `slip_mm` — How far the object has moved in the grip since the grasp, in metres.
        - `report_self_collision` — Does the arm intersect ITSELF at this point in the flip?
        - `report_abnormal_digest` — Everything that went wrong this cycle, in order, in one place.
        - `check_grasp_centring` — How far the object sits off the LINE BETWEEN THE PADS, across the closing axis.
        - `friction_margin` — Is there enough friction to carry this object, before we lift it?
        - `check_slip` — Report slip since the grasp, and say whether it is acceptable.
        - `regrasp` — Open slightly, close deeper, and re-reference. What a gripper does on slip.
        - `engage_grasp` — Take hold of the object, by friction or by weld depending on the mode.
        - `carry_closure` — The finger command that sits just OUTSIDE the object's surface (suction carry).
        - `release_grasp` — Let go, and undo a rescue weld if one was engaged.
        - `weld_rescue_now` — Last resort: engage the weld so the object is not dropped, and say so.
        - `hand_contact` — How many of this hand's two fingers are touching anything, right now.
        - `check_both_hands_holding` — Are BOTH hands still on the object partway through the carry?
        - `release_all` — Drop anything held and open the hands. Safe to call at any time.
        - `base_frame_yaw` — Convert an angle known in WORLD terms into the base frame.
        - `heading_now` — Best available heading: the measured one, else bias-corrected odometry.
        - `set_grasp`
        - `send_pair`
        - `settle_arms` — Wait until every arm joint is within ``tol`` of where it was last sent.
        - `_wp_key` — A stable key for a waypoint pair, so a pre-planned solution can be found again.
        - `move` — Plan and send one leg, SEEDED from where the arms already are.
        - `travel_pose`
        - `face` — Rotate until the MEASURED heading matches ``azimuth``, iterating.
        - `_to_base` — A world point in the base frame, from the measured pose (the wall fix).
        - `_to_world`
        - `fit_pose` — One scan's pose fit: ``(pose, info)``, ``pose`` None with ``info['reject']``.
        - `relocalise` — Measure the TRUE pose off the two walls and update the odometry bias.
        - `aim` — Base-frame position of a target known in WORLD terms, and whether it was measured.
        - `stop_base`
        - `drive` — Drive straight by ``dist`` metres, closed on the wall fix rather than odometry.
        - `averaged_fix` — Mean (x, y) over several wall fixes, or None if too few succeed.
        - `recentre` — Drive the base back to the world origin if it has drifted off it.
        - `report_clearance` — Log how close a plan comes to each named obstacle, which leg and which arm.
        - `_safe_run`
        - `return_home` — Put the robot back where it started: parked arms, original heading.
        - `before_cycles` — Anything a section does once before its first object - perceive surveys the room.
        - `run_cycle` — One object's cycle, guarded. Returns what cycle() returned, False if it raised.
        - `cycles` — Every object, in the configured order: ``{name: result}``. A section that decides
        - `run`
    - `spin` — The entry point every section's task node uses.
- `src/reorient_behavior/reorient_behavior/task_node.py` — Part 7, 147 lines, 6 defs
    - class `TaskNode`
        - `__init__`
        - `object_params` — The shared keys, plus where to face it.
        - `_object_capsules` — One object as obstacle capsules in the BASE frame.
        - `cycle` — One object, start to finish, BOTH hands on it from the grasp to its surface.
    - `main`
- `src/reorient_behavior/reorient_behavior/verify_node.py` — Part 5, 231 lines, 10 defs
    - `axis_from_quat` — The object's long axis in world coordinates.
    - `_matches` — Does this TF frame belong to the model called ``name``?
    - class `VerifyNode`
        - `__init__`
        - `_on_model_pose` — Primary source. Unambiguous: the topic name identifies the object.
        - `pose_of` — Best available pose, and where it came from. Primary wins.
        - `_first_check` — Say early whether ground truth is flowing, rather than at the end.
        - `_on_poses`
        - `report`
    - `main`
- `src/reorient_behavior/reorient_behavior/wall_ref.py` — Part 4, 384 lines, 10 defs
    - `scan_points` — Valid returns as ``[(x, y, bearing, range), ...]`` in the LiDAR frame.
    - `fit_line` — Total-least-squares line fit. Returns ``(normal_bearing, distance)``.
    - `wall_fit_quality` — RMS distance of the points from the fitted line, metres.
    - `heading_from_scan` — Absolute robot heading from a scan of the back wall.
    - `_fit_rms` — Fit a line and return ``(bearing, distance, rms)``, or None.
    - `pose_from_scan` — Full robot pose ``(x, y, heading)`` from two perpendicular reference walls.
        - `angdiff (nested)`
    - `aim_target` — Where to aim, in the base frame, given a pose fix that may be absent.
    - `world_to_base` — Express a world point in the robot's base frame, given its pose.
    - `synth_scan` — Synthetic 360-degree scan of one or two flat walls.
- `src/reorient_behavior/test/harness.py` — Part 8, 967 lines, 62 defs
    - `_ns` — A message-like object: attributes, default-constructed.
        - `__init__ (nested)`
    - class `_Vec`
        - `__init__`
    - class `_Quat`
        - `__init__`
    - class `_Pose`
        - `__init__`
    - class `_Twist`
        - `__init__`
    - class `_Logger`
        - `__init__`
        - `_emit`
        - `info`
        - `warn`
        - `error`
    - class `_Param`
        - `__init__`
    - class `_Pub`
        - `__init__`
        - `publish`
    - class `FakeNode` — Just enough rclpy.node.Node for the task node to construct and run.
        - `__init__`
        - `get_logger`
        - `get_clock`
        - `get_parameter`
        - `create_publisher`
        - `create_subscription`
        - `create_timer`
    - `install_stubs` — Put fake ROS modules into sys.modules BEFORE task_node is imported.
        - `mod (nested)`
    - `_fake_sleep`
    - `load_params` — Flatten the task_node block of the YAML the way ROS would present it.
    - `world_wall_faces` — The wall FACES the LiDAR actually sees, read from the world file.
        - `box (nested)`
    - class `FakeRobot` — A robot that is wrong in the ways the real one is, and right about nothing else.
        - `__init__`
        - `odom_msg`
        - `scan_msg`
        - `robot_pose_msg` — Where the base REALLY is - what Gazebo's PosePublisher reports.
        - `joint_msg`
        - `pose_msg`
        - `contacts_msg`
        - `feed`
        - `_grasp_midpoint` — Midpoint of the two grasp points, for deciding what is between the hands.
        - `_capture` — Freeze the object's CURRENT pose in the left hand's frame.
        - `span_deviation` — How far the right hand has moved from where it gripped, in the LEFT hand's frame.
        - `_carry` — Move any held object rigidly with the LEFT hand, from the pose captured at the grasp.
        - `_object_caps_base` — An object's capsules in the base frame, from where the fake says it really is.
        - `_fixture_boxes_base` — Every fixture in the base frame, from where the fake robot really is.
        - `_sweep` — Check the joint-space path of one arm trajectory against the objects and fixtures.
        - `on_publish`
        - `grasp_state_msg`
    - `raise_onto_tables` — Put every object on its own table of height ``h``: the SURFACE-RELATIVE proof.
    - `run`
        - `reachable7 (nested)`
        - `spy_move (nested)`
        - `spy_yaw (nested)`
        - `on_pub (nested)`
    - `main`
    - `evaluate`
        - `check (nested)`
- `src/reorient_behavior/test/test_flip.py` — Part 8, 1910 lines, 83 defs
    - `_pad_reach` — How far the pad's inner face stands proud of the commanded finger position.
    - `_s`
    - `_psi`
    - `_name`
    - `_legs` — The cycle AS THE ROBOT RUNS IT - the one list task_node plans and executes.
    - `_cycle`
    - `_at` — leg name -> the waypoint indices it occupies in _cycle(o).
    - `_scene` — The world as TaskNode._object_capsules builds it while ``name`` is being handled:
        - `caps (nested)`
    - `_planned` — The whole-cycle plan exactly as TaskNode.plan_cycle() makes it - seeded and pinned to
    - `_plan`
    - `_reachable7` — SEVEN-DOF reachability: SOME swivel and either shoulder solution solves it.
    - `_binding_half_width` — Widest part of the object the FINGER PLATE can reach.
    - `test_palm_clears_the_object_in_both_orientations` — The section A palm fault, which section B had too.
    - `test_fingers_do_not_gouge_into_the_object`
    - `test_grip_holds_the_object_after_the_suction_is_released` — During the settle BOTH hands hold it, by friction alone, with the suction off.
    - `test_the_two_handed_phase_takes_the_object_all_the_way_up` — BOTH HANDS CARRY IT TO VERTICAL - there is no handover angle.
    - `_rel` — Right hand's position and rotation expressed in the LEFT hand's frame.
    - `test_both_hands_stay_on_the_object_from_grasp_to_floor` — THE BIMANUAL INVARIANT, over EVERY waypoint from the grasp until the object stands
    - `test_the_hands_leave_the_standing_object_the_way_they_can` — After letting go, NOTHING MOVES SIDEWAYS NEAR THE FLOOR - whatever is lying around.
    - `_node_src` — What the running node is made of: this section's task_node.py, the shared stand-up in
    - `test_the_node_assigns_every_attribute_it_reads` — The fault that shipped this section with an AttributeError waiting in it.
    - `test_the_runtime_checks_are_actually_wired_in` — A check that is defined but never called reads as reassurance.
    - `test_every_choreography_call_has_the_right_arity` — A wrong argument list that only fails at runtime, checked against real signatures.
    - `test_pick_yaws_bracket_the_canonical_axis` — Both objects on the same side would leave one branch of left_sign() untested.
    - `test_the_flip_only_ever_runs_at_the_canonical_axis` — The flip envelope is ONE-SIDED, so it must not be handed an arbitrary yaw.
    - `test_yaw_alignment_reaches_the_canonical_axis`
    - `test_flip_direction_matches_the_hand_that_must_end_on_top` — FLIP_DIR = -sign_left, or the welded hand ends up UNDERNEATH.
    - `test_every_waypoint_is_reachable`
    - `test_the_flip_needs_the_wrist_pitch_it_was_given` — The design justification, kept as a regression test.
    - `test_the_welded_hand_ends_up_on_top` — Invariant 3: only the left palm holds the object, so it must be the upper one.
    - `test_the_arms_never_swap_targets` — Invariant 2: the left/right assignment is pinned, not re-sorted.
    - `test_no_hand_is_ever_under_the_object_when_it_is_set_down` — Invariant 1: when the object touches down nothing is beneath it.
    - `test_collision_model_agrees_with_the_ik`
    - `test_no_body_collides_anywhere_in_the_cycle` — Arm-arm, floor, base and mast at every waypoint of the plan the node makes.
    - `test_fingertips_stay_above_the_floor`
    - `test_path_is_continuous`
    - `test_arms_start_on_their_own_sides`
    - `test_fingers_actually_reach_the_object`
    - `test_upright_height_is_half_the_length`
    - `test_config_matches_this_file`
    - `test_the_arms_load_already_parked` — Every arm joint's initial_value must equal its travel-pose angle.
    - `test_the_grasp_frame_is_resolved_after_the_turn` — psi_pick and the aim point must be computed AFTER face(), never before.
    - `test_the_arms_keep_clear_of_every_object_along_the_real_path` — No arm touches an object it is not handling - checked along the path the controller
    - `test_no_planned_joint_move_spins_the_long_way` — Every step of the plan, and both ends, is a RAW joint move inside the cap.
    - `test_the_solver_can_reach_the_parked_pose` — The parked pose tips the upper arm back over the shoulder (j2 = -114 deg), which is
    - `test_every_wait_is_on_simulation_time` — The controllers run on /clock and the test laptop simulates slower than real time,
    - `test_the_planner_is_given_the_world` — The node must hand every known object to the planner, via plan_inputs(), pinned
    - `test_slip_is_measured_in_a_frame_that_rotates_with_the_object` — A held object must read as stationary through the whole flip.
        - `rel_at (nested)`
    - `_urdf_dir`
    - `_finger_efforts` — (left, right) finger force, read where the arms are actually instantiated.
    - `_pad_half_length` — Half the pad's extent ALONG the object axis - the gravity-tipping lever arm.
    - `_pad_mu`
    - `test_the_support_hand_is_too_weak_to_fight_the_holding_hand` — The grip asymmetry is the design, not an oversight.
    - `test_the_reported_constants_match_the_hardware` — Every number the run PRINTS must be the number the robot actually has.
        - `const (nested)`
    - `_object_mu`
    - `test_the_distal_phalanx_wraps_below_the_object_equator` — The fingertips must reach UNDER the widest part of the object.
    - `test_the_pad_does_not_overhang_the_end_of_the_object` — With margin for the tracking error that actually occurs, not a nominal 5 mm.
    - `test_the_distal_curl_is_actually_commanded` — A second phalanx that is never driven is decoration.
    - `test_the_flip_is_impossible_at_4_and_5_dof_and_solvable_at_6` — The repeatable proof that the sixth axis is a requirement, not a luxury.
    - `test_nothing_on_the_pad_stands_proud_of_its_face` — Pad, suction cup and curled tip must all bear at once.
    - `test_the_fingertips_clear_the_floor_with_the_hand_OPEN` — The finger is at its LONGEST when open, and that is when it descends.
    - `_commanded_curl`
    - `test_the_gripper_parts_do_not_interfere_or_exceed_their_limits` — Dimensional cross-check of the gripper as a whole.
        - `num (nested)`
    - `test_the_curl_is_disabled_for_flat_sided_objects` — A flat face must not be wrapped. The pad already bears over its full height.
    - `test_the_arm_never_intersects_itself_anywhere_in_the_cycle` — From the parked pose to the object standing on the floor, the arm never meets itself.
    - `test_the_seventh_axis_is_necessary_and_so_is_the_thinner_forearm` — ATTRIBUTION. Two changes made the bimanual flip work and BOTH are load-bearing.
        - `pinned (nested)`
    - `test_the_wall_constants_are_the_faces_in_the_world` — wall_ref's reference planes must be the wall FACES in reorient.sdf, derived here.
        - `box (nested)`
    - `test_the_arms_settle_before_the_fingers_close` — The fingers must not start closing while the hands are still arriving.
    - `test_the_suction_carry_keeps_the_fingers_out_of_the_object` — In suction mode the fingers must not sit inside the object while it is carried.
    - `test_the_cycle_has_one_definition` — task_node must build its sequence ONLY through ch.cycle_legs().
    - `_raised` — One object's cycle, plan and scene on a table of height ``h`` - config changes only.
    - `test_every_height_is_measured_from_the_surface` — Put the object on a surface h up and every height that belongs to the OBJECT moves up h.
    - `test_the_cycle_plans_on_a_raised_surface` — THE SHELF, before there is one: the whole cycle on a 0.10 m table, planned the way the
    - `test_the_upper_hand_slides_off_the_top_before_the_wrists_turn` — The fix for the finger that dipped across a standing object's top on the way home.
    - `test_solid_obstacles_are_exact` — Boxes (fixtures, cuboids) and cylinders (bottles, cans) against brute force.
    - `test_the_fixtures_are_the_world` — Every fixture in the config must be a collision box in reorient.sdf, same pose and size.
    - `test_shared_files_match_the_manifest` — The two sections are ONE robot, so the files that make it so must be the same bytes.
- `src/reorient_gazebo/launch/reorient.launch.py` — Part 7, 172 lines, 2 defs
    - `generate_launch_description`
        - `spawner (nested)`

### `pick-place-7dof`

- `src/pnp_behavior/crosscheck.py` — Part 7, 278 lines, 2 defs
    - `chk`
    - `yaml_f`
- `src/pnp_behavior/pnp_behavior/arm_commander.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/arm_commander.py`
- `src/pnp_behavior/pnp_behavior/choreography.py` — Part 7, 326 lines, 16 defs
    - `_stations` — The two hand poses gripping the ends of an object at (cx, cy, cz), axis ``psi``.
    - `_n_for` — Sample count for a straight leg, from the larger of the two hands' travel.
    - `_leg` — Interpolate between two station pairs, EXCLUDING the start.
    - `approach_waypoints` — Hover above the lying object, then descend onto its two ends.
    - `lift_waypoints` — Straight vertical lift to carry height, starting FROM the grasp pose.
    - `yaw_waypoints` — THE YAW ALIGNMENT: both arms rotate the held object about the vertical.
    - `place_waypoints` — Lower from carry height to ``drop`` above the resting height.
    - `settle_waypoints` — The last few millimetres, AFTER the weld is released, fingers still closed.
    - `retreat_waypoints` — Lift the released hands straight up off the placed object, FROM the release pose.
    - `pick_legs` — The first half of a cycle, from the PARKED pose to the object held at carry height.
    - `place_legs` — The second half, from where the lift left the object to the PARKED pose.
    - `plan_inputs` — Per-waypoint finger closure, obstacles and search width for planning a half-cycle.
    - `cycle_halves` — Both halves of one cycle as legs, with the object at the nominal (reach, 0) - exactly
    - `full_cycle` — Every waypoint of one cycle, parked to parked, flattened - for offline validation.
    - `max_step` — Largest distance either hand moves between consecutive waypoints.
    - `is_continuous` — True if no hand jumps more than ``max_jump`` between consecutive waypoints.
- `src/pnp_behavior/pnp_behavior/collision.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/collision.py`
- `src/pnp_behavior/pnp_behavior/ik.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/ik.py`
- `src/pnp_behavior/pnp_behavior/motion.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/motion.py`
- `src/pnp_behavior/pnp_behavior/node_base.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/node_base.py`
- `src/pnp_behavior/pnp_behavior/task_node.py` — Part 7, 351 lines, 9 defs
    - class `TaskNode`
        - `__init__`
        - `object_params` — The shared keys, plus where it is picked and placed and what it is placed on.
        - `check_placed` — Where did it actually end up, split the way the shelf cares about.
        - `_object_shapes` — One object as obstacle shapes in the BASE frame: lying where the config says,
        - `_slot_fixture` — The fixture a world point is placed ON - the pedestal whose footprint holds it.
        - `plan_half` — Plan HALF a cycle as one continuous path, from where the arms are.
        - `cycle` — One object, floor to shelf, BOTH hands on it from the grasp to the shelf.
    - `main`
- `src/pnp_behavior/pnp_behavior/verify_node.py` — Part 7, 244 lines, 11 defs
    - `axis_from_quat` — Horizontal angle of the object's long axis, from its orientation quaternion.
    - `_matches` — Does this TF frame belong to the model called ``name``?
    - class `VerifyNode`
        - `__init__`
        - `_on_model_pose` — Primary source. Unambiguous: the topic name identifies the object.
        - `_on_poses` — Fallback source: the world-level scene-broadcaster stream.
        - `pose_of` — Best available pose, and where it came from. Primary wins.
        - `_first_check` — One-shot: say early whether ground truth is flowing, not at the end.
        - `_on_run`
        - `report`
    - `main`
- `src/pnp_behavior/pnp_behavior/wall_ref.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/wall_ref.py`
- `src/pnp_behavior/test/harness.py` — Part 8, 959 lines, 62 defs
    - `_ns` — A message-like object: attributes, default-constructed.
        - `__init__ (nested)`
    - class `_Vec`
        - `__init__`
    - class `_Quat`
        - `__init__`
    - class `_Pose`
        - `__init__`
    - class `_Twist`
        - `__init__`
    - class `_Logger`
        - `__init__`
        - `_emit`
        - `info`
        - `warn`
        - `error`
    - class `_Param`
        - `__init__`
    - class `_Pub`
        - `__init__`
        - `publish`
    - class `FakeNode` — Just enough rclpy.node.Node for the task node to construct and run.
        - `__init__`
        - `get_logger`
        - `get_clock`
        - `get_parameter`
        - `create_publisher`
        - `create_subscription`
        - `create_timer`
    - `install_stubs` — Put fake ROS modules into sys.modules BEFORE task_node is imported.
        - `mod (nested)`
    - `_fake_sleep`
    - `load_params` — Flatten the task_node block of the YAML the way ROS would present it.
    - `world_wall_faces` — The wall FACES the LiDAR actually sees, read from the world file.
        - `box (nested)`
    - class `FakeRobot` — A robot that is wrong in the ways the real one is, and right about nothing else.
        - `__init__`
        - `odom_msg`
        - `scan_msg`
        - `robot_pose_msg` — Where the base REALLY is - what Gazebo's PosePublisher reports.
        - `joint_msg`
        - `pose_msg`
        - `contacts_msg`
        - `feed`
        - `_grasp_midpoint` — Midpoint of the two grasp points, for deciding what is between the hands.
        - `_capture` — Freeze the object's CURRENT pose in the left hand's frame.
        - `span_deviation` — How far the right hand has moved from where it gripped, in the LEFT hand's frame.
        - `_carry` — Move any held object rigidly with the LEFT hand, from the pose captured at the grasp.
        - `_object_caps_base` — An object's capsules in the base frame, from where the fake says it really is.
        - `_fixture_boxes_base` — Every fixture in the base frame, from where the fake robot really is.
        - `_sweep` — Check the joint-space path of one arm trajectory against the objects and fixtures.
        - `on_publish`
        - `grasp_state_msg`
    - `run`
        - `reachable7 (nested)`
        - `spy_move (nested)`
        - `spy_yaw (nested)`
        - `on_pub (nested)`
        - `slot_of (nested)`
    - `main`
    - `evaluate`
        - `check (nested)`
- `src/pnp_behavior/test/test_task.py` — Part 8, 2059 lines, 97 defs
    - `_binding_half_width` — The widest part of the object that the FINGER PLATE can reach.
    - `test_fingers_do_not_gouge_into_the_object` — The finger's lower edge must not be driven into a curved shoulder.
    - `test_grip_holds_the_object_once_the_weld_is_released` — During the settle the weld is off, so friction alone carries the object.
    - `test_palm_clears_the_top_of_the_object` — The pickup lift: the palm was being driven into the object.
    - `_yaml_float` — Read a scalar out of the real config, so tests cannot drift from the run.
    - `_shelf_ramps` — Reconstruct every barrier's top surface from the SDF, in (radial, z).
    - `test_shelf_barriers_exist_on_every_slot` — Cylinders roll. Removing the barriers is not an acceptable fix.
    - `test_shelf_barriers_are_properly_chamfered` — No barrier may present a horizontal face or a square edge to the object.
    - `_node_src` — What the running node is made of: this section's task_node.py AND the shared
    - `_object_dict_keys` — The keys the node puts into each object's dict: the shared object_params() in
    - `test_contact_topics_use_the_name_gazebo_actually_publishes` — Gazebo IGNORES <topic> for contact sensors and names them itself.
    - `test_sensor_topics_and_subscriptions_agree` — Every topic the node subscribes to must be bridged, and vice versa.
    - `test_the_headless_harness_passes` — Runs the REAL task_node cycle against a fake robot, in this process.
    - `test_the_robot_cannot_see_its_own_arms` — The fault that made "rotate to an angle" fail for four days.
    - `test_the_lift_has_margin_for_the_aim_correction` — The regression that cost a run: the lift had FOUR mm of margin.
    - `test_the_object_list_agrees_everywhere` — Four files name the object set, and a mismatch is silent and expensive.
    - `test_task_node_sets_every_object_key_it_reads` — Guards the failure that killed section A outright.
    - `test_every_config_key_is_loaded_and_every_loaded_key_is_configured` — The config and the node must agree in BOTH directions.
    - `test_the_test_objects_match_the_shipped_config` — This file's OBJECTS dict must mirror targets.yaml.
    - `_world_corners` — All eight world corners of an SDF box whose pose is ``0 pitch yaw``.
    - `_shelf_boxes`
    - `test_barriers_do_not_reach_into_another_slot` — A barrier must not stand above the surface inside a NEIGHBOUR's landing zone.
    - `test_barriers_are_long_enough_to_cradle_their_object` — Shortening them to clear the neighbour must not leave them shorter than the
    - `test_barrier_is_tall_enough_to_stop_a_roll` — Escaping the slot means lifting the object's centre of mass by the crest height.
    - `test_hands_never_reach_barrier_height` — The fingers must not be able to touch a barrier - in EITHER axis.
    - `test_weld_is_released_before_the_object_can_touch_a_barrier` — A chamfer can only move an object that is free to move.
    - `_placed` — Centre and the two end points of an object once it is on the shelf.
    - `_s`
    - `_psi`
    - `_cycle` — Full cycle at this object's real pick yaw, placed tangential to its slot.
    - `_reachable7` — SEVEN-DOF reachability: SOME swivel and either shoulder solution solves it.
    - `test_every_waypoint_is_reachable`
    - `test_travel_pose_is_collision_free` — The check whose absence let the arms overlap from the moment the model loaded.
    - `test_the_trips_to_and_from_parked_are_planned_and_clear` — The controller interpolates in JOINT space between poses.
    - `test_grasp_tolerates_a_few_mm_of_pose_error` — The grip must survive the base settling a fraction of a degree off.
    - `test_travel_pose_is_compact_and_on_side`
    - `test_collision_model_agrees_with_the_ik` — The capsule model's kinematics must match ``ik.fk`` exactly.
    - `test_no_body_collides_anywhere_in_the_cycle` — Arm-arm, floor, base and mast at every waypoint of the plan the node makes.
    - `test_fingertips_stay_above_the_floor` — The specific failure that broke the first run, as its own check.
    - `test_arms_start_on_their_own_sides`
    - `test_path_is_continuous` — No waypoint-to-waypoint jump. A jump is a velocity step, i.e. a jerk.
    - `test_fingers_actually_reach_the_object` — ``close`` must put the finger face INSIDE the surface, not short of it.
    - `test_fingers_clear_the_object_while_descending`
    - `test_grip_points_lie_within_the_object`
    - `test_wall_gives_the_true_heading_from_any_orientation` — The measurement that replaces drifting odometry.
    - `test_wall_fix_survives_range_noise` — It has to beat the tolerance it is servoing to, or it buys nothing.
    - `test_wall_fix_rejects_rubbish_rather_than_guessing` — A bad fix must fail loudly. Silently returning a wrong heading is worse than
    - `test_corner_gives_the_full_pose_not_just_heading` — Heading alone was not enough.
    - `test_corner_fix_survives_noise`
    - `test_aim_correction_absorbs_the_residual_drift` — After recentring, the arm must cope with whatever drift is left.
    - `test_release_happens_above_the_resting_height` — The arm must not press the object into the shelf.
    - `test_pose_fix_is_never_partially_valid` — A pose fix must be a COMPLETE pose or absent - never a tuple holding None.
    - `test_aim_target_handles_a_missing_fix_without_crashing` — The decision that both runtime bugs lived in, tested directly.
    - `test_a_stale_pose_fix_is_worse_than_none` — Regression: a pose measured at one heading must never be reused after turning.
    - `test_the_arms_never_swap_ends` — E19, tested as a MECHANISM rather than at the shipped angles.
    - `test_grasp_detection_has_margin` — The runtime grip check infers contact from how far short the finger stalls.
    - `test_the_runtime_checks_are_actually_wired_in` — A check that is never called is worse than none - it reads as reassurance.
    - `test_yaw_alignment_actually_reaches_the_slot_angle` — The object must finish tangential, or the cradle chamfers cannot hold it.
    - `test_pick_yaws_are_inside_the_measured_envelope` — Rotating the axis away from tangential swings one end towards the robot.
    - `test_the_two_objects_bracket_tangential` — Both objects off the SAME side would only half-test the general path.
    - `test_config_axis_yaw_agrees_with_the_world_spawn_pose` — N5: if the config and the SDF disagree, every grasp is offset by the difference.
    - `test_config_grip_dz_matches_the_choreography_constant` — The choreography converts carry height to grasp height with its OWN constant.
    - `test_every_choreography_call_in_the_node_has_the_right_arity` — E23's class: a wrong argument list that only fails at runtime.
    - `test_waypoint_steps_are_bounded` — E7: a fixed sample count put 67.5 mm between waypoints on the 0.27 m lift.
    - `test_hands_stay_on_the_object_along_its_axis` — The palm is 0.040 long along the object's axis, so it must not hang off the end.
    - `test_the_rotating_object_clears_the_robot_and_placed_objects` — N2: yaw-rotating a held object sweeps a disc, not a point.
    - `test_carried_object_clears_an_already_placed_one` — The robot rotates with the object at the SAME radius the slots are on.
    - `test_placed_object_has_real_margin_on_its_pedestal` — A pedestal barely wider than the object dangles it off the edge.
    - `test_placed_objects_do_not_overlap` — Three objects on an arc need real separation.
    - `test_placed_objects_clear_the_robot_base` — A long object on an arc swings its ends inward; they must miss the base.
    - `test_placed_objects_sit_on_a_pedestal` — Every slot must actually have shelf under it.
    - `test_config_matches_this_file` — Guard against the config and the test drifting apart.
    - `test_the_arms_load_already_parked` — Every arm joint's initial_value must equal its travel-pose angle, and the gain
    - `test_every_gripper_command_is_as_wide_as_the_controller` — The gripper array must carry one value per joint the controller declares.
    - `_commanded_curl`
    - `_fixtures` — The fixtures the config gives the planner: name -> (centre, yaw rad, size), WORLD.
    - `_to_base`
    - `_shapes` — One object as the node models it, from a base facing heading ``h``.
    - `_slot`
    - `_planned` — Both halves of the cycle exactly as TaskNode.plan_half() makes them - the pick half
        - `others (nested)`
        - `at (nested)`
    - `test_shared_files_match_the_manifest` — The two sections are ONE robot. The files that make it so must be the same bytes.
    - `test_the_box_is_gripped_round_its_sides_not_at_its_top` — THE GAZEBO FAULT: the fingers closed at the box's top and held nothing. Two causes,
    - `test_every_wait_is_on_simulation_time` — The controllers run on /clock; a wait on the wall clock expires while the arm moves.
    - `test_the_node_assigns_every_attribute_it_reads` — E22/E23: an attribute read and never assigned is an AttributeError waiting mid-run.
    - `test_the_cycle_is_built_only_from_its_legs` — task_node builds its sequence ONLY through pick_legs() and place_legs(), and runs
    - `test_the_planner_is_given_the_world` — Every fixture and every known object reaches the planner, pinned at parked.
    - `test_every_height_is_measured_from_a_surface` — The grasp from the surface it lies on, the set-down from the surface it is put on, the
    - `test_the_fixtures_are_the_world` — Every fixture the planner avoids must be a collision box in the shelf model.
    - `test_the_wall_constants_are_the_faces_in_the_world` — wall_ref's planes must be the wall FACES in the shelf model: -0.45, not the -0.46
    - `test_no_planned_joint_move_spins_the_long_way` — Raw joint steps within the cap, and the halves start and end at parked.
    - `test_the_arms_keep_clear_of_the_world_along_the_real_path` — Along the path the controller really takes, joint-space interpolation included:
    - `test_the_arm_never_intersects_itself_on_the_plan` — Self-clearance on the plan the node makes, fingers as commanded.
    - `test_the_suction_carry_keeps_the_fingers_out_of_the_object` — Carrying on the cup, the pads sit 0-1 mm outside the surface; they squeeze again
    - `test_config_masses_are_the_models` — GRASP QUALITY and SUCTION lines are computed from these; they must be the real ones.
    - `test_the_pad_half_thickness_is_the_urdf` — motion.PAD_HALF sets the release opening and the carry ease; it must be the pad.
- `src/pnp_gazebo/launch/pnp.launch.py` — Part 7, 177 lines, 2 defs
    - `generate_launch_description`
        - `spawner (nested)`

### `perceive-7dof`

- `src/perceive_behavior/perceive_behavior/arm_commander.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/arm_commander.py`
- `src/perceive_behavior/perceive_behavior/choreography.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/choreography.py`
- `src/perceive_behavior/perceive_behavior/collision.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/collision.py`
- `src/perceive_behavior/perceive_behavior/detect.py` — Part 6, 110 lines, 2 defs
    - `object_specs` — Per-object colour window and model, from the node's parameters.
    - `detect` — Every configured object in one image: ``{name: detection}``.
- `src/perceive_behavior/perceive_behavior/flip_task.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/flip_task.py`
- `src/perceive_behavior/perceive_behavior/ik.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/ik.py`
- `src/perceive_behavior/perceive_behavior/looking.py` — Part 6, 19 lines, 0 defs
- `src/perceive_behavior/perceive_behavior/motion.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/motion.py`
- `src/perceive_behavior/perceive_behavior/node_base.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/node_base.py`
- `src/perceive_behavior/perceive_behavior/perception_node.py` — Part 6, 152 lines, 8 defs
    - class `_Stream` — One camera: its model, its detection settings, its output topic and its frame count.
        - `__init__`
    - class `PerceptionNode`
        - `__init__`
        - `_stream`
        - `on_info` — Take Gazebo's intrinsics, and say so if they are not the configured camera.
        - `on_image`
    - `main`
- `src/perceive_behavior/perceive_behavior/sense_task.py` — Part 6, 226 lines, 13 defs
    - `_fold` — An axis is a LINE: fold its angle to [0, pi).
    - `_median` — The median of detections of one object - position, a LINE's angle, and the state vote.
    - class `SenseTask` — FlipTask plus eyes: the cameras, the look pose, and the world as it was seen.
        - `__init__`
        - `_on_targets`
        - `sense` — A MEDIAN of fresh detections of one object, or None.
        - `sense_all` — Every object in ONE fresh set of frames: ``{name: median}`` for those seen whole.
        - `_look_move` — A joint-space move between the parked and the look pose, planned in full: the
        - `observe` — Arms out of the camera's view, a fresh median measurement, arms back to parked.
        - `observe_all` — observe() for every object in view at once: arms out, one set of frames, arms back.
        - `_world_of` — A base-frame detection as (world x, world y, world axis, upright).
        - `check_perception` — Is what the camera measured where Gazebo says the object is? CHECKS ONLY.
        - `_object_capsules` — One object as obstacle shapes in the BASE frame - from what the camera SAW.
- `src/perceive_behavior/perceive_behavior/task_node.py` — Part 6, 137 lines, 6 defs
    - class `TaskNode`
        - `__init__`
        - `object_params` — The shared keys, plus WHERE TO LOOK - a rough bearing, not a position.
        - `before_cycles` — SURVEY: look at every object once before touching any, so the planner knows them.
        - `cycle` — One object: sense it, decide, and stand it up with both hands if it is lying.
    - `main`
- `src/perceive_behavior/perceive_behavior/verify_node.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/verify_node.py`
- `src/perceive_behavior/perceive_behavior/vision.py` — Part 6, 400 lines, 21 defs
    - class `CameraModel` — A pinhole camera rigidly mounted on the base, pitched down about +y.
        - `__init__`
        - `from_fov` — Build from the SDF's ``<horizontal_fov>`` and image size.
        - `ray` — Unit-ish direction in BASE coordinates for the ray through pixel (u, v).
        - `to_plane` — Intersect the ray through (u, v) with the horizontal plane z = plane_z.
        - `to_pixel` — Project a base-frame point to pixels. Inverse of :meth:`to_plane`.
        - `in_frame` — Is a pixel inside the image, ``margin`` px clear of its edge?
        - `metres_per_pixel` — Approximate scale at the plane, for sanity checks and error budgets.
    - `convex_hull` — Convex hull of 2-D points, counter-clockwise, by the monotone chain.
        - `cross (nested)`
    - `moments` — Area moments of a polygon (its convex hull): ``(u, v, spread_long, spread_short, deg)``.
    - `_frame` — Orthonormal (along, across, third) axes of an object lying or standing.
    - `outline_points` — 3-D points whose projections' convex hull IS the object's silhouette.
    - `silhouette` — The object's silhouette in the image: (hull pixels, fully in frame?). None if unseen.
    - `centre_height` — The object's centre height on its surface - from the SURFACE, as everywhere.
    - `_solve` — Least-squares step for a small Gauss-Newton: (J^T J) dx = -J^T r.
    - `_angle_px` — Difference of two line directions (deg, folded to +/-90) as a pixel displacement at
    - `fit` — Turn an observed blob outline into the grasp-target contract.
        - `pose (nested)` — Fit (x, y) - and the axis, lying - from a starting direction; score the result.
        - `residual (nested)`
    - `observe` — A synthetic observation of a known pose: the blob outline a camera would see.
- `src/perceive_behavior/perceive_behavior/wall_ref.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/wall_ref.py`
- `src/perceive_behavior/test/harness.py` — Part 8, 1070 lines, 66 defs
    - `_ns` — A message-like object: attributes, default-constructed.
        - `__init__ (nested)`
    - class `_Vec`
        - `__init__`
    - class `_Quat`
        - `__init__`
    - class `_Pose`
        - `__init__`
    - class `_Twist`
        - `__init__`
    - class `_Logger`
        - `__init__`
        - `_emit`
        - `info`
        - `warn`
        - `error`
    - class `_Param`
        - `__init__`
    - class `_Pub`
        - `__init__`
        - `publish`
    - class `FakeNode` — Just enough rclpy.node.Node for the task node to construct and run.
        - `__init__`
        - `get_logger`
        - `get_clock`
        - `get_parameter`
        - `create_publisher`
        - `create_subscription`
        - `create_timer`
    - `install_stubs` — Put fake ROS modules into sys.modules BEFORE task_node is imported.
        - `mod (nested)`
    - `_fake_sleep`
    - `load_params` — Flatten the task_node block of the YAML the way ROS would present it.
    - `world_wall_faces` — The wall FACES the LiDAR actually sees, read from the world file.
        - `box (nested)`
    - class `FakeRobot` — A robot that is wrong in the ways the real one is, and right about nothing else.
        - `__init__`
        - `odom_msg`
        - `scan_msg`
        - `robot_pose_msg` — Where the base REALLY is - what Gazebo's PosePublisher reports.
        - `joint_msg`
        - `pose_msg`
        - `targets_msg` — One camera frame: every object's silhouette, arms as occluders, fitted.
        - `publish_targets`
        - `contacts_msg`
        - `feed`
        - `_grasp_midpoint` — Midpoint of the two grasp points, for deciding what is between the hands.
        - `_capture` — Freeze the object's CURRENT pose in the left hand's frame.
        - `span_deviation` — How far the right hand has moved from where it gripped, in the LEFT hand's frame.
        - `_carry` — Move any held object rigidly with the LEFT hand, from the pose captured at the grasp.
        - `_object_caps_base` — An object's capsules in the base frame, from where the fake says it really is.
        - `_fixture_boxes_base` — Every fixture in the base frame, from where the fake robot really is.
        - `_sweep` — Check the joint-space path of one arm trajectory against the objects and fixtures.
        - `on_publish`
        - `grasp_state_msg`
    - `world_objects` — The objects as the WORLD places them: name -> [x, y, z, roll, pitch, yaw].
    - `load_block` — load_params() for another node's block of the same file.
    - `run`
        - `reachable7 (nested)`
        - `spy_move (nested)`
        - `spy_yaw (nested)`
        - `spy_sense (nested)`
        - `on_pub (nested)`
    - `main`
    - `evaluate`
        - `check (nested)`
- `src/perceive_behavior/test/render.py` — Part 8, 129 lines, 5 defs
    - `_rays`
    - `_frame`
    - `_hit_box` — Slab test in the box's own frame. Returns (t, normal) with t = inf on a miss.
    - `_hit_cylinder` — Capped cylinder along frame[0]. Returns (t, normal).
    - `render` — RGB uint8 image. ``objects``: [(centre, axis_angle, upright, length, half_width,
- `src/perceive_behavior/test/test_perceive.py` — Part 8, 613 lines, 36 defs
    - `_src`
    - `_node_src` — What the running task node is made of: its own file, the shared seeing, the shared
    - `_cfg_block`
    - `_world_objects`
    - `test_camera_projection_inverts` — ``to_pixel`` and ``to_plane`` must be inverses, or every measurement is wrong.
    - `test_perception_recovers_every_pose_from_its_true_silhouette` — THE ROUND TRIP, on what the camera actually sees.
    - `test_a_standing_bottle_is_not_read_as_lying` — THE FAULT BEHIND THE CRASH, pinned. A flat rectangle at mid-height - what the old
    - `test_the_image_pipeline_finds_every_object` — THE WHOLE PATH ON AN IMAGE: colour threshold -> contour -> silhouette fit.
    - `_param_reader` — A get-parameter function over one node's block of the config (inline maps too).
    - `_hsv` — OpenCV HSV (H 0-180, S and V 0-255) of an RGB colour in 0-1.
    - `test_the_colour_windows_contain_the_models_and_exclude_the_robot` — Each object's HSV window must hold its colour lit AND in shade, and no window may
    - `test_the_camera_config_is_the_urdf` — Perception's camera must BE the camera in the URDF: pose, pitch, field of view, size.
    - `test_the_perception_node_loads_every_key_it_uses` — THE CRASH, as a test: detect() reads per-object keys that object_specs() must load.
    - `test_one_bad_frame_does_not_kill_perception` — An exception in the image callback must be logged and skipped, not leave spin().
    - `test_the_parked_arms_hide_the_view_and_the_look_pose_does_not` — WHY THE ARMS MOVE TO LOOK. Parked, the hands block sight lines to objects in front;
        - `worst (nested)`
    - `test_the_look_move_is_clear` — Parked -> look is a short joint-space line; checked in full, because it IS the path.
    - `test_stale_or_clipped_detections_are_refused` — Only frames taken after the arms moved and the base stopped, of the whole object.
    - `test_the_axis_gate_is_the_stand_up_envelope` — The node refuses what the shared stand-up cannot grasp: more than 20 deg off
    - `test_shared_files_match_the_manifest` — The IK, planner, primitives AND the stand-up are reorient's, byte for byte; the seeing
    - `test_the_stand_up_is_the_shared_one` — This section decides; the reorient section's code acts. No sequence of its own.
    - `test_the_node_assigns_every_attribute_it_reads`
    - `test_every_wait_is_on_simulation_time`
    - `test_the_config_holds_no_object_positions` — Where an object is, and how it lies, is for the camera to say.
    - `test_the_world_is_what_the_stand_up_was_verified_for` — The world puts the objects where the robot can look for them and stand them up:
    - `test_the_fixtures_are_the_world`
    - `test_the_wall_constants_are_the_faces_in_the_world`
        - `box (nested)`
    - `test_the_object_list_agrees_everywhere` — World, task, perception, verification, launch bridges and suction joints: one set.
    - `test_every_sensor_the_nodes_subscribe_to_is_bridged`
    - `_plan` — The stand-up of a perceived object, planned as the node plans it, with the standing
        - `base (nested)`
    - `test_the_stand_up_plans_for_every_lying_object_in_this_world` — The shared stand-up, at the perceived geometry, with THIS world round it: bodies clear,
    - `test_every_gripper_command_is_as_wide_as_the_controller`
    - `test_the_arms_load_already_parked`
    - `test_the_headless_harness_passes` — The REAL task node - survey, sense, decide, stand up - against a fake robot and camera.
- `src/perceive_gazebo/launch/perceive.launch.py` — Part 6, 182 lines, 2 defs
    - `generate_launch_description`
        - `spawner (nested)`

### `navigate-7dof`

- `src/navigate_behavior/navigate_behavior/arm_commander.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/arm_commander.py`
- `src/navigate_behavior/navigate_behavior/choreography.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/choreography.py`
- `src/navigate_behavior/navigate_behavior/collision.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/collision.py`
- `src/navigate_behavior/navigate_behavior/detect.py` — identical to `perceive-7dof/src/perceive_behavior/perceive_behavior/detect.py`
- `src/navigate_behavior/navigate_behavior/flip_task.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/flip_task.py`
- `src/navigate_behavior/navigate_behavior/ik.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/ik.py`
- `src/navigate_behavior/navigate_behavior/looking.py` — identical to `perceive-7dof/src/perceive_behavior/perceive_behavior/looking.py`
- `src/navigate_behavior/navigate_behavior/motion.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/motion.py`
- `src/navigate_behavior/navigate_behavior/navigation.py` — Part 6, 296 lines, 16 defs
    - `norm`
    - `seg_point` — Distance from point p to segment ab, in the plane.
    - `seg_seg` — Distance between segments ab and cd, in the plane.
        - `cross (nested)`
    - `footprint` — An object on the floor as ``(end_a, end_b, radius)``: its axis, or a point standing.
    - `approach_poses` — The two base poses that put the object ``reach`` dead ahead, its axis across the reach.
    - `point_clearance` — ``(object gap, wall gap, nearest object)`` for the base centred at p.
    - `segment_clearance` — point_clearance() over the whole straight drive from p to q (walls: a half-plane's
    - `_ring` — Candidate waypoints: a ring round every obstacle, just outside its inflated capsule.
    - `plan_route` — The shortest route of straight legs from start to goal, every leg clear of every object
        - `ok (nested)`
    - `route_length`
    - `route_clearance` — The tightest object and wall gaps along a route, and the object that sets the first.
    - `plan_approach` — Choose the side to stand up ``name`` from, and the route there.
    - `drive_command` — One step of driving to a point: ``(v, w, along, lateral)``; ``v == 0`` means arrived.
    - `park_error` — How far a MEASURED object (base frame) is from the park: (reach error, bearing, axis dev).
- `src/navigate_behavior/navigate_behavior/node_base.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/node_base.py`
- `src/navigate_behavior/navigate_behavior/perception_node.py` — identical to `perceive-7dof/src/perceive_behavior/perceive_behavior/perception_node.py`
- `src/navigate_behavior/navigate_behavior/room_ref.py` — Part 6, 240 lines, 9 defs
    - class `Room` — A rectangular room: the FACES of its four walls, ``x_min < x < x_max``, ``y_min < y < y_max``.
        - `__init__`
        - `wall_distance` — Distance from a point to the NEAREST wall face (negative outside the room).
        - `cast` — The first wall a ray meets: ``(index, range, hit point)`` or None.
    - `_lidar`
    - `_assign` — Returns per wall index the LiDAR-frame points that belong to it, predicted from ``pose``.
    - `_solve` — Fit each wall, agree a heading, solve the position. ``(pose, info)`` or ``(None, info)``.
    - `pose_in_room` — Full robot pose ``(x, y, heading)`` in ``room`` from one scan. ``(pose, info)``.
    - `synth_scan` — A synthetic 360-degree scan of the room from ``pose`` - what the LiDAR would return.
- `src/navigate_behavior/navigate_behavior/sense_task.py` — identical to `perceive-7dof/src/perceive_behavior/perceive_behavior/sense_task.py`
- `src/navigate_behavior/navigate_behavior/task_node.py` — Part 6, 626 lines, 26 defs
    - class `TaskNode`
        - `__init__`
        - `fit_pose` — Whichever of the room's walls are in view, predicted from the last fix carried
        - `pose_estimate` — Where the base is NOW: the last wall fix moved on by the odometry since it.
        - `_fix_quick` — One fit of the newest scan, for the drive loop: no retries, no pause, no log line.
        - `_frame`
        - `_to_base` — As node_base's, but without a fix it falls back to the CARRIED fix, not raw
        - `_to_world`
        - `nav_obstacles` — Every known object's footprint on the floor, in the world: standing where this node
        - `_stop`
        - `drive_to` — Drive to a point, closed on the wall fix, steering onto it; stop when there.
        - `go_to` — Plan a route to ``xy`` clear of every known object and the walls, drive it leg by leg
        - `drive_straight` — Straight ahead (or back, ``dist < 0``) along the current heading, slowly.
        - `_far_tol` — What the mast camera is good for at range r (m): mm and deg. Measured offline
        - `camera_note` — Which camera can see it whole from here, and say so.
        - `scan_room` — SCAN: every heading, arms out, the mast camera; the most central whole view of each
        - `cycles` — Scan, stand up every lying object nearest first, go back and scan again - until a
        - `vantage_points` — Where to scan from next when something was not seen: beside each object that could be
        - `run_cycle` — node_base's guarded cycle - and then, however it ended, make sure the base is not
        - `return_home` — Back to where the run began - the scan point, facing the way it started.
        - `_report_park` — Where the object REALLY is relative to the base, from ground truth. CHECKS ONLY.
        - `_look` — Observe with one camera and place the result in the world; None if not seen whole.
        - `_park_pose` — The park pose on the side the base is already on (nearest ``heading``).
        - `_drive_to_park` — From about the staging distance to the park pose, from the LATEST measurement.
        - `cycle` — One lying object: approach it in stages, park, stand it up, back up.
    - `main`
- `src/navigate_behavior/navigate_behavior/verify_node.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/verify_node.py`
- `src/navigate_behavior/navigate_behavior/vision.py` — identical to `perceive-7dof/src/perceive_behavior/perceive_behavior/vision.py`
- `src/navigate_behavior/navigate_behavior/wall_ref.py` — identical to `reorient-7dof/src/reorient_behavior/reorient_behavior/wall_ref.py`
- `src/navigate_behavior/test/harness.py` — Part 8, 1230 lines, 72 defs
    - `_ns` — A message-like object: attributes, default-constructed.
        - `__init__ (nested)`
    - class `_Vec`
        - `__init__`
    - class `_Quat`
        - `__init__`
    - class `_Pose`
        - `__init__`
    - class `_Twist`
        - `__init__`
    - class `_Logger`
        - `__init__`
        - `_emit`
        - `info`
        - `warn`
        - `error`
    - class `_Param`
        - `__init__`
    - class `_Pub`
        - `__init__`
        - `publish`
    - class `FakeNode` — Just enough rclpy.node.Node for the task node to construct and run.
        - `__init__`
        - `get_logger`
        - `get_clock`
        - `get_parameter`
        - `create_publisher`
        - `create_subscription`
        - `create_timer`
    - `install_stubs` — Put fake ROS modules into sys.modules BEFORE task_node is imported.
        - `mod (nested)`
    - `_fake_sleep`
    - `load_params` — Flatten the task_node block of the YAML the way ROS would present it.
    - `room_from_world` — The room's wall FACES, read from the WORLD FILE - not from the config the node reads, so
    - class `FakeRobot` — A robot that is wrong in the ways the real one is, and right about nothing else.
        - `__init__`
        - `odom_msg` — What the WHEELS say - not where the base is.
        - `scan_msg` — The room's walls from where the base REALLY is. A new message only when it moved.
        - `arms_parked`
        - `advance` — Move the base on by ``dt`` simulated seconds at the held velocity.
        - `footprints` — Every object's footprint on the floor, from where the fake says it truly is.
        - `_track_clearance`
        - `robot_pose_msg` — Where the base REALLY is - what Gazebo's PosePublisher reports.
        - `joint_msg`
        - `pose_msg`
        - `targets_msg` — One frame of one camera: every object's silhouette, arms and objects as occluders.
        - `publish_targets`
        - `contacts_msg`
        - `feed`
        - `_grasp_midpoint` — Midpoint of the two grasp points, for deciding what is between the hands.
        - `_capture` — Freeze the object's CURRENT pose in the left hand's frame.
        - `span_deviation` — How far the right hand has moved from where it gripped, in the LEFT hand's frame.
        - `_carry` — Move any held object rigidly with the LEFT hand, from the pose captured at the grasp.
        - `_object_caps_base` — An object's capsules in the base frame, from where the fake says it really is.
        - `_fixture_boxes_base` — Every fixture in the base frame, from where the fake robot really is.
        - `_sweep` — Check the joint-space path of one arm trajectory against the objects and fixtures.
        - `on_publish`
        - `grasp_state_msg`
    - `world_objects` — The objects as the WORLD places them: name -> [x, y, z, roll, pitch, yaw].
    - `load_block` — load_params() for another node's block of the same file.
    - `run` — One whole run, first scan to last. ``layout`` overrides the world file's object poses:
        - `reachable7 (nested)`
        - `spy_move (nested)`
        - `spy_yaw (nested)`
        - `frames (nested)`
        - `spy_sense (nested)`
        - `spy_sense_all (nested)`
        - `spy_run_cycle (nested)`
        - `on_pub (nested)`
    - `main`
    - `evaluate`
        - `check (nested)`
- `src/navigate_behavior/test/mutate.py` — Part 8, 112 lines, 2 defs
    - `has_cv`
    - `main`
- `src/navigate_behavior/test/render.py` — identical to `perceive-7dof/src/perceive_behavior/test/render.py`
- `src/navigate_behavior/test/test_navigate.py` — Part 8, 1042 lines, 59 defs
    - `_src`
    - `_node_src` — What the running task node is made of: its own file, the shared seeing, the shared
    - `_cfg_block`
    - `_world_objects`
    - `test_camera_projection_inverts` — ``to_pixel`` and ``to_plane`` must be inverses, or every measurement is wrong.
    - `test_perception_recovers_every_pose_from_its_true_silhouette` — THE ROUND TRIP, on what the camera actually sees.
    - `test_a_standing_bottle_is_not_read_as_lying` — THE FAULT BEHIND THE CRASH, pinned. A flat rectangle at mid-height - what the old
    - `test_the_image_pipeline_finds_every_object` — THE WHOLE PATH ON AN IMAGE: colour threshold -> contour -> silhouette fit.
    - `_param_reader` — A get-parameter function over one node's block of the config (inline maps too).
    - `_hsv` — OpenCV HSV (H 0-180, S and V 0-255) of an RGB colour in 0-1.
    - `test_the_colour_windows_contain_the_models_and_exclude_the_robot` — Each object's HSV window must hold its colour lit AND in shade, and no window may
    - `_xacro_props`
    - `test_the_cameras_are_the_urdf` — Perception's two cameras must BE the URDF's: pose, pitch, field of view, image size -
        - `val (nested)`
    - `test_the_perception_node_loads_every_key_it_uses` — THE CRASH, as a test: detect() reads per-object keys that object_specs() must load.
    - `test_one_bad_frame_does_not_kill_perception` — An exception in the image callback must be logged and skipped, not leave spin().
    - `test_the_parked_arms_hide_the_view_and_the_look_pose_does_not` — WHY THE ARMS MOVE TO LOOK. Parked, the hands block sight lines to objects in front;
        - `worst (nested)`
    - `test_the_look_move_is_clear` — Parked -> look is a short joint-space line; checked in full, because it IS the path.
    - `test_stale_or_clipped_detections_are_refused` — Only frames taken after the arms moved and the base stopped, of the whole object.
    - `test_the_axis_gate_is_the_stand_up_envelope` — The node refuses what the shared stand-up cannot grasp: more than 20 deg off
    - `test_shared_files_match_the_manifest` — The IK, planner, primitives AND the stand-up are reorient's, byte for byte; the seeing
    - `test_the_stand_up_is_the_shared_one` — This section decides; the reorient section's code acts. No sequence of its own.
    - `test_the_node_assigns_every_attribute_it_reads`
    - `test_every_wait_is_on_simulation_time`
    - `test_the_config_holds_no_object_positions` — Where an object is, how it lies, even which way to look for it: the scan says.
    - `test_the_world_spreads_the_objects_out` — The job as asked: the robot and its three objects far apart. From the scan point every
    - `test_the_fixtures_are_the_world`
    - `_room`
    - `test_the_room_is_the_world` — The config's room is the FACES of the world's walls - what the LiDAR hits - not their
        - `box (nested)`
    - `test_the_object_list_agrees_everywhere` — World, task, perception, verification, launch bridges and suction joints: one set.
    - `test_every_sensor_the_nodes_subscribe_to_is_bridged`
    - `_world_obstacles` — The world's objects as the route planner sees them: footprints, lying or standing.
    - `_park` — Where the node parks for ``name``: the approach it would choose from the scan point.
    - `_plan` — The stand-up of a perceived object, planned as the node plans it, AT THE PARK POSE the
        - `base (nested)`
    - `test_the_stand_up_plans_for_every_lying_object_in_this_world` — The shared stand-up at every park pose the node drives to, with THIS room round it:
    - `test_every_gripper_command_is_as_wide_as_the_controller`
    - `test_the_arms_load_already_parked`
    - `test_the_room_fix_finds_the_pose_anywhere_in_the_room` — From anywhere in the room, at any heading, from a prior 8 cm and 8 deg out, with 3 mm of
    - `test_the_room_fix_ignores_clutter_and_refuses_what_it_cannot_place` — Something at LiDAR height that is not a wall is dropped, not fitted; a scan with only
    - `test_the_mast_camera_measures_across_the_room` — The shared silhouette fit, through the MAST camera, over the range it is trusted on:
    - `_whole`
    - `test_the_camera_ranges_are_what_the_approach_uses` — WHY THE APPROACH HAS A BLIND LEG, measured. With the arms in the look pose:
    - `test_the_look_pose_clears_the_mast_camera_above_far_v_max` — The mast camera's cut-off row IS where the look-pose arms begin: no ray above it meets an
        - `blocked (nested)`
    - `test_the_image_pipeline_finds_objects_across_the_room` — THE WHOLE PATH ON A MAST-CAMERA IMAGE: a ray-cast of objects metres away, the look-pose
    - `test_an_object_partly_behind_another_is_refused_and_the_front_one_kept` — A standing box half behind the bottle, seen from across the room: the box's blob is cut
    - `test_a_blob_into_the_arm_band_is_clipped` — detect() refuses a blob that reaches below far_v_max, as it refuses one at the edge - an
    - `test_the_parked_arms_are_inside_the_base_below_object_height` — THE FOOTPRINT THE ROUTES USE. Against objects the robot is its base: every part of the
    - `test_a_park_pose_puts_the_object_where_the_stand_up_was_verified` — From either side, for any object anywhere at any axis: the object REACH dead ahead with
    - `test_routes_keep_clear_and_go_round` — A route never brings the base edge within OBJECT_CLEAR of an object, nor the parked arms
    - `test_every_lying_object_in_this_world_can_be_approached` — From the scan point, each lying object has a side to be stood up from, a clear look
    - `test_the_drive_law_arrives_without_overshooting` — Driven by drive_command() on a differential base at 20 Hz, from offsets and headings a
    - `test_the_scan_sees_the_whole_room` — The scan headings and the mast camera's field of view leave no bearing unseen: every
    - `test_the_base_only_drives_with_the_arms_parked` — Every move of the base starts from the parked pose: the approach parks the arms before
    - `test_the_backup_clears_the_object_before_any_turn` — After a stand-up the object stands REACH ahead; turning there would sweep the parked
    - `test_the_headless_harness_passes` — The REAL task node - scan, drive, look, park, stand up, rescan - against a fake robot
- `src/navigate_gazebo/launch/navigate.launch.py` — Part 6, 184 lines, 2 defs
    - `generate_launch_description`
        - `spawner (nested)`

*1881 distinct defs in 88 distinct files.*
