# 09. Glossary (plain English)

| Term | Meaning in this project |
| --- | --- |
| BTP | B.Tech Project, the final-year project at IIT Patna |
| Bimanual | Using two arms/hands together on one task |
| DOF (degrees of freedom) | Number of independent joints an arm can move. A 6-DOF arm can place its hand at any position and orientation in its reach (with limits); a 7th joint adds redundancy |
| Redundant arm / swivel angle (psi) | A 7-DOF arm can keep the hand fixed while the elbow swings around a circle; the swivel angle picks the elbow position on that circle. Used to dodge collisions |
| j2b (shoulder roll) | The extra 7th joint in the repo arm. Locking it gives the 6-DOF variant tested in November |
| Joint naming | Repo: j1 yaw, j2 shoulder pitch, j2b shoulder roll, j3 elbow, j4 wrist roll, j5 wrist pitch, j6 tool roll. EXP-D motor tables: j0 yaw, j1 shoulder pitch, j2 elbow, j3-j5 wrist |
| Yaw / pitch / roll | Rotation about a vertical axis (turning left-right) / about a sideways axis (nodding) / about the forward axis (twisting) |
| End effector (EE) | The tool at the arm's tip: here a two-finger hand with pads, curling fingertips and suction cups |
| Gripper finger effort | Maximum force a finger motor pushes with. Left hand 6 N per finger (grips), right hand 1.5 N (supports) |
| Pad friction (mu) | Friction coefficient between pad and object. Friction force = mu x squeeze force. Gazebo uses the lower of the two surfaces' mu |
| Break-away torque | Torque needed to start turning a bottle cap; design value 0.2 N m (real caps ~1 N m+, unsourced) |
| FK (forward kinematics) | Given joint angles, compute where the hand is |
| IK (inverse kinematics) | Given where the hand must be, compute joint angles. The repo uses closed-form IK (exact formulas, ~50 us per solve) rather than iterative Jacobian methods |
| Jacobian / DLS | Matrix linking joint speeds to hand speed; damped least squares is an iterative IK method |
| Workspace / workspace coverage | The set of places an arm can reach. Coverage here = fraction of object placements on the test grid where the task can be planned |
| Placement grid | Object positions tested: x 0.20-0.40 m, y -0.10..+0.10 m in 25 mm steps (81 positions, inferred count) |
| Clearance | Smallest gap between two bodies; negative = they overlap (collision). Pass rule in EXP-B/C: >= 2 mm |
| Self-collision / arm-arm collision | An arm hitting its own body/base/mast vs hitting the other arm. Sharing motion info can only help arm-arm |
| Capsule vs mesh collision model | Capsule = each link approximated as a pill shape (fast, conservative, can report fake collisions); mesh = real CAD shape |
| Planner P0 / P1 / P2 | P0 each arm alone; P1 leader-follower; P2 joint search over both arms |
| Coordination modes seq / lf / joint | EXP-H: take turns on one timeline / leader-follower / plan all 14 joints together |
| Waypoint | One pose in a planned motion; motion = sequence of waypoints with interpolated steps |
| Pre-grasp | A pose 50 mm back from the grasp, approached in a straight line |
| URDF / xacro | XML robot description (links, joints, masses, collision shapes); xacro is a macro language that generates URDF |
| SDF | Gazebo's world/model file format (objects, scenes, physics settings) |
| MJCF | MuJoCo's model format |
| ROS 2 (Jazzy) | Robot Operating System 2, middleware for robot software |
| Node | One running ROS 2 program (task_node, verify_node, perception_node) |
| Topic | Named message channel nodes publish/subscribe to (e.g. `/cmd_vel`, `/joint_states`) |
| Launch file | Python file that starts the simulator and all nodes together |
| colcon | ROS 2 build tool; each section folder is a colcon workspace |
| ros_gz_bridge | Connects Gazebo topics to ROS 2 topics |
| Controller (ros2_control) | Software that drives joints, e.g. JointTrajectoryController follows a joint path |
| Gazebo (Harmonic / Sim 8) | Physics robot simulator used with ROS 2 |
| DART | The physics engine Gazebo used here. Coulomb joint friction makes joints weld (stick) in it, which blocked a realistic cap model |
| Bullet | Alternative physics engine; gave bad readings in the EXP-I cap test |
| MuJoCo | Fast physics simulator from Google DeepMind, good contact modelling; used for the Sep design loop and Nov contact scenes |
| DetachableJoint | Gazebo plugin that rigidly attaches an object to a link. The Oct repo used it for "suction", so suction was not really simulated |
| Ground truth | The simulator's exact object poses; verify_node scores runs from it (a real robot would not have this) |
| Harness | Repo test that runs the real task node against a fake robot without ROS/Gazebo |
| Contact sheet | 12 frames from a video in one image, used for frame-by-frame review |
| SLAM | Simultaneous Localisation And Mapping: building a map while locating the robot in it. The old Kobuki SLAM code was lost; the repo uses LiDAR wall fitting in a known room instead |
| LiDAR | Laser distance scanner (2D here) |
| Odometry | Estimating motion from wheel rotation; drifts over time |
| Kobuki | Small two-wheeled robot base (TurtleBot2), 2.35 kg, rated payload 5 kg (4 kg on carpet) |
| Payload | Load the base can carry on top of itself. Whether the Kobuki's 5 kg counts the robot's own arms is part of the load audit (yes: arms and electronics are added load) |
| Support polygon | The shape formed by the base's ground contacts (wheels and casters). The robot tips if its combined centre of mass leaves it |
| COM / CoG | Centre of mass / gravity |
| Tip-over margin | Distance of the COM inside the support polygon edge; negative = tips |
| Caster | Small passive ball/wheel at front and back of the Kobuki; front caster at x = +0.115 m from centre |
| Counterweight / ballast | Extra mass at the back to move the COM rearward |
| Outrigger | Fold-out foot that widens the support polygon during manipulation |
| Reach limit (Option B) | Planner rule: do not extend a loaded hand beyond 225 mm, so the robot cannot tip |
| Servo | Motor with built-in position control (Feetech STS, Dynamixel XM540 in earlier designs) |
| Stepper motor | Motor that moves in fixed steps; needs a driver (TB6600/DRV8825 class). NEMA17/NEMA23 are frame sizes (1.7 in / 2.3 in faces) |
| NEMA23 (Accu NEMA23-56-3-1.8) | The lab's stepper; 56 mm body, 1.8 deg step; assumed 1.2 N m hold, 0.70 kg |
| Holding torque / continuous torque / stall torque | Max static torque of a stepper / torque a motor can give indefinitely / torque at which it stops |
| Gear ratio (15:1) | Output turns once for 15 motor turns; torque multiplied ~15x (minus losses) |
| Cycloidal gear (drive) | Compact high-ratio reducer: an eccentric shaft wobbles a lobed disc against a ring of pins; output pins take the slow rotation. For a single stage with pins = lobes + 1, the ratio is the lobe count if the pin ring is fixed, or the pin count if the disc is held and the pin ring is the output (standard result). This is why "14 lobes" gives the open "14:1 vs 15:1" question, which depends on which part of j1 is fixed |
| Eccentricity (e) | Offset of the wobble in a cycloidal drive; realistic ~1-2 mm here |
| Eccentric bearing | Bearing on the eccentric shaft; it carries the gear's large radial load and failed the strength check on all joints |
| Output pins / dowel pins | Pins transferring disc rotation to the output; steel dowels pass, printed pins fail on several joints |
| Safety factor (SF) | Strength / load. SF 1.5 required here; < 1 means it breaks |
| FEA | Finite Element Analysis: computer stress analysis of a part |
| PLA / ABS | Common 3D-printing plastics |
| GT2 belt / Dyneema cable | Timing belt and strong cable used to move motors away from joints (EXP-E2 Option A) |
| Parallel / base-mounted actuators | Motors placed at the shoulder/base driving joints through belts or linkages, to lighten the arm |
| STEP / DXF | 3D CAD exchange format / 2D drawing format, for SolidWorks |
| Hermes | The coding agent (Opus lead + Haiku workers) that ran experiments |
| RC session | Remote Control Claude Code session running on Jayanth's PC |
| Coordinator | The cloud Claude that wrote specs and reports |
| Spec | Experiment instructions with question, method and pass rule fixed before results |
| ANALYTIC ONLY / VIDEO-BACKED | Labels required by the video evidence rule |
