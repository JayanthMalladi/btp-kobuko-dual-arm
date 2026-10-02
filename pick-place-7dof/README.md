# pick-place-7dof — Section A on the 7-DOF robot

> **CURRENT STATE, 28 Sep.** Both arms pick each object up off the floor, carry it, yaw-align it and
> set it down lying in its slot on the shelf, **now 0.100 m high** (was 0.170). The same robot as
> `reorient-7dof`, and now the same code: the IK, the path planner, the localisation, the parked pose
> and **every task primitive are shared byte for byte** with reorient-7dof, perceive-7dof and
> navigate-7dof (`SHARED_FILES.sha256`, the "all" group; each suite fails if a copy drifts). Offline: 77 checks, harness 44/44 with all three objects. **Not yet run in Gazebo.**
>
> ```bash
> cd src/pnp_behavior && python3 test/test_task.py && python3 test/harness.py && cd -
> rm -rf build install log        # URDF, world, shelf, config and code all changed
> colcon build --symlink-install && source install/setup.bash
> QT_QPA_PLATFORM=xcb ros2 launch pnp_gazebo pnp.launch.py
> ```

## Why the fingers closed at the top of the blue box

Two causes, both fixed:

1. **The box's fingertips curled into its sides.** The node never read which objects are flat, so the
   distal phalanx curled on the box as it does on the bottle and can, drove into the flat face and held
   the pads off it. The node now reads `round:` per object (the box is `false`) and prints
   `JAW [box]: flat cross-section -> distal curl DISABLED`.
2. **The fingers closed before the hands arrived.** Every wait was on the wall clock with a 2 s grace,
   on a laptop that simulates below real time, and the hover and the descent were one trajectory with
   nothing waiting for the arms. Now: waits on simulation time; the hover is its own move; the arms
   **settle** at the hover and again at the grasp (`ARMS SETTLED`, to 0.004 rad ≈ 2 mm) before the
   fingers close.

## What else changed, matching reorient-7dof

* **Shared code**: `ik.py`, `collision.py`, `arm_commander.py`, `wall_ref.py`, `motion.py` (parked
  pose, planned trips to and from it, grip geometry), `node_base.py` (every task primitive). This
  `task_node.py` holds only what is particular to pick and place.
* **Localisation 10 mm off → exact.** The wall constants were the wall centres (-0.46), not the faces
  the LiDAR sees (-0.45). The robot now publishes its ground-truth pose and `LOCALISATION CHECK`
  compares the wall fit with it every cycle; `CENTRING` measures the grasp against the truth.
* **Planned, never jumped.** Each half of the cycle is one continuous plan: parked → hover → grasp →
  lift, then (after the base turns) carry → yaw → lower → settle → rise → **parked**. The old blind
  joint-space jump home is gone. Joints are measured by raw travel, so none can spin the long way round.
* **The world is in the planner**: the walls and the shelf pedestals as exact boxes, the other objects
  (lying, or already on the shelf) as exact cylinders and boxes. `CLEARANCE` lines per object per half.
* **Suction grasp, as reorient**: close to contact, ease off while carrying, squeeze again before the
  release, settle the last 16 mm on friction.
* **Letting go without touching the barriers**: open just 4 mm clear of the object with the tips
  straight, rise until the fingertips are 60 mm above it (derived, not a fixed 60 mm), then open fully.
* Heights are **from surfaces**: `surface_z` (floor), `place_surface_z` (shelf top), `cz` above either.
* Recentring kept, Ctrl-C clean, suction cups actually built in the URDF, masses from the models.

## Verified offline

```
test_task.py   77 pass, 0 fail          harness.py  44 / 44 (bottle, can, box, return home)
plans: pick half 25 waypoints, place half 28-31, ~1 s each here
body >= +24 mm (floor at the grasp), arm-arm >= +87 mm, largest joint step 26 deg
swept paths: other objects >= +33 mm, pedestals >= +24 mm, walls >= +50 mm,
             the object just placed: arms >= +44 mm rising off it, whole arm >= +80 mm on the way home
```

Broken on purpose and caught: box curl ungated, no settle at the hover, opening fully at the release,
a wall-clock wait, no fixtures given to the planner, the rise computed wrongly, a stale shelf height in
the config, the planned trip home removed.

**Read in the Gazebo log:** `JAW [box]: ... DISABLED`; `ARMS SETTLED ... settled` twice per object;
`GRIP CHECK ... both hands in contact`; `LOCALISATION CHECK ... accurate`; no `arms did not converge`;
`PLACE CHECK ... seated`; the verify table at the end.

---

# Section A — Fixed-Base Bimanual Pick and Place

ROS 2 Jazzy + Gazebo Harmonic. The first of three sections:

| Section | Scope | Status |
|---|---|---|
| **A** | fixed base, known object positions, pick and place, **no reorientation** | this package |
| B | + mid-air reorientation (place objects upright) | later |
| C | + perception (positions come from the camera, objects still in reach) | later |
| D | + navigation and shelf docking (objects out of reach) | later |

Section C and D are deliberately separate. Bundling perception and navigation
makes their failures indistinguishable — a camera ranging bug looks exactly like
an odometry bug, which cost several debugging rounds on the previous build.

## What section A does

The base **never translates**. It only rotates in place to face a target. For
each of three objects lying on the floor:

```
face the object → hover → descend → weld → close fingers → lift
→ face the shelf slot → move in → lower → release → retreat → travel pose
```

There is **no perception** (targets come from config) and **no reorientation**
— each object is placed in the orientation it was picked up in, so a bottle
lying on the floor ends up lying on the shelf. That is intended for this
section.

## Build and run

```bash
cd ~/Desktop/project/pick-place
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

ros2 launch pnp_gazebo pnp.launch.py                  # run the task
ros2 launch pnp_gazebo pnp.launch.py autostart:=false # sim only, task idle
```

`--symlink-install` matters: without it, edits to xacro or yaml files do not
reach the running robot until you rebuild, and you end up debugging a stale
copy.

## Success is a number, not a video

`verify_node` reads the objects' **actual poses** out of Gazebo and scores the
run. At the end you get:

```
================================================================
SECTION A VERIFICATION - actual object poses vs expected
================================================================
  bottle       PASS  at (-0.279, +0.101, 0.204)  expected (-0.282, +0.103, 0.205) ...
  can         PASS  ...
  box          FAIL  at (...) off by 0.134 m horizontally, ...
----------------------------------------------------------------
  RESULT: 2/3 objects placed correctly
================================================================
```

Tolerances are 0.07 m horizontal and 0.05 m vertical, set in
`pnp_behavior/config/targets.yaml`. This same node becomes the regression test
for sections B–D; only the expected poses change.

## Offline validation — run this before every launch

```bash
cd src/pnp_behavior && python3 test/test_task.py
```

No ROS, no Gazebo. Eight checks, including two that encode the failure modes of
the previous build:

- `test_arms_never_cross_the_centreline` — every left-hand target stays in +y
  and every right-hand target in −y, with ≥3 cm between them
- `test_travel_pose_is_compact_and_high` — the folded arms stay inside the
  0.1775 m base radius, so rotating in place cannot clip an object
- plus FK/IK round-trip, reachability of **every** task waypoint, the wrist-roll
  finger alignment, the dead-zone size, and that section A never changes an
  object's orientation

## Design decisions and why

**Lateral grasp topology.** Objects lie with their long axis *across* the reach
direction and each arm takes one end:

```
   left hand                right hand
       v                        v
   ====[========object========]====
```

The previous design sent both hands to the centreline, so both arms had to
reach across it, shared one volume and collided. That is a topology problem, not
something tuning can fix. With this layout the left arm stays in +y and the
right in −y and they can never converge.

**5 DOF: a wrist roll was added.** On a 4-DOF arm the finger closing direction
is not independently controllable — it is fixed by wherever the hand has to be —
so the grippers could only pinch objects at one particular orientation. The roll
axis passes through the grasp point, so it moves nothing: the analytic IK solves
position and pitch exactly as before and the roll is appended
(`q5 = axis_angle − q1`). Zero added IK complexity. This is also what makes
section C tractable, where objects lie at arbitrary angles.

**Elbow limit 115° → 145°.** The old limit left a dead sphere of radius 0.174 m
in front of each shoulder, right where the work happens. 145° is what slim links
plus a wrist servo realistically fold to and it halves that to 0.096 m.

**Arm separation 17.75 → 26 cm, shoulder 18 → 24 cm.** Independent lateral lane
per arm and a more vertical approach to the floor. Mounts sit at radius
0.143 m — still inside the 0.1775 m deck.

**The grasp is a rigid `DetachableJoint`**, per the design sheet. Two orderings
are load-bearing and must not be swapped back:

1. the weld is created **before** the fingers close — a weld captures whatever
   relative pose exists when it is made, so closing first nudges the object and
   the weld freezes that error;
2. the fingers close to a small **clearance**, not into contact — the weld
   already holds the object, and pressing fingers into a body welded to the same
   palm is a redundant constraint that makes the solver fight itself.

**Control values** (validated in simulation): tracking gain 1.9, joint damping
0.7, controller rate 200 Hz. These four plus the waypoint duration form one
coupled set — 1.0 is too slow to converge and 4.0+ saturates the joint velocity
limit and rings. Change them together.

## Layout

Everything sits at radius 0.30 m, the verified sweet spot of the reach envelope.
Because the robot turns to face each target, every grasp uses the *same*
base-frame geometry — object at (0.30, 0) with a lateral axis.

| Target | Azimuth | World (x, y) |
|---|---|---|
| bottle | 0° | (0.300, 0.000) |
| can | +55° | (0.172, 0.246) |
| box | −55° | (0.172, −0.246) |
| shelf slot: bottle | 160° | (−0.282, +0.103) |
| shelf slot: can | 180° | (−0.300, 0.000) |
| shelf slot: box | 200° | (−0.282, −0.103) |

Objects are 55° apart so an arm reaching one cannot touch another. Shelf slots
are 20° apart (≈0.10 m), which fits the widest object with clearance while
keeping every placement on the centreline.

## The grasp-target contract

Manipulation code consumes exactly this, and nothing more:

```
object centre (x, y, z) · long-axis angle · grip offset s · closed finger width
```

Section A fills it from `config/targets.yaml`. Section C will fill it from
perception, section D after driving. The manipulation code is written once and
should not be rewritten by later sections — that is what stops a new capability
from regressing one that already works.

## Package layout

```
src/
  pnp_description/   robot: base, mast+sensors, two 5-DOF arms, ros2_control
    urdf/robot.urdf.xacro   all geometry constants live here
    urdf/arm.xacro          the 5-DOF arm macro (J5 = wrist roll)
    config/controllers.yaml four controllers
  pnp_gazebo/        world, object + shelf models, launch
  pnp_behavior/
    pnp_behavior/ik.py            analytic 5-DOF FK/IK, ROS-free
    pnp_behavior/choreography.py  lateral grasp waypoints, ROS-free
    pnp_behavior/arm_commander.py waypoints -> JointTrajectory
    pnp_behavior/task_node.py     the section A task
    pnp_behavior/verify_node.py   scores the run from real poses
    config/targets.yaml           the grasp-target contract
    test/test_task.py             offline validation
```

Geometry is declared in `robot.urdf.xacro` and mirrored in `ik.py`. If you
change a link length or joint limit in one, change it in the other — the test
suite is what catches you if you forget.

## Known gap for the presentation

The grasp holds an object at its two ends, so the hand separation must match the
object's length. Simulation hides any mismatch because the weld is rigid; real
hardware would need compliant finger pads plus current-based grip detection, or
a wrist force-torque sensor. Worth stating up front rather than being asked.

---

## What changed after the first simulation run

The first run failed while all 8 offline checks passed, because those checks modelled
each gripper as a **point**. Five faults, all found by measurement:

| fault | cause | fix |
|---|---|---|
| objects hung in mid-air, ignoring gravity | `DetachableJoint` **attaches at t=0** by default, so every object was welded to the palm from startup; the later attach was a no-op on an already-frozen pose | `<suppress_initial_attach>true</suppress_initial_attach>` |
| arms fought and jerked at pickup | the fingers reached 0.049 m past the grasp point, so on a 0.030 m object they were driven **25–35 mm into the floor** on every grasp | fingers shortened to reach 0.015 m past; objects now lie with their centre 0.045 m up |
| gripper never touched the object | fingers deliberately stopped 8 mm short so as not to press a body already welded to the same palm — the weld did all the work | close the fingers to real contact **first**, weld after; finger effort capped at 8 N |
| jerk at every phase boundary | phases began at a pose the arm was not standing on, and each was only 2 waypoints, so the controller interpolated linearly and stopped dead | phases are continuous and densely sampled, and trajectories now carry **velocities** so the controller splines |
| placed objects knocked each other over | slots 20 deg apart gave 0.104 m between centres where 0.220 m was needed | slots at 130/180/230 deg, and the shelf is three tangential pedestals because one rectangular slab that wide would intersect the base |

**The verification was also blind.** Every section reported `NO POSE RECEIVED`
because the bridge used `dynamic_pose/info`, which only carries entities Gazebo
considers to be moving — so an object sitting still, the very thing being measured,
never appeared. Now `pose/info`, with tolerant frame matching and a diagnostic that
prints the frames actually received.

**The real fix is `collision.py`.** Every link is now modelled as a capsule and
checked against the other arm, the floor, the base and the mast. Its kinematics is
asserted to agree with `ik.py` to 1e-9. Worst clearance anywhere in the cycle is now
**+13.8 mm**, and reachability alone is no longer accepted as proof.

Objects are now normal-sized, all sharing a 45 mm half-width so one finger close
position works for everything: **bottle** 90 x 240 mm, **can** 90 x 200 mm (replacing
the bowl — a bowl is too shallow to be gripped by its two ends), **box** 90 x 90 x 220 mm.

Offline checks: **14**.
