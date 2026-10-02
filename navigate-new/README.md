# Section D — Navigation (park where a grasp would work)

ROS 2 Jazzy + Gazebo Harmonic. **The arms never move.** They sit in the folded
travel pose for the entire run.

| Section | Scope | Folder |
|---|---|---|
| A | fixed base, told where things are, place on shelf | `pick-place` |
| B | fixed base, told where things are, collaborative flip | `reorient` |
| C | fixed base, senses pose, decides place vs flip | `perceive` |
| **D** | **drive and park correctly — no manipulation** | this one |
| E | C + D combined | still to build |

## What section D does

Objects are scattered around a 4 × 4 m room, **out of reach**, at angles nothing
tells the robot. For each one:

```
sweep the mast camera to find it  →  drive coarsely to a staging standoff
→  measure precisely with the workspace camera  →  is it graspable from here?
→  if not, reposition along the approach arc and re-measure  →  report parked
```

Then dock at the shelf using the LiDAR.

## The goal is inherited, not invented

Section C established what a graspable pose is. Section D's job is to reach one:

| Requirement | Value |
|---|---|
| Standoff | 0.24–0.28 m |
| Lateral offset | ≤ 40 mm |
| Axis vs tangential | ≤ 35° |

`approach_geometry.py` turns an object's pose into a base pose, and its offline
test proves **reaching that pose implies the object is graspable** — so section D
never has to guess whether it did well enough.

**Where the base may stand.** If the base faces heading θ with the object ahead
at standoff R, then the object's axis must satisfy |axis − (θ+90°)| ≤ 35°. That
gives **two arcs** of valid positions, one on each side of the object, each 70°
wide, at radius R from it. The ideal pose in each is square to the object's side.
The robot picks the nearer arc that isn't blocked by a wall.

**Why the base must move at all:** an object's axis relative to the radial
direction is *invariant* under base rotation. A fixed base cannot fix a bad axis —
only moving sideways can. That is the entire reason this section exists, and it
came out of section C rather than being assumed.

## Measured parking budget

`test_approach.py` computes how much error the requirement tolerates:

```
forward  ±22 mm
lateral  ±40 mm
heading  ±9°
```

That is what the final approach must achieve — and it is why **the final pose
never comes from odometry**.

## Sensor-closed approach, in two stages

| Stage | Sensor | Job |
|---|---|---|
| Find | mast camera (0.42 m, 15° down) | bearing and range only, out to metres |
| Drive | odometry | coarse, drift-tolerant, stops short |
| Refine | workspace camera (0.62 m, 71° down) | precise position **and axis** |
| Correct | reposition along the arc, re-measure | until inside the window |

The mast camera deliberately does **not** report an angle: at 1.5 m the view is
shallow and an axis estimate from it would be poor. Keeping the hard measurement
in the easy place is the design.

It also flags `clipped` readings. That single failure sank the old build: the
forward camera's range came from back-projecting a blob's **bottom pixel row**
onto the floor, which saturates once the blob clips the frame — reporting a fixed
distance no matter how close the object gets. The robot believed it and drove
*onto* objects. Here such readings are discarded, and close-range work belongs to
the downward camera, which has no such degeneracy.

## Build and run

```bash
cd ~/Desktop/project/navigate
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

ros2 launch navigate_gazebo navigate.launch.py
ros2 launch navigate_gazebo navigate.launch.py autostart:=false

ros2 topic echo /targets_far    # what the mast camera sees
ros2 topic echo /targets        # what the workspace camera measures
```

## Success is a number, checked against ground truth

```
==============================================================================
SECTION D VERIFICATION - did the base park where a grasp would work?
  window: standoff 0.24-0.28 m | lateral <= 40 mm | axis <= 35 deg
==============================================================================
  bottle   PASS  true: standoff 0.262 lateral +0.011 axis  +3.4 deg   (robot believed 0.259 / +0.008 / +2.9)
  bowl     PASS  true: standoff 0.271 lateral -0.026 axis  -8.1 deg   (robot believed 0.268 / -0.021 / -7.6)
  box      FAIL  true: standoff 0.244 lateral +0.061 axis +11.0 deg   (robot believed 0.257 / +0.019 / +9.8)
------------------------------------------------------------------------------
  RESULT: 2/3 objects approached correctly
==============================================================================
```

Two things make this criterion worth trusting:

1. it is scored against **ground truth**, not the robot's own estimate. The
   bracketed "robot believed" column is printed alongside, so **the gap between
   the two columns is the drift** — visible instead of hidden. The old build
   confidently reported arriving at the shelf while standing a metre away;
2. it is the *same* window section C's grasp depends on, and the link between
   them is proven offline.

## Offline validation — run before every launch

```bash
cd src/navigate_behavior
python3 test/test_approach.py        # 6 checks
python3 test/test_board_detect.py    # 5 checks
```

`test_approach.py` proves over 300 randomized object poses that the computed goal
satisfies the grasp criterion exactly; that two approach sides exist and a blocked
one is rejected; that the criterion **can fail** (a criterion that cannot fail is
worthless); and it derives the parking budget above. It also checks that with
objects kept clear of walls, an approach always exists — so if that ever fails,
the *world* needs fixing, not the code.

`test_board_detect.py` is carried over from the earlier build, tests and all,
including the regression case where the shelf board sits at 1.5 m with a wall
behind it — the old clustering merged the two into a 3.68 m blob and threw the
real board away, because it split clusters only on invalid beams and never on a
range discontinuity.

## Also carried over: the forward-scan fix

The old collision guard sampled `ranges[:k] + ranges[-k:]`, which with
`angle_min = −π` is **directly behind the robot**. It never fired once. Here the
forward sector is sampled around the middle index, and the guard threshold is
expressed as *bumper* clearance — the LiDAR sits 0.2775 m behind the bumper, so a
raw range limit would stop far too late.

## What is left for section E

Only the interaction effects, which no isolated section can show:

- drift accumulated while driving pushing the object outside perception's 9 mm
  budget on the following grasp
- arm reaction torques during manipulation slipping the wheels and corrupting the
  *next* navigation leg
- driving onto an object and dragging it — the coupling that wrecked odometry in
  the old build

By then every subsystem has its own passing numeric test, so a failure in E is
*necessarily* an interaction, which is a very short list to search.
