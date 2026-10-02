# navigate-7dof — Section D: scan the room, drive to each lying object, stand it up

> **CURRENT STATE, 28 Sep. Not yet run in Gazebo.** The same 7-DOF robot and the same code as
> `reorient-7dof`, `pick-place-7dof` and `perceive-7dof`, now in a walled room 5 m square with its
> three objects metres away. Nothing in the config says where an object is, how it lies, or which
> way to look. The robot:
> 1. scans the room;
> 2. drives to each lying object by a planned route and parks where the stand-up works;
> 3. stands it up with both hands, using the shared stand-up;
> 4. backs away and goes on to the next;
> 5. scans again, and stops when it sees all three standing.
>
> Offline: 42 checks (the rendered-image ones need OpenCV, which ROS provides). The headless
> harness covers three rooms: 166 checks, all passing.
>
> ```bash
> cd src/navigate_behavior && python3 test/test_navigate.py && python3 test/harness.py && cd -
> rm -rf build install log
> colcon build --symlink-install && source install/setup.bash
> QT_QPA_PLATFORM=xcb ros2 launch navigate_gazebo navigate.launch.py
> ros2 topic echo /targets_far     # in another terminal: what the mast camera measures
> ros2 topic echo /targets         # what the workspace camera measures
> ```
>
> `python3 test/mutate.py` breaks the code on purpose, one fault at a time, and checks that the
> suite or the harness catches each fault (12 of 13 caught; the one missed is harmless).

## What the run does

```
SCAN      at the scan point (the start), 8 headings 45 deg apart; at each, the arms move out of
          view and the MAST camera measures every object in sight. Standing ones are noted as
          obstacles and otherwise ignored. If one is missing, something is hiding it: scan again
          from 0.8 m to the side of each object that could be.
per LYING object, nearest by route first:
  ROUTE     straight legs round every other object (base edge 0.10 m clear) and the walls
  LOOK      1.15 m out, square to its side: the mast camera's last whole view -> re-measure
  BLIND     on to 0.42 m on the wall fix alone (see below)
  STAGE     the WORKSPACE camera measures it precisely
  PARK      the last 0.12 m, so it is 0.30 m dead ahead with its axis across the reach;
            measure, and correct (straight drive for reach, back off and re-approach for axis)
  STAND UP  flip_task.stand_up() - reorient's cycle, byte for byte
  BACK UP   0.35 m straight back before anything turns
RESCAN    back to the scan point; done when a scan sees all three standing (max 3 scans)
HOME      at the scan point, facing the way it started
```

## When the camera cannot see the object (the "close in" problem)

The two cameras hand over, and there is a stretch in between where neither can see the whole
object. Every limit below is measured by `test_the_camera_ranges_are_what_the_approach_uses`.

| camera | sees an object WHOLE | why it stops |
|---|---|---|
| mast (forward, 15° down) | from **1.0 m** out, trusted to **2.4 m** | the look-pose arms fill its image below row 330; past 2.4 m the lying/standing margin thins |
| workspace (71° down) | a lying object to **0.45 m**, a standing one to **0.35 m** | its view ends |

- **The rule.** A blob is refused as CLIPPED if it touches the image edge, reaches below row 330 on
  the mast camera, or touches another object's blob from behind (the object nearer the camera
  reaches lower in the image). A refused view is never measured from.
- **The blind stretch.** The approach re-measures at 1.15 m with the mast camera, then drives the
  0.73 m to 0.42 m on the LiDAR wall fix alone.
- **The fallback.** If the workspace camera still can't see the object whole from 0.42 m, the
  robot moves 60 mm closer and looks again.

The log says which camera applies at each step: `CAMERA [...]` and `BLIND LEG [...]`.

## Localisation: the room, not the L

The fixed-base sections localise off two walls a few decimetres behind them (`wall_ref`). Here the
robot drives across the room, so `room_ref.py` fits whichever of the room's four walls are in view.
It predicts every beam from the last fix carried forward by odometry, then assigns, fits and
refines. Over random poses anywhere in the room, from a prior 8 cm and 8° out with 3 mm of noise,
the fit comes back within 1 mm and 0.02°.

The drive loop refits on every new scan without pausing. If it goes 2 s without a fix, the base
stops. The harness's odometry is wrong by 3 % on turns and 2 % on distance, with sideways creep on
top. Across the three rooms it ends 128–231 mm out after 5–9 m of driving. Every arrival is still
within 1 mm by the wall fix, and every true park, measured from ground truth, is within 1.2 mm of
reach, 2.4 mm of the centreline and 0.6° of square.

## One robot with the other three sections

| file | shared with |
|---|---|
| `ik.py`, `collision.py`, `arm_commander.py`, `wall_ref.py`, `motion.py`, `node_base.py` | **every section** |
| `choreography.py`, `flip_task.py` (the stand-up), `verify_node.py` | **reorient, perceive** |
| `vision.py`, `detect.py`, `looking.py`, `perception_node.py`, `sense_task.py` (seeing) | **perceive** |
| `room_ref.py`, `navigation.py`, `task_node.py` | this section only |

`SHARED_FILES.sha256` is identical in all four sections, and every suite enforces it. The shared
`node_base.py` gained two hooks for this section:
- `fit_pose()`, the pose fit that `relocalise()` uses;
- `cycles()` and `run_cycle()`, the object loop that `run()` uses.

The other sections' headless runs are byte-identical before and after.

## What to read in the Gazebo log

- `perception up (workspace camera, mast camera)`, then `first frame processed (mast camera): ...`.
- `SCAN [..]: STANDING/LYING at world (...)` and `SCAN RESULT (round 1): bottle standing, can lying, box lying`.
- `PERCEPTION CHECK (mast)` / `PERCEPTION CHECK`: measured against Gazebo's truth. Expect a few mm.
- `ROUTE [..]`, `ARRIVED ...: N mm from the goal`: each leg, and how close it got.
- `CAMERA [..]` and `BLIND LEG [..]`: the camera handover.
- `PARK CHECK`, then `PARKED [..]: truly 0.30x m out ... -> inside the stand-up's window`. That is
  ground truth, and it's the number that matters for the grasp.
- The reorient cycle lines (`LIFT CHECK`, `FLIP PROGRESS`, the stand checks), then `backing up`.
- `ALL STANDING: every object seen standing - the job is done`, the `NAVIGATION SUMMARY`, and the
  verify table.

## The world

A 5 m × 5 m room with walls 0.90 m tall, so they sit above the LiDAR at 0.68 m. The robot spawns
at the centre facing +x.

| object | state | where | distance from the start |
|---|---|---|---|
| bottle | standing | (1.40, 0.90) | 1.67 m |
| can | lying, axis 25° | (−1.10, 1.25) | 1.66 m |
| box | lying, axis 110° | (0.35, −1.45) | 1.49 m |

The objects are 2.5–3.1 m from each other and at least 1 m from every wall. The harness also runs:
- a room where the can lies near a wall;
- a room where the box lies behind the standing bottle, hidden from the scan point, so it can only
  be found by the scan from the side.

## Not modelled offline

- Real wheel slip under acceleration.
- Gazebo's lighting on the mast camera's image at 2 m.
- LiDAR noise.
- Contact physics of the grasp.

The harness proves the code does what it thinks it does, first scan to last. Gazebo proves the rest.
