# perceive-7dof — Section C: find each object, decide, stand it up

> **CURRENT STATE, 28 Sep. Not yet run in Gazebo.** The same 7-DOF robot and the same code as
> `reorient-7dof`, with eyes. Nothing in the config says where an object is or which way it lies.
> The robot surveys the room with its workspace camera. For each object it looks again square-on
> and decides: an object already standing is left alone; a lying one is stood up, where it lies,
> with both hands, by the reorient section's own stand-up. Offline: 26 checks (the rendered-image
> check needs OpenCV, which ROS provides); harness 38/38.
>
> ```bash
> cd src/perceive_behavior && python3 test/test_perceive.py && python3 test/harness.py && cd -
> rm -rf build install log
> colcon build --symlink-install && source install/setup.bash
> QT_QPA_PLATFORM=xcb ros2 launch perceive_gazebo perceive.launch.py
> ros2 topic echo /targets          # in another terminal: what the camera measures, live
> ```

## Why it "could not detect any objects"

The camera was fine; `ros2 topic hz /workspace_cam` would have shown it streaming. Three faults
stood behind one another:

1. **The perception node crashed on the first object it saw.** It read `lying_cz` and `upright_cz`
   and never loaded them. The `KeyError` in the image callback killed the node, `/targets` was never
   published, and the task logged every object `NOT SEEN`. Now every key is loaded, a test checks
   that, and a bad frame is logged and skipped rather than being fatal.
2. **The measurement assumed a shape the camera never sees.** It treated each blob as a flat
   rectangle. From a camera 71° down, the standing bottle is a blob 1.7× longer than wide pointing
   at the camera. It read as **lying**, 59 mm off, with its axis pointing at the robot, and was then
   rejected as ungraspable. `vision.py` now predicts each object's true 3-D silhouette and fits
   pose and resting state to the blob's area moments. Offline error is 0.1–0.7 mm and 0.2°, and the
   right state wins by 17–130 px.
3. **The robot's own parked hands hide the workspace.** They sit between the camera and the near
   half of anything in front, so a lying object loses an end behind a hand (7 mm error). That is
   likely why the old 6-DOF run measured lying objects "at half their length". No camera position
   avoids it, so the arms move to a **look pose**, hands spread wide. From there every sight line
   clears both arms by 41 mm. Getting there is a checked 45° joint move, and the robot senses only
   from that pose.

Two more gaps, found on the way:
- The object models published no ground truth, so the verification was blind. They now come from the
  other sections.
- The world had no LiDAR walls, so localisation had nothing to fit. It is now reorient's world.

## One robot with the other two sections

| file | shared with |
|---|---|
| `ik.py`, `collision.py`, `arm_commander.py`, `wall_ref.py`, `motion.py`, `node_base.py` | **every section** |
| `choreography.py`, `flip_task.py` (the stand-up cycle), `verify_node.py` | **reorient, navigate** |
| `vision.py`, `detect.py`, `looking.py`, `perception_node.py`, `sense_task.py` (seeing) | **navigate** |
| `task_node.py` (the survey and the decision) | this section only |

`SHARED_FILES.sha256` is identical in all four sections and every suite enforces it. Seeing
moved into `sense_task.py` when the navigate section needed it too; this section's harness
output was byte-identical before and after. Two things came back from navigate:
- `detect()` refuses a blob that touches another object's blob from behind (it may be partly
  hidden);
- `flip_task` no longer fails when an object has not been seen.

So a
perceived object is stood up by exactly the motion `reorient-7dof` runs: planned from parked back to
parked, both hands from grasp to set-down, and the same slide-clear, withdraw and planned trip home.

## What the run does

```
SURVEY    face each object's rough bearing -> arms to the look pose -> median of 5 fresh frames
          -> arms back -> record where it is, how it lies                 (the planner's world)
per object:
  1/9     recentre, face it, look; if it is off-centre, turn square-on and look again
          LOCALISATION CHECK, PERCEPTION CHECK (measured vs Gazebo's truth), SENSED line
  decide  standing         -> "already UPRIGHT - nothing to do"
          lying, graspable -> 2/9 ... 9/9: the shared stand-up
          axis > 20 deg off tangential, or not at the verified reach -> reported (section D's job)
```

The world keeps reorient's station: radius 0.30, with the objects **65° apart**, not 55°. A
standing neighbour is 0.24 m tall, above the height the lower hand climbs to before backing out.
At 55° the right palm passed it by 15 mm; at 65° the gap is 44 mm.

## What to read in the Gazebo log

- `first frame processed: bottle seen, ...` from `perception_node`: the node is alive and seeing.
- `SURVEY [..]: standing/lying at world (...)` for all three objects.
- `PERCEPTION CHECK [..]: measured N mm from the truth ... -> accurate` should be a few mm at most.
- `SENSED [..]: ... fit X px vs Y px for the other state`: a small X and a large Y mean a confident
  decision.
- For the bottle: `already UPRIGHT - nothing to do`. For the can and the box: the reorient cycle
  lines (`ARMS SETTLED`, `LIFT CHECK`, `FLIP PROGRESS`, the stand checks).
- The verify table at the end: every object upright, on its surface, where it started.
