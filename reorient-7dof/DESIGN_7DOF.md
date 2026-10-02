# reorient-7dof — adding the seventh degree of freedom

This folder is an exact copy of `reorient-new` (41 checks, harness 12/12, suction,
~70 deg handover) with **no code changed yet**. It baselines clean so any later failure is
attributable to the 7-DOF work and nothing else.

## 1. Why — the validated evidence

The 90 deg pose of a bimanual reorientation is *coaxial*: the object stands upright, so its
two ends, and the two hands gripping them, lie on one vertical line 170 mm apart. Both arms
must reach the same (x, y) column, and with shoulders 240 mm apart they meet.

Measured with the fine box-decomposed collision model (`arm_capsules_fine`):

```
6 DOF, full cycle:    bottle worst -19.6 mm, 23 of 94 arm-poses intersecting
                      box    worst -19.7 mm, 21 of 94
7 DOF (elbow swivel): bottle 47 waypoints, 0 blocked, min window 50 deg
                      box    47 waypoints, 0 blocked, min window 50 deg
```

Five constraints applied simultaneously: arm-arm > 8 mm, floor, base, wrist pitch <= 140 deg,
and self-collision. **Zero blocked waypoints with 50 deg of margin at the worst point.**

Why 6 DOF cannot: for a given hand pose the elbow may lie anywhere on a CIRCLE. Six DOF
samples that circle at two points (elbow up, elbow down) and each fails somewhere -
elbow-up collides arm-to-arm at the top, elbow-down enters the base on the descent, and
switching between them is a 207 deg joint discontinuity. Seven DOF gives the whole circle,
continuously, so a smooth feasible arc exists.

## 2. Where the joint goes

Insert a **shoulder roll** about the upper-arm's own axis, between j2 and the elbow:

```
now:  j1 yaw(z)  j2 pitch(y)             j3 elbow(y)  j4 roll(x)  j5 pitch(y)  j6 roll(x)
new:  j1 yaw(z)  j2 pitch(y)  j2b roll(x)  j3 elbow(y)  j4 roll(x)  j5 pitch(y)  j6 roll(x)
```

That is the standard 3-1-3 arrangement (Franka, iiwa, PR2, Baxter). A roll about the upper
arm does NOT move the elbow — the elbow position is set by j1 and j2 alone — it rotates the
PLANE the forearm swings in, which is exactly the swivel freedom needed.

It also sits at the shoulder, the one place added mass loads nothing downstream. That
matters: the mass budget already shows the shoulder torque does not close (5.68 N.m needed
against 3.53 available) and needs a counterbalance spring.

## 3. The IK — keep it closed form

The current solver's virtue is that it is closed-form with no iteration. PRESERVE THAT by
making the swivel angle psi an **input** rather than something to optimise inside the solve:

```
solve7(p, R, side, psi):
    1. W  = p - LG * approach                      # wrist centre, unchanged
    2. elbow circle:  d = |W - S|
                      a = (L1^2 - L2^2 + d^2) / 2d
                      r = sqrt(L1^2 - a^2)
                      C = S + a * unit(W - S)
                      E = C + r*(cos(psi)*u + sin(psi)*v),  u,v orthonormal ⊥ (W-S)
    3. j1, j2  from the direction (E - S)           # upper arm aims at the elbow
    4. j2b, j3 from the direction (W - E) expressed in the upper-arm frame
               j2b = roll that brings the forearm plane onto W
               j3  = the elbow bend, by the cosine rule as now
    5. j4, j5, j6 from the residual rotation, X-Y-X Euler as now
```

psi is then chosen per waypoint by a small search maximising the worst clearance — the same
sweep already written for validation. Seed it from the previous waypoint's psi so the
trajectory stays continuous; the validation showed a continuous path exists at <= 30 deg
steps.

**Check j5 cheaply:** the wrist pitch equals the bend between the forearm axis and the tool
approach axis. Verified exactly against the existing solver at 0/30/60/90 deg. Note it
already reaches 132.7 deg against a 140 deg limit at the upright pose — only 7.3 deg spare,
so this constrains any change to the flip station or grasp offset.

## 4. Files to change

| file | change |
|---|---|
| `reorient_description/urdf/arm.xacro` | new `${side}_j2b` revolute joint + link, roll about x, between j2 and j3 |
| `reorient_description/urdf/ros2_control.xacro` | `ctrl_joint` for j2b, both sides — 14 arm joints |
| `reorient_description/config/controllers.yaml` | add j2b to both arm controllers' joint lists |
| `reorient_behavior/ik.py` | `solve7(p, R, side, psi)` as above; keep `solve()` delegating with a default psi |
| `reorient_behavior/collision.py` | `link_frames` gains the j2b frame; `LINK_CAPSULES` unchanged |
| `reorient_behavior/arm_commander.py` | `LEFT_JOINTS`/`RIGHT_JOINTS` 6 -> 7 entries |
| `reorient_behavior/task_node.py` | `ALL_JOINTS` 16 -> 18; the "all 16 joints reporting" wait |
| `test/test_flip.py` | every 6-joint assumption; add a psi-continuity guard |
| `test/harness.py` | the fake must echo 18 joints |

## 5. Verification plan — what "it worked" must mean

1. `test_flip.py` back to 41+ pass, `harness.py` 12/12. **The harness is the one that
   matters**: it has caught six faults this project that no offline test could, including
   three tonight.
2. A new guard asserting **0 self-collisions across the full cycle** with
   `arm_capsules_fine` — that is the whole point of the exercise, and it currently fails at
   -19.6 mm.
3. A **psi-continuity** guard: no waypoint-to-waypoint step above ~30 deg on any joint. The
   207 deg discrete-branch jump is the failure mode this must avoid.
4. Re-run the arm-arm sweep at 90 deg and confirm the full two-handed rotation, then decide
   whether `FLIP_HANDOVER` can go from 70 to 90 deg.
5. `pick-place` re-verified at 60 pass / 9-9. It shares `ik.py` byte-for-byte with
   reorient, so a solver change must either be kept local to this folder or applied to both.

## 6. Known open item carried in

Self-collision at 6 DOF, -19.6 mm worst, finger against its own forearm. Resolving it is
the *purpose* of this work, so it is expected to fail until the swivel is wired in. It is
pinned by `test_self_collision_is_measured_and_its_state_is_known`, which fails both if it
worsens and if it becomes clear — so tighten that bound as part of step 2 rather than
deleting it.

---

# BUILT AND MEASURED — 24 September

Implemented. `reorient-7dof` now runs a **fully bimanual 90 degree flip**: both hands carry
the object from lying down to standing upright, with no handover and no single-handed phase.

## Result

```
                         6 DOF (was)        7 DOF (now)
self-collision            -19.6 mm           +2.0 mm      0 of 74 arm-poses intersecting
arm-arm at 90 deg          +5.6 mm          +38.7 mm
floor                                       +24.0 mm
base                                        +50.0 mm
worst joint step                              44.8 deg
waypoints per cycle           47                37        the handover phases are gone
offline checks                41                43        harness 12/12
```

## What was actually built

**The joint.** `${side}_j2b`, a revolute roll about the upper arm's own axis, between j2 and
the elbow — the standard 3-1-3 arrangement. The upper arm was split into a pitch yoke
(0.12 kg, carrying the roll actuator, on the axis so it adds no shoulder pitch torque) and
the arm proper. It does not move the elbow; it rotates the plane the forearm swings in.

**The solver stayed closed form.** `ik.solve(p, R, side, psi)` takes the swivel as an INPUT:
elbow circle, pick the point, j1/j2 from the upper arm direction, j2b/j3 from the forearm
direction in that frame, j4/j5/j6 from the residual as before. Round-trips to machine
precision, and `psi=0` reproduces `solve6()` exactly — pinned by a test.

**Choosing psi turned out to be the hard part, and it is a PATH problem.**
Three attempts failed before the fourth worked, each for an instructive reason:

1. *Nearest-seed among those that clear* — never walks toward the region the flip needs, so
   it arrives at the coaxial pose in the wrong part of the circle. 8 self-collisions.
2. *Widen the step cap until something clears* — leaps 120 deg at the tight waypoint and
   puts a 163 deg lurch in j4. Defeats the purpose.
3. *Greedy hill-climb inside a hard cap* — gets stuck in a local maximum and cannot cross
   the valley. 5 to 9 self-collisions, and no cap value fixed it because the fault was the
   horizon, not the cap.
4. **Maximin dynamic programming over the whole waypoint list** — one layer per waypoint,
   one node per (psi, wrist branch), an edge wherever the joint step is inside the cap, and
   the value carried forward is the worst clearance so far. Exact, and cheap at this size.

The wrist branch had to be searched TOGETHER with psi, not chosen first for continuity: the
second X-Y-X solution flips the palm over, so the two branches have genuinely different
clearances. Choosing a branch and only then measuring hid half the options.

## Attribution — both changes are load-bearing

Pinning the swivel at zero while leaving everything else in place (same 20 mm forearm, same
planner, both wrist branches) makes the bimanual cycle **infeasible**: no continuous path
exists from waypoint 25 to 26 inside the step cap. Restoring the 28 mm forearm while leaving
the swivel free leaves **-2.0 mm** of self-collision through the whole descent.

So the seventh axis buys FEASIBILITY, and the thinner forearm buys the last two millimetres
of self-clearance. `test_the_seventh_axis_is_necessary_and_so_is_the_thinner_forearm` removes
each in turn and requires failure, so neither can quietly become redundant.

## Two model bugs found on the way

Both were mine, and both had been inflating the numbers this decision rested on:

* **`PALM_BOX` used the wrong axis.** The palm plate's capsule already runs along y, so
  filling the row along y again stretched a 140 mm plate to 258 mm and made it the nearest
  body to the base on the descent — a phantom -1.8 mm breach. Fixed in `reorient-new` too.
* **`THIN_HALF` held half the WIDE axis, not the thin one**, for the forearm and upper arm,
  making the "optimistic" bound more pessimistic than the fine model it was meant to bracket.

## Still open

* **+2.0 mm is the tightest clearance in the design** (hand against its own forearm). Stable
  to about 0.2 mm under 3, 5 and 7 capsules per row, so it is a real 2 mm — but it is 2 mm.
* **The 44.8 deg worst joint step** sits just inside the 45 deg cap. The old cycle's worst
  was 14.5 deg on the left arm, though 81 deg on the right during the withdrawal that no
  longer exists.
* **Mass and torque were not re-derived** for the extra joint. `MASS_BUDGET.md` already shows
  the shoulder not closing (5.68 N.m against 3.53) and needing a counterbalance spring.
* **Never run in Gazebo.** Everything above is offline. The confirmed 2/2 upright result
  belongs to `reorient-new`, which is unchanged apart from the two model-bug fixes.

---

# FIRST GAZEBO RUN, AND THE THREE FAULTS IT FOUND — 24 September

The bottle finished upright (1.4 deg, 4 mm drift) but the run was a mess, and all three
causes were mine.

## 1. The handover was still running

`FLIP_HANDOVER = 90` and the `FULLY_BIMANUAL` switch were added to `full_cycle()` — which is
**only what the offline tests call**. The robot's own `cycle()` builds its sequence step by
step and still opened the right hand, ran `clear_waypoints`, and asked
`finish_flip_waypoints` to rotate from 90 deg to 90 deg. So the log showed
`7/8 one hand alone completes the rotation` and `ONE-HAND TORQUE ... 2.2x` on a rotation that
was already finished, and the seventh axis was never exercised.

43 offline checks and 12 harness checks all passed, because the guards were put on the
artefact that was changed rather than the one that runs. Both phases are now gated on
`ch.FULLY_BIMANUAL`, and a harness check fails if any handover line is ever logged while the
flip is bimanual.

## 2. The right wrist spun through the object it was holding

```
WARN arms did not converge - right_j4 off 1.531, left_j2b off 0.617
```

1.531 rad is **87.7 deg** on the right wrist roll. `move()` called `solve_path` with no seed,
so the DP planner — whose entire purpose is continuity — started from scratch on each of the
nine legs. At a boundary it was free to take the other X-Y-X wrist branch:
`(q4+pi, -q5, q6+pi)`, the same hand pose 180 deg apart. Measured across leg boundaries:
**179.8 deg**.

Seeding each leg from the previous one fixed the branch but then measured **-15.7 mm** of
self-collision, because a leg tied to where the last one ended cannot reach the configuration
the flip needs. So the fix is neither: **plan the whole cycle in ONE call** and send it in
legs, which gets both.

```
                        worst joint step   worst self-clearance
per-leg, unseeded            179.8 deg           +2.0 mm    <- branch flip
per-leg, seeded               120.0 deg          -15.7 mm   <- cannot reach
ONE plan for the cycle         44.7 deg           +2.0 mm   <- both
```

`plan_cycle()` solves all 65 waypoints together; `move()` looks each leg up in that plan and
says `PLAN MISS` loudly if a leg was not in it, with a harness check on the count.

## 3. Only the left hand released — found by the harness, not by me

With both hands carrying to the end, the release sequence still opened only the left, because
the right used to have let go at the handover. The harness caught it as
`grasp "detached" not confirmed`: the object was still held by a hand about to retreat, which
would have dragged it off the spot it was just stood on.

The fake was also wrong in the same place — it reported a friction pinch as `attached`, while
the real DetachableJoint plugin publishes the state of the JOINT. Both fixed.

## Still open: the grip is off centre

```
GRIP CHECK [bottle]: left 1/2 touching, stall +17.0 mm | right 1/2 touching, stall +17.0 mm
```

One pad per hand, and in Gazebo the SAME-SIDE finger of each hand overlapped the bottle while
the other seated cleanly. Both fingers get the same closure command, so that pattern means
the object is not centred between them — the near pad touches and stalls, the far one keeps
closing into the surface. Both hands show it on the same side because `_ends()` places both
from ONE centre.

Nothing measured this: the axis was checked (0.5 deg out) and the reach was checked, but a
LATERAL offset moves neither. `check_grasp_centring()` now reports it directly, in the WORLD
frame, decomposed across and along the closing axis, against the ~+/-3 mm capture window the
flat pad has. The next run will give the number instead of a guess.

(My first version of that check compared a base-frame hand midpoint with a world-frame object
position, and reported the box 185 mm off. Same base-versus-world confusion that produced the
53 deg grasp error and the phantom 15 mm of slip. Fixed before it was believed.)

---

# 27 SEPTEMBER — THE GRIP OFFSET FOUND, AND THE SET-DOWN MADE TWO-HANDED

Two complaints from the last run and the operator's photos: (1) one finger of each hand
buried in the object while the other sat flush, on both objects; (2) the robot still looked
single-handed after the flip — "it uses its left hand only after 70 deg".

## 1. The offset: the wall constants were the wall CENTRES

Both walls in `reorient.sdf` are 20 mm boxes centred at -0.46, so the faces the LiDAR sees
are at **-0.45**. `wall_ref.WALL_A_X / WALL_B_Y` said **0.46**. Every pose fix was therefore
10 mm off in x and in y, and every grasp was aimed at (+10, +10) mm in the world:

```
                 across the closing axis   along the axis (toward the left hand's end)
bottle (75 deg)         7.1 mm                    12.2 mm
box    (50 deg)         1.2 mm                    14.1 mm
```

Measured from the photos: box one pad ~8 mm in / other flush, bottle one pad ~11 mm in / other
flush. The along-axis part is why the fingers were drawn over the object's END at all — by
design they sit 15 mm in from it. Reproduced offline once the harness scanned the world's
walls instead of wall_ref's: `LOCALISATION CHECK dx -10.0 mm, dy -10.0 mm` and
`CENTRING +7.1 mm ACROSS, -12.2 mm along` — the prediction to the tenth of a millimetre.

It survived because the harness's fake LiDAR scanned walls placed at wall_ref's own
constants, so localisation was checked against itself. Fixed, and made impossible to hide:

* `WALL_A_X = WALL_B_Y = 0.45`, and `test_the_wall_constants_are_the_faces_in_the_world`
  derives both faces from the SDF;
* the harness now scans the walls read from the SDF (`world_wall_faces()`);
* the robot model gets a PosePublisher (`/model/reorient_bimanual/pose`), used for CHECKS
  only. `LOCALISATION CHECK` compares the wall fix with it every cycle, and `CENTRING` now
  measures the grasp against the true base pose — measuring it in the wall-fit frame, as the
  first version did, is blind to exactly this bias.

Two smaller contributors, also fixed:

* **the fingers closed while the hands were still arriving.** `send_pair` returns at 0.08 rad
  of joint error (34 mm at the shoulder's lever); at gain 1.9 the arm is a 0.53 s lag, so the
  first finger met the object mid-motion and pushed it — a lying bottle rolls — before the
  suction froze the offset. `settle_arms()` now waits for 0.004 rad (under 2 mm at the hand).
* **suction made the designed squeeze visible.** `close` presses each pad 3 mm in on purpose;
  once the cup attaches Gazebo stops computing finger contact and the fingers sink to it. In
  suction mode they now back off to 0.5 mm outside the surface for the carry (`CARRY_EASE`)
  and squeeze again just before the release, so the settle is still held by friction.

## 2. Fully bimanual, floor to floor

The flip itself already went to 90 deg with both hands. The set-down did not: the lowering
leg sent the right hand to a parked pose at its FIRST waypoint — 150 mm sideways and
re-levelled in one step, fingers still closed round the bottom of the object — and the left
lowered it alone. On screen that is the old handover.

The lower hand is not trapped: stood up, it grips the bottom end from the SIDE, 35 mm above
the floor at touchdown with its lowest plate 15 mm clear. So now:

```
approach -> lift -> yaw -> flip x3 -> lower -> settle -> release -> retreat   (68 waypoints)
          |<------------ both hands on the object ------------>|
```

* **lower / settle**: both hands carry it down; the suction releases 10 mm above the floor and
  both hands settle it by friction; **both open together**.
* **release**: the left lifts straight off the top; the right, which is directly below it,
  backs straight out along its own approach axis — the only way it can leave.
* **retreat**: both rise (the right to 0.25 m) before the joint-space move home.

**One definition.** `choreography.cycle_legs()` is now the only place the sequence exists.
The node plans and executes it leg by leg; the suite and harness validate the same list. The
handover code (`clear_waypoints`, `finish_flip_waypoints`, `parked_right`,
`report_single_hand_torque`, `check_handover`, `grippers_side`, `FLIP_HANDOVER`,
`FULLY_BIMANUAL`, `flip_handover_deg`) is deleted — two copies of the sequence is what let a
removed handover keep running in Gazebo for a session.

## 3. The move home, which nothing had ever checked

After the last waypoint the arms go home in ONE joint-space move, which knows nothing about
the object just stood up. Which swivel/wrist branch the plan ENDS in decides that path, and
measured, the default end state put the right hand's fingers up to 50 mm INSIDE the standing
object on the way home. The planner now chooses the end state with that move in view
(`collision.HOME_MARGIN` = 30 mm against the object, floor, base, mast and the other arm):
**+58 / +70 mm (bottle), +44 / +62 mm (box)**. The test also proves the goal is load-bearing:
planned without it, the move home falls below the margin.

Known and left alone: the LEFT wrist, unrolling from the flip orientation to parked, brushes
its own forearm by ~10 mm mid-swing for every end state available. Visual only — the model
has no `self_collide`, so Gazebo does not simulate it — and levelling the wrist first just
moves the same fold into the levelling move.

## 4. The harness can now fail on what matters

Its fake robot used to capture a held object's pose on the first arm trajectory after the
grasp, when only the LEFT arm had been updated — so it reported the object 97 mm out of the
grip, 49 deg off vertical after a correct flip and 197 mm dragged, and FLIP / STAND / DRIFT /
YAW / LIFT / SLIP all had to be excluded. The capture now freezes the object's real pose in
the left hand's frame at the grasp (what a DetachableJoint does). Nothing is excluded any more,
and three new checks run on the REAL `cycle()`:

* the right hand stays where it gripped, relative to the left, through every move from the
  grasp to the release (`0.0 mm`);
* the object is held two-handed through lift, yaw, flip, lower and settle;
* the hands let go only once it stands upright on the floor.

Each was broken on purpose and fires: wall constants back at 0.46 (LOCALISATION -10/-10 mm,
CENTRING 7.1 mm), the one-handed set-down (right hand moved 186 mm), fingers opened before the
settle (let go 10 mm up). The suite's new guards were broken the same way.

## Verified 27 September (offline — NOT yet run in Gazebo)

```
test_flip.py   46 pass, 0 fail    (was 43)
harness.py     20 / 20 ok         suction; also 20 / 20 with grasp_mode: friction
worst clearance in the cycle  +15.0 mm (floor, the lower hand at touchdown)
self-collision on the plan    +2.1 mm      move home  >= +44 mm
```

What to read in the next Gazebo log, in order: `LOCALISATION CHECK` (should be within
~1-2 mm), `ARMS SETTLED`, `CENTRING` (should now be within the +/-3 mm window), `GRIP CHECK`
(2/2 per hand), `HOME MOVE ... clear`, and the stand/drift checks after `8/9`.

---

# 27 SEPTEMBER, ROUND 2 — WHY THE RETREAT KNOCKED THE BOTTLE OVER, AND WHAT CHANGED

The Gazebo run after round 1 confirmed the offset fix (`LOCALISATION CHECK dx -0.0 dy -0.0 mm`,
`GRIP CHECK 2/2 | 2/2`, `CENTRING -2.8 mm`) and a fully two-handed cycle. Then, on the way out,
the right hand struck the box lying beside the bottle and an arm knocked the standing bottle
over. The log explained both.

## What was wrong

| fault | evidence in the log | cause |
|---|---|---|
| a joint spun almost a full turn | `right_j2b off 4.865` rad at the end of the retreat | the planner measured joint steps **modulo 360**; every joint stops short of ±180, so a "39 deg" step was travelled as **321 deg** the other way |
| moves never finished | every flip segment gave up exactly 36.55 s after starting (31.5 s + 5 s grace), joints 0.25–0.42 rad short; `LIFT CHECK z=0.151`; `ARMS SETTLED 0.1122 rad` | every wait used `time.time()` while the controllers run on **simulation time**, and the laptop simulates slower than real time — this is almost certainly the long-undiagnosed E26 |
| hands came down still swinging | `right_j4 off 0.788` at the end of the descent | parked → hover (up to 76 deg of joint travel) ran straight into the descent in one trajectory |
| the box was hit | reproduced offline: the backing-out right hand 32 mm inside the box | the lower hand backed out sideways at floor height; the planner knew the arms, floor, base and mast — **no objects** |
| the bottle was knocked | the move to parked was one blind joint-space jump the planner never saw | and the solver could not even represent the parked pose — see below |

## What changed

* **Joint steps are real travel** (`collision._joint_step`, `ik.solve` seed choice). Guarded by
  `test_no_planned_joint_move_spins_the_long_way`; the harness samples every commanded trajectory
  and fails on any jump over 60 deg.
* **Every wait is on simulation time** (`TaskNode._now()` / `_sleep()`): move deadlines, arm
  settling, gripper ramps, stand checks, grasp confirmation. Guarded by
  `test_every_wait_is_on_simulation_time`.
* **The whole cycle is planned parked-to-parked.** `unpark` and `park` are ordinary legs (position
  straight, orientation slerped), pinned to the exact parked joint vector at both ends — no blind
  joint-space jump anywhere. This needed the IK's **second shoulder solution**: the parked pose tips
  the upper arm back over the shoulder (j2 = -114 deg), which `asin()` never returns; the nearest
  solution the solver had for the parked hand was 147 deg of joint travel away.
* **The world is an obstacle.** Every known object — lying where the config says, or standing where
  the robot put it — goes to the planner via `choreography.plan_inputs()`, with a 20 mm margin. The
  node prints `CLEARANCE [..]: <object> +N mm (arm, leg)` for each one every cycle. Positions come
  from the config now and from perception later; nothing is tuned to this layout.
* **A retreat that is safe for any surroundings**, every distance derived from the held object:
  `release` both hands slide straight up (the lower one to `CLUTTER_Z` = 0.14 m — above anything
  lying on the floor, the widest surveyed object being 110 mm across); `clear` the lower hand then
  backs straight out by `backout_distance()` — fingertips `TIP_CLEAR` = 60 mm off the object;
  `retreat` both rise; `park` the planned path home.
* **Hover, settle, descend.** The hover is its own leg and the arms settle there before descending.
* **The path search counts every waypoint.** It used to maximise the single worst clearance, which
  goes blind once one point is unavoidably tight — and planning the trip home put the left wrist's
  known ~12 mm unroll brush into the path, after which the settle drifted from +15 mm off the floor to
  -0.2 mm. Now it minimises a summed penalty (shortfall below 20 mm, heavy weight on anything within
  3 mm of contact) plus a cost on large joint steps, so it does not swing the elbow 42 deg between two
  waypoints — which had carried a forearm 4.5 mm past the box just placed.
* **Planning 4x faster**: pruned capsule checks, a 10 deg swivel grid — ~2.5 s per object here, from
  10.6 (the laptop took 43 s).
* The **suction cups** were written in URDF syntax inside a `<gazebo>` block, which Gazebo cannot
  parse, so they were never built (the console warnings) — and their `rpy` would have stood them 15 mm
  proud of the pad. Now a proper link visual, flush. `verify_node` / `task_node` exit cleanly on Ctrl-C.

## Verified (offline — NOT yet run in Gazebo)

```
test_flip.py   50 pass, 0 fail        harness.py   28 / 28
plan, parked to parked, 88 waypoints: worst +15 mm (floor, lower hand at touchdown), arm-arm >= +21 mm
self-collision through the handling: >= +1.8 mm; after release: the known wrist-unroll brush, ~-12 mm (visual only)
sampled along the REAL paths (joint-space between waypoints):
    other object                 >= +28 mm        largest joint jump 45 deg
    object just placed (arms)    >= +23 mm        way home (whole arm) >= +50 mm
```

Broken on purpose and caught: wrapped joint steps, a wall-clock deadline, a sideways back-out at floor
height, the blind jump home (the harness then sees a 153 deg joint jump), an unpinned plan, no settle
at the hover.

Read in the next Gazebo log: `ARMS SETTLED` (both should say settled), no `arms did not converge`
lines, the `CLEARANCE` lines per object, `LIFT CHECK` / `FLIP PROGRESS` tracking, and the stand/drift
checks. The cycle is slower in wall time on a laptop that simulates below real time — that is the
waits now being honest.


# 28 SEPTEMBER — HEIGHTS FROM THE SURFACE, AND ONE SHARED ROBOT WITH PICK-PLACE

## Every height is measured from the surface the object lies on

Each object now declares `surface_z` — what it lies on and is stood up on: `0.0` for the floor, a
shelf's or table's top otherwise — and `cz` / `upright_cz` are its centre heights **above** that
surface. A shelf is added by declaring it under `fixtures` (a box, written as the world file writes
it) and setting the objects' `surface_z`; nothing else changes.

* **Follow the surface exactly:** the grasp, the set-down, the release, the lower hand's climb above
  clutter (`CLUTTER_H` = 0.14 m above the *surface*), the upper hand's retreat height (from the
  object's top).
* **Stay tied to the arm:** the flip station `flip_z` (0.24, the swept reach sweet spot) — raised by
  `flip_height()` only as far as keeps the turning object `FLIP_CLEAR` = 30 mm above its surface — and
  `RETREAT_Z_MAX` (0.40, the arm's reach).
* **The floor stays the floor** for the planner; a raised surface is a solid box obstacle. The planner
  gained exact **boxes** (fixtures) and exact **cylinders**: a bottle used to be a capsule 45 mm too
  long at each end, and a cuboid a core capsule plus edge lines. Both are now exact solids.

## The raised surface found two faults the floor had hidden

1. **The phantom bottle top.** On a 0.10 m table the retreat is capped by reach (0.40 m), 60 mm above
   the bottle's real top — and the capsule's round end added 45 mm to that top. Fixed by the exact
   cylinder.
2. **A fingertip swept across the object's top on the way home.** After the retreat the upper hand's
   fingers still reach across the top; the trip home rotates the wrist straight away, and the rotation
   dips a fingertip. On the floor it is 140 mm up and harmless; on the table it passed 4 mm from the
   bottle. Backing the hand out is impossible — its wrist is 0.338 m from the shoulder against a 0.36 m
   reach — so a new `withdraw` leg slides the upper hand ON along its own fingers, towards its own side,
   until the tips are `TIP_CLEAR` past the object's far side (`slide_off_distance()`, derived); only then
   does `park` turn the wrists. Table: +4 → +21 mm (bottle); floor: +52 → +59 mm.

The envelope at the current 0.30 m station: surfaces up to about **0.14 m** (bottle) / 0.16 m (box).
Above that the upper hand's retreat runs out of reach.

## Shared with pick-place, byte for byte

`ik.py`, `collision.py`, `arm_commander.py`, `wall_ref.py`, plus two new files:

* `motion.py` — the parked pose, the planned trips to and from it, and the grip geometry;
* `node_base.py` — every task primitive: sim-time waits, grippers, grasp and release, every check,
  localisation, facing, recentring, planning and sending a leg, the protective stop, the slip monitor
  and the run loop.

`task_node.py` is now only the reorient-specific part: the flip, the stand checks, and the world
model. `SHARED_FILES.sha256` at the section root lists the shared files with their hashes, is identical
in both sections, and each suite fails if a file drifts. Reorient also **recentres** now, as pick-place
always did (inside the 25 mm deadband it does nothing).

## Verified (offline — NOT yet run in Gazebo)

```
test_flip.py   56 pass, 0 fail
harness.py     on the floor: 31/31;   on 0.10 m tables (config change only): 33/33
floor plan, parked to parked: worst +15 mm (floor), arm-arm >= +21 mm   (unchanged)
0.10 m tables: tables +15 mm (the lower hand at touchdown, as on the floor), the object on the way home
               >= +12 mm between waypoints, other objects >= +29 mm
```

Broken on purpose and caught: no slide-off before the wrists turn, the clutter climb measured from the
floor, the flip station ignoring the surface, bottles modelled as capsules again, the node ignoring
`surface_z` (the harness sees the object never set down on its table).


# 28 SEPTEMBER, LATER — THE STAND-UP IS SHARED WITH PERCEIVE

The perceive section stands objects up exactly as this one does, so the stand-up moved out of
`task_node.py` into **`flip_task.py`**: the flip's parameters and checks, the whole-cycle plan and
`stand_up(name, xy, psi_pick, ...)`, which runs from "plan it" to "home". `task_node.py` now only finds
each object from the config and hands it over. It is a pure refactor: the harness's entire output, every
node log line on the floor and on tables, is byte-identical before and after.

`choreography.py`, `flip_task.py` and `verify_node.py` form the manifest's **flip** group, shared with
perceive-7dof. The six files of the **all** group are shared with pick-place too. `verify_node` now takes
"where it started" from the first ground-truth pose instead of the config, because perceive's config
holds no positions. `node_base.run()` gained a `before_cycles()` hook, a no-op here; perceive surveys
the room in it.

Offline: 56 checks, harness 31/31 on the floor and 33/33 on tables, unchanged.

