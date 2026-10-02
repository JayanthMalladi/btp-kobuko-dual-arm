# A bimanual mobile manipulator that stands objects upright — the whole story

This is the narrative record of the project: where it started, what broke, why the
robot has the shape it now has, and what is genuinely proven versus merely written
down. It covers **pick-place** (section A) and **reorient** (section B) in depth, and the
7-DOF **perceive** (C) and **navigate** (D) sections from §13 on.

The through-line is worth stating up front, because it took a long time to see:
**almost every failure in this project was a margin that was never checked, or a
check that could not fail.** Very few were exotic. The interesting ones are below.

---

## 1. Where it started: a 4-DOF arm, and why that was the wrong shape

The first design gave each arm four degrees of freedom. That is enough to put the
hand anywhere in its workspace, and positions were never the problem — every hand
position in the task is reachable at 4 DOF.

Orientations are the problem. Holding an object rigidly with two hands means both
position **and** orientation follow the object:

```
hand position(t) = centre + R(t) · (hand position(0) − centre)
hand rotation(t) = R(t) · hand rotation(0)
```

The second line is what kills 4 DOF. To keep a rigid grip, each hand's approach
axis has to rotate with the object, and a 4-DOF wrist has no axis to do it with.
A 4-DOF arm can orient its hand only within a single vertical plane, and which
plane is not a free choice — it is dictated by where the hand has to be.

**Three concrete failures traced back to that missing axis:**

1. **The gripper's orientation was not controllable.** The fingers close
   perpendicular to the arm's plane, so their direction was set by wherever the
   hand happened to be. Objects lying at −37° and +42° were gripped diagonally.
   That was not a bug to fix; it was a degree of freedom that did not exist.
2. **The mid-air flip was geometrically impossible, so it kept being
   approximated.** The old lift-then-rotate arc existed only because a direct
   rotation was unreachable, and it never produced a truly upright object.
3. **Reorientation collapsed to a single arm**, abandoning the bimanual premise
   that the whole experiment is about.

### Why 6 and not 5

Five DOF adds a roll about the approach axis. That frees the gripper's *spin* —
enough to lay the fingers across any object axis — so **5 DOF fixed grasping**.
But the approach *direction* stays trapped in the arm's plane, and a 90° flip needs
the approach direction itself to rotate. So 5 DOF fixed the easy half and left
reorientation impossible.

### The test that proves it

`PROJECT_STATUS.md` had claimed for weeks that a configuration sweep proved this.
**It did not exist** — the document cited a proof nobody had written. It exists now,
as `test_the_flip_is_impossible_at_4_and_5_dof_and_solvable_at_6`.

Method: solve the real flip waypoints with the full 6-DOF IK, then ask whether the
answer would still be available with axes removed. A 4-DOF arm has no wrist roll
(j4) and no tool roll (j6), so it can only reach a pose whose solution needs both at
zero. A 5-DOF arm gains tool roll but still needs j4 at zero.

```
40 configurations  (2 objects x 10 flip angles x 2 hands)

  6 DOF solves 40/40
  5 DOF solves  4/40      wrist roll j4 must be zero
  4 DOF solves  0/40      j4 and j6 must both be zero

how far the "missing" axes are actually driven:
  worst |j4| wrist roll     96.1 deg
  worst |j5| wrist pitch   133.1 deg
  worst |j6| tool roll     159.9 deg
```

A locked axis cannot be driven, so any configuration needing a non-zero value on it
is unreachable. The margin is not marginal: the flip demands 96° of the very axis a
5-DOF arm lacks.

**Why 6 costs almost nothing.** The three wrist axes intersect, so the IK stays
closed-form and decoupled: subtract the gripper length along the approach direction
to get the wrist centre, solve the first three joints with the cosine rule, then
extract the last three from the residual rotation as X-Y-X Euler angles. No
iteration, no numerical solver. Two extra servos, ~110 g each at the wrist, about
0.35 N·m of a 6 N·m shoulder budget.

The strongest framing: **6 DOF is the minimum for arbitrary rigid-body
manipulation** — three to position, three to orient — which is why essentially every
industrial manipulator has six. The 4-DOF design could translate objects but not
reorient them, and reorientation is the premise.

---

## 2. Section A — pick-place: 35 faults, and the ones worth remembering

Section A picks three objects off the floor and places them on a shelf. It is the
only section confirmed working in Gazebo, and it took roughly 35 catalogued faults
to get there (all of them in `ERROR_CATALOGUE.txt`). Four are worth retelling.

**The robot was scanning its own arms.** The LiDAR sat at z = 0.460 and the wrists
at 0.440, 0.26 m away — inside the 0.15–1.60 m band. Wall fits came back with
`rms 105 mm` and `face()` landed 23° off. Moving the LiDAR to 0.68 and the walls to
0.90 took the fit to `rms 1 mm`. The robot had been navigating by looking at itself.

**The object was welded to the base, so its world angle never changed.** The code
recomputed `psi_now` from the floor-time world axis each cycle, but a welded object
turns *with* the base, so its base-frame angle is constant. The result was commanded
rotations of 148° and 267° and a wrist driven 0.388 m beyond reach.

**Reach was the binding constraint, and the margin was 4 mm.** At link length
0.160 the lift and base-clearance windows overlapped by 4 mm against a ±10 mm aim
correction — a coin flip dressed as a design. Links went to 0.180 and the conflict
was removed rather than balanced. This is the template for most of what follows.

**Gazebo ignores `<topic>` for contact sensors** and names them itself, so the
bridge has to carry the long `world/.../contact` name and remap. An hour lost to a
sensor that was publishing perfectly, just not where anyone was listening.

Section A now stands at **60 offline checks plus a 9/9 headless harness**, and is
confirmed in Gazebo with all three objects.

---

## 3. Section B — reorient: the long arc

Section B is the premise of the project: find an object lying in an unstable
orientation, pick it up with **two** arms, rotate it mid-air, and set it upright.

### The process fix that changed everything

Four bugs reached the test laptop that only surface by *running* the node. So the
suite gained a **headless harness**: it stubs `rclpy` and every message package in
`sys.modules`, instantiates the **real** `TaskNode`, and drives its **real**
`cycle()` against a fake robot that integrates `/cmd_vel` into a true heading,
synthesises a LiDAR scan, echoes commanded joints, models finger stall, and carries
held objects. It caught all four in seconds. Offline geometry tests check what the
code *computes*; the harness checks what it *does*.

### The startup windmill

Every arm joint loaded at `initial_value 0.0` — which is both arms straight out,
each hand at r = 0.524 m, 0.35 m outside the base radius. The first command was
therefore a 126° step. At a raised gain that whipped the arms, the protective stop
froze them extended, and `face()` then rotated the base with two 0.52 m arms out.
The bottle was thrown 3.153 m and the wall fit dropped from 165 beams to 9.

Fix: all 12 arm joints now load *at the travel pose*. Worth noting that
`pick-place`, `perceive` and `navigate` all still had this fault long after
`reorient` was fixed — and no offline test catches it, because it only exists at
spawn.

### The box that was off by 53°

`psi_pick` was computed at line 672; the base turns at line 680. The grasp used the
**pre-turn** heading. For the bottle, azimuth 0, that is 0.00° of error. For the
box, azimuth −55, it is **53.33°** — putting each hand 67 mm from the end it aimed
at.

The only object that had ever worked was the one where the bug is arithmetically
invisible. A randomised-yaw trial would have caught it on the second attempt, which
is why that study is still the highest-value work left.

### The slip monitor was measuring geometry, not slip

It compared the object's centre against the midpoint of the two hands in the base
frame. But both grasp points sit `grip_dz` off the object's axis along the object's
*own* up, so that offset **rotates with the object**:

```
apparent movement = 2 · grip_dz · sin(θ/2)
                  = 6.5 mm at 15°, exactly 15.0 mm at 34.9°
```

It aborted every flip at 35°, in both grasp modes. The weld run settled it beyond
argument: an object *rigidly joined* to the palm reported 15.0 mm of slip. Measuring
in the left hand's own frame cancels the rotation, because a held object is
stationary there by construction.

### Four checks that could not fail

Written by me, each reporting success on a run that had already failed:

- `check_handover` measured whether the object moved when the lower hand released —
  but it was welded to the *other* hand, so it could not move. It would have passed
  with the right arm physically removed.
- `BIMANUAL CHECK` counted contacts while the weld had filtered the contact sensors
  blind, so it read 2/2 on hands touching nothing.
- `REGRASP HELD` compared slip against a reference `regrasp()` had just re-captured,
  so it always read ~0. It reported HELD on an object lying on the floor.
- A harness check compared a measurement with itself, via a dict key that did not
  exist.

**A check that cannot fail is worse than no check, because it manufactures
confidence.** Every guard added since has been broken on purpose to confirm it
fires.

### The closed-chain fight

With the grasp finally real, the bottle still came out of the hands. The
measurement that explained it: **a wrist carrying a 4.41 N object reported 19.5 N —
4.4× its weight.** Gravity cannot do that. It was the two arms pushing against each
other through the object.

The cause: there is no PID anywhere in this robot. `gz_ros2_control` turns position
error into a *velocity* with a single proportional gain, making every joint a
first-order lag — 0.53 s at gain 1.9. The two arms carry different shares (62/38),
so they lag by different amounts, and two rigid grasps on one rigid body is an
over-constrained closed chain with nowhere to put the mismatch. It becomes force.

Fix: **asymmetric grip.** The holding hand closes at 6 N, the supporting hand at
1.5 N, so the support can transmit only μN of shear before it slides along the
object. The internal force is capped *by construction* rather than by how well the
controller tracks. Peak wrist load fell from 19.5 N to 8.1 N and both hands
measurably shared the load, 65/35.

A genuine dead end along the way: adding a velocity command interface as
feedforward made tracking **worse** — worst wrist errors went from 0.299/0.256/0.213
rad to 0.621/0.513/0.470 — because declaring both position and velocity makes the
plugin apply two targets to one joint. That was reverted.

### The gripper, which took five attempts

This is the least flattering part of the record and the most instructive.

| attempt | what happened |
|---|---|
| flat pad, 3 N | margin was **0.98×** — dead even. Dropped. Diagnosed as a torque famine. |
| ridged jaw | ridges centred on the pad's midpoint instead of the object's equator, so the upper one sat **47 mm off the object, in free air**. One line contact, biased onto the upper curve, which wedges a cylinder *downward*. |
| ridges corrected | placement fixed, but the torque requirement it was built for turned out not to exist (see below). |
| flat pad, 60 mm long | `close` was left at 0.054 — sized for the 6 mm ridge that had just been removed — so the fingers **closed 3 mm short of the object** and mimed an entire cycle over a bottle that never moved. 32 offline checks passed, because the test's `PAD_REACH` still assumed the ridge. |
| two-phalanx finger | current. See below. |

Two numbers were wrong for most of that:

**The torque requirement.** It was quoted as 0.375 N·m = m·g·half_length, and a jaw
redesign plus a doubled finger force were both aimed at closing a supposed 4.2×
deficit. That is the requirement for a **horizontal** object, and the object is only
horizontal while *both* hands hold it. Carried in one hand the lever arm is
`|half·cos θ − grip_dz·sin θ|`, which passes through **zero at 73.6°**. The real
requirement at the handover was 0.092 N·m. The failure was never a famine; it was a
0.98× margin.

**Capture range, which nobody had computed at all.** A flat pad's face sits 42 mm
from the hand centreline against a 45 mm radius, so it overlaps the object by 3 mm.
The positioning error it has to survive is ~8 mm of aim residual plus 20–60 mm of
wrist tracking error. The log had been saying so for runs on end:
`left 1/2 touching, right 1/2 touching` — one finger per hand, the other closing
into air. **With one finger per hand there is no pinch at all.** The bottle was
being *cradled* between two palms, which lifts and flips perfectly well and
collapses the instant one hand opens.

### Where it is now

The rigid plate could never have worked, and the reason is geometric: the object's
equator sits `grip_dz + LG` = 95 mm down the finger and the plate ends at 110 mm, so
it reaches 15 mm past the widest point and runs out. Ridges, pad length, friction
and force only ever rearranged contact *above* the equator.

Each finger now has a **30 mm distal phalanx hinged at the plate's end**, curling
inward up to 51° as the hand closes:

```
curl     tip below equator   reaches inward   needs     floor gap
45 deg       36.2 mm             21.2 mm      15.3 mm     8.8 mm   WRAPS
51 deg       33.9 mm             23.3 mm      12.4 mm    11.1 mm   WRAPS
```

Two per hand close into a **basket rather than a pinch**, so holding the object
stops depending on millimetre alignment. This is the two-phalanx underactuated
principle used by real adaptive grippers. In hardware one tendon and a return spring
would drive both segments; here the curl is commanded in step with the closure,
because passive spring joints are not dependable across Gazebo physics engines.

**Section B stands at 36 offline checks and a 12/12 harness. It has not yet been
confirmed in Gazebo.** The previous run picked the bottle up and flipped it with both
hands sharing load before the grasp failed at the handover, so the lift, the turn and
the load-sharing are real; the grasp is what the current change addresses.

---

## 4. What this project taught, in four lines

1. **Check the margin, not just the sign.** 0.98×, 4 mm, 3 mm, 5 mm — nearly every
   failure was a quantity that was positive but too small, and nobody had divided.
2. **A check that cannot fail is worse than none.** Four of them shipped and each
   reported success on an already-failed run. Break every guard on purpose.
3. **Derive constants, never restate them.** `close` and `PAD_REACH` disagreed
   across two files and a gripper that could not touch the object passed 32 tests.
   Both are now read from the URDF.
4. **Run the code, not just the arithmetic.** The harness caught four bugs that
   every offline geometry test had waved through — and the operator watching the
   simulation caught several the arithmetic never would have.

---

## 5. It works — and what the last stretch took

**2026-09-23: both objects reoriented and standing upright.**

```
bottle  PASS  tilt 0.0 deg from vertical, drift 0.003 m, height 0.120 m
box     PASS  tilt 0.0 deg from vertical, drift 0.014 m, height 0.110 m
RESULT: 2/2 objects standing upright
```

Four things between the two-phalanx finger and that result.

### The flaps were carrying the object on their own

The operator saw it before any arithmetic did: once lifted, the bottle rested on the curled
tips and made **no contact with the flat pads at all**. The cause was mine and it was the
same mistake for the third time — the tip reach was bounded from BELOW (it must get under
the equator) and never from ABOVE. At 0.80 rad the tips sat **5.9 mm inside the object's
surface**, pushing it outward until it lifted clear of the pads and balanced on two narrow
lines with nothing resisting a tilt. Curl went to 0.637 rad, where the tip bites 2.0 mm and
is still 32.7 mm below the equator, so pad and tip bear together.

That completed a pattern worth naming: **ridges proud of the pad, tips over-reaching, a
suction cup 1 mm proud, `close` left sized for a removed ridge, and a distal segment that
lengthened the finger while `collision.py` still measured the plate alone.** Five instances
of one error — something added to the finger whose downstream consequence was not
re-derived. The fix is structural: every such constant is now READ FROM the file that
builds the robot, with a test that fails when two files disagree.

### Suction cups, and an honest caveat

Four 30 mm cups, flush with the pad faces: 42 N per cup at -60 kPa, 84.8 N on the holding
hand against a 4.41 N object. Suction sidesteps both problems that had dominated the
project, because it does not depend on geometry — the cup seals wherever it lands and holds
over an AREA rather than a line.

The caveat is coded rather than buried: attaching pulls the object into the robot's
kinematic tree, so Gazebo filters finger-object collisions and the contact sensors go quiet.
`BIMANUAL CHECK` and `HANDOVER CHECK` now SAY they are not measurable in suction mode rather
than reporting a failure that is an artefact.

### The check that finally made failures legible

Until this point the rotation had exactly one instrument running — the slip monitor, which
measures the GRIP. Nothing measured the TASK, so a failed flip reported one line:
`axis 90.0 deg from vertical, NOT UPRIGHT`. That is the pose it STARTED in, so the object
either never turned, turned and came back, or was dropped at an unknown moment, and the log
could not distinguish them. Every failed run looked identical at the end.

The flip is now driven in three segments with the true tilt sampled after each:

```
FLIP PROGRESS: commanded 23 deg -> 71.0 from vertical (expected 66.7, off 4.3)  tracking
               commanded 47 deg -> 47.7 (expected 43.3, off 4.4)                tracking
               commanded 70 deg -> 25.3 (expected 20.0, off 5.3)                tracking
```

An unplanned bonus: **convergence errors collapsed from 0.621 rad to 0.099**, because three
short moves accumulate far less first-order lag than one long one.

### Why the handover exists at all

It is not a design choice and it is not about the gripper. At 90 degrees the object stands
vertical, so its two ends — and the two hands gripping them — lie on ONE VERTICAL LINE
170 mm apart. Both arms must then reach the same (x, y) column and differ only in height,
and with shoulders bolted 240 mm apart they meet in the middle. The colliding pair is the
lower hand's palm plate against the upper arm's upper link:

```
flip angle   arm-arm clearance   hand separation (horiz / vert)
   0 deg        +122.8 mm           170.0 / 0.0
  70 deg         +41.8 mm            58.1 / 159.7
  90 deg         -11.4 mm             0.0 / 170.0
```

Watch the horizontal separation collapse to zero. Every grasp separation from 30 mm to
100 mm collides; it is the kinematics of two arms on a shared base, not a tunable.

**The derived consequence:** a longer object clears it, because wider-spaced hands stay more
EXTENDED instead of folding past each other. 290 mm clears with +10.6 mm, 310 mm with
+26.3 mm. So there is an object-length threshold above which the reorientation is fully
bimanual and below which the last 20 degrees must be single-handed. That threshold is a
result, not a limitation.

## 6. What the mass budget added

`MASS_BUDGET.md` was written to answer whether the shoulders could be widened, and found
three things the project had never checked:

- **the wrists are over-specified 25x** (0.54 N.m needed, 12 N.m declared) — my error, from
  a torque-saturation diagnosis I later retracted and never revisited
- **the shoulder does not close at all**: 5.68 N.m needed against 3.53 N.m continuous from
  the best smart servo in this class. A gravity counterbalance spring fixes it for ~$30 and
  120 g; shorter links and lighter payload both FAIL to close it on their own
- **the robot tips forward** with both arms at full extension and loaded (-18.5 mm of
  margin). The task never goes there, but nothing prevented it and nothing stated it

And the result that reframes the whole debugging history: **the error budget.** The jaw
captures +/-15 mm, and three MEASURED terms — base parking 9.0, heading residual 2.4, wrist
lag 6.6 — root-sum-square to **11.4 mm, 76% of the window**, with five further contributors
entirely unquantified. The grasp was never failing from one bug at a time. It was failing
because the stack-up was never budgeted, and every fix adjusted the window while the
contributors went unmeasured.

---

## 7. The object survey — and why the shoulders have to move after all

Section 6 concluded that lengthening the object was a better lever than widening the
shoulders. **That conclusion was wrong**, and the reason is that it never checked what
household objects actually measure. The robot should fit the objects, not the reverse.

### What the target objects actually are

| object | length | across | fits the jaw? | fully bimanual at 290 mm? |
|---|---|---|---|---|
| soda can 330 ml | 115 | 66 | yes | no |
| tall can 500 ml | 168 | 66 | yes | no |
| toothpaste carton | 180 | 40 | yes | no |
| book, paperback | 200 | 130 | **no — too wide** | no |
| milk carton 1 L | 200 | 70 | yes | no |
| shampoo bottle 400 ml | 220 | 70 | yes | no |
| **water bottle 500 ml PET** | **220** | **68** | yes | **no** |
| beer bottle 330 ml | 230 | 60 | yes | no |
| Pringles tube | 230 | 75 | yes | no |
| tissue box | 240 | 120 | **no — too wide** | no |
| pasta box 500 g | 250 | 80 | yes | no |
| spray cleaner 750 ml | 260 | 90 | yes | no |
| thermos flask | 280 | 75 | yes | no |
| water bottle 1 L | 290 | 85 | yes | yes |
| cereal box | 300 | 200 | **no — too wide** | yes |
| wine bottle 750 ml | 310 | 75 | yes | yes |
| water bottle 1.5 L | 320 | 90 | yes | yes |
| soda bottle 2 L | 330 | 110 | **no — too wide** | yes |

Length: min 115, **median 235**, mean 241, max 330 mm.

**13 of 18 (72%) fall below the 290 mm fully-bimanual threshold** — including a 500 ml water
bottle at 220 mm, which is the single most representative object in the set. Demanding
>= 290 mm would mean choosing objects to suit the robot, which is the wrong way round and
would not survive the question "why that bottle?".

### So what do the shoulders have to be?

Minimum shoulder separation for a clear two-handed 90 degree pose, by object length:

| object length | grasp half-separation | shoulder Y needed | within the 176 mm deck? |
|---|---|---|---|
| 180 mm | 55 mm | none found | **no** |
| 200 mm | 65 mm | ±175 mm | yes |
| 220 mm | 75 mm | ±165 mm | yes |
| 240 mm | 85 mm | ±175 mm | yes |
| 260 mm | 95 mm | ±165 mm | yes |
| 290 mm | 110 mm | ±120 mm (current) | yes |
| 310 mm | 120 mm | ±120 mm (current) | yes |

**Widening to ±170-175 mm makes the whole practical range 200-330 mm fully bimanual**, and it
stays inside the 352 mm deck, so the shoulders remain over the wheel footprint.

Below 200 mm nothing works at any sane separation, and that is physically reasonable: a short
object gripped at both ends puts the two hands very close together, and two arms on a shared
base cannot stack that tightly. **That gives a defensible regime boundary** — objects above
~200 mm are reoriented fully bimanually, objects below it use the 78%-then-handover path. Both
behaviours are demonstrable and the boundary is derived rather than asserted.

**Caveat on those numbers:** the requirement is not monotonic in object length (220 mm wants
±165 mm while 240 mm wants ±175 mm), which means the critical capsule pair or the IK branch
changes across the range. The table is a 5 mm-resolution sweep and should be re-run finely
before committing to a mounting position.

### A second envelope gap the survey exposed

**Four of eighteen objects are too wide for the jaw**, which handles about 90 mm across: a
paperback (130), a tissue box (120), a cereal box (200) and a 2 L soda bottle (110). The
project has only ever been tested on 90 mm objects, so the jaw's width capacity was never
treated as a specification. Flat wide items are also the case where the curled tips are worst
behaved, since the wrap is sized for a cylinder.

### Revised recommendation

1. **Widen the shoulders to ±170 mm.** Now justified by the object survey rather than by
   convenience. Costs a re-derivation of the reach envelope, the aim window and the travel
   pose — all currently correct, so this is real work and should be done deliberately.
2. **Keep the handover path** for objects under ~200 mm rather than deleting it.
3. **Do not resize the objects.** The 240 mm bottle and 220 mm box stay as they are; they are
   representative, and that is the point.

---

## 8. 23 September — it worked, and then the collision model turned out to be the problem

**Both objects stood upright in Gazebo.** bottle tilt 0.0 deg / drift 3 mm, box tilt 0.0 deg /
drift 14 mm, right hand releasing at ~70 deg, `grasp_mode: suction`. That is the confirmed
result and the baseline nothing should regress.

Three faults the operator spotted from the screen before any check found them:

**The flaps carried the bottle alone.** The distal tip reach was bounded from BELOW (get
under the equator) and never from ABOVE, so at 0.80 rad the tips sat 5.9 mm INSIDE the
surface and levered the object clear of the flat pads. Curl -> 0.637 rad: bites 2.0 mm, still
32.7 mm below the equator, pad and tip bear together.

**The box engraved on one side.** Ruled out the obvious suspect first: a square presents
45.0 mm face-on and 63.6 mm corner-on, but the box spawns at roll 1.5708 and a cuboid on a
floor can only rest on a face. The real cause was the curl driving 16.1 mm into a FLAT face
against the 2.0 mm intended. Flat cross-sections now do not curl at all, because the pad
already bears over the full face height. TRAP: `bool('false')` is True, so a config
`round: false` arriving as a string would still have curled - the HARNESS caught that by
reporting a cuboid as round.

**The grippers sat inside the grey link.** I blamed the palm plate and moved it, which was
wrong on two counts - it was not the body in the photographs, and it cost 12.8 mm of arm-arm
clearance because moving it back put it nearer the upper arm. Reverted. The real fault was
the self-collision already on record: finger against its own forearm.

### The DOF investigation, and what it exposed

Two proposals were tested properly. **Leader-follower / impedance control CANNOT fix the
70 deg handover**: the COMMANDED waypoints collide by 24.4 mm with zero tracking error, so it
is kinematic, not a control error. **A shoulder-separation DOF** only reaches down to 290 mm
objects even choosing the best separation per length.

Then the elbow: for a given hand pose the elbow may lie anywhere on a CIRCLE. Six DOF samples
it at two points and each fails somewhere - elbow-up collides arm-to-arm at 90 deg,
elbow-down enters the base on the descent, and switching is a 207 deg jump. Seven DOF gives
the whole circle continuously.

**The validation took four attempts because the collision model was wrong three times.**
I rewrote the self-collision calculation inline each time instead of reusing it, producing
four copies with different conventions:

  1. included the ZERO-LENGTH wrist capsules - joint markers at the forearm's end, so a
     constant -43 mm in every pose including the parked one
  2. ranked bodies by a list containing those markers, making forearm and palm non-adjacent
     - a constant -41.6 mm
  3. looked up `THIN['fingerL']` when the key is `'finger'`, silently taking the 0.02 default
     instead of 0.006 - every figure 14 mm too pessimistic
  4. compared `palm_hub` against the forearm; the hub is bolted to it through the zero-length
     wrist joints and can never be separated - so every waypoint reported "blocked"

Fixed by promoting ONE `self_clearance()` into `collision.py` with all four failure modes
documented above it, and deleting the copies.

### The deeper fix: flat links modelled as flat

Every link is a BOX, and a circular capsule enclosing one over-reports by up to 20 mm in the
thin axis - the finger plate is 12 mm thick, its capsule 42 mm across. That slop is why every
figure came out as a BRACKET rather than a number, and several dead ends this month were the
model rather than the robot. `arm_capsules_fine()` now decomposes flat links into rows of
capsules of radius thin/2, honest in the direction that was wrong.

With it, one number instead of a range:

```
6 DOF, full cycle:    bottle -19.6 mm, 23 of 94 arm-poses intersecting
                      box    -19.7 mm, 21 of 94
7 DOF elbow swivel:   both objects, 47 waypoints, 0 blocked, min window 50 deg
```

**So the 7-DOF idea is confirmed by measurement.** `reorient-7dof/` exists as a clean copy
with `DESIGN_7DOF.md` carrying the joint placement, the closed-form IK with psi as an input,
the file list and the verification plan. NO CODE IS CHANGED YET - it baselines at 41 pass,
harness 12/12, so any later failure is attributable to the 7-DOF work alone.

### Lesson of the day

Three of the four wrong answers tonight were one calculation written four times. The geometry
was never the hard part; the duplication was. Derive once, put it where it belongs, and call
it from everywhere.

---

## 9. 24 September — the handover removed

`reorient-7dof` replaces the 70 degree handover with a **fully bimanual 90 degree flip**.
Both hands take the object from lying down to upright; the withdrawal, the single-handed
finish and the 81 degree wrist snap that came with pulling one hand off a carried object are
all gone, and the cycle is 37 waypoints instead of 47.

What made it possible was a seventh axis - a shoulder roll about the upper arm, giving the
elbow a whole circle to sit on instead of two points - plus a forearm slimmed from 28 mm to
20 mm. Measured: self-collision -19.6 -> +2.0 mm, arm-arm at the coaxial pose +5.6 -> +38.7 mm,
43 offline checks, harness 12/12.

Both changes are necessary and a test proves it by removing each in turn: with the swivel
pinned the cycle is INFEASIBLE, and with the 28 mm forearm restored the hand still presses
into it. A joint is easy to add and easy to credit falsely.

The instructive part was choosing the swivel. Three reasonable-sounding schemes failed -
stay-near-the-seed never walks to where the flip needs the elbow; widen-until-it-clears leaps
120 degrees and lurches; greedy hill-climbing gets stuck in a local maximum, and no value of
the step cap helped because the fault was the horizon rather than the cap. It is a PATH
problem, and solving it as one - maximin dynamic programming over (waypoint, swivel, wrist
branch) - worked first time. The wrist branch had to be searched together with the swivel,
because the second solution flips the palm over and so has a genuinely different clearance.

Two more of my own model bugs surfaced: `PALM_BOX` filled its row along the axis the capsule
already ran down, stretching a 140 mm plate to 258 mm and inventing a base collision; and
`THIN_HALF` held half the wide axis rather than the thin one. That is now six model errors in
two days against zero errors in the robot's geometry - the lesson of section 8 holding up.

---

## 10. 27 September — the offset was the walls, and the set-down becomes two-handed

**The grip offset.** The operator's photos showed one pad of each hand buried in the object and
the other flush. The cause was a constant: both LiDAR reference walls are 20 mm boxes centred at
-0.46, so their faces are at -0.45, and `wall_ref` used 0.46 — the centres. Every pose fix was 10 mm
off in x and y, which aims the bottle's grasp 7.1 mm across its closing axis against a ~±3 mm pad
window, and 12–14 mm along both objects toward the left hand's end. It survived because the
harness's fake LiDAR scanned walls placed at the same constant, so localisation was only ever
checked against itself. Now the constant is derived from the world file by a test, the harness
scans the world's walls, and the robot publishes its own ground-truth pose so a
`LOCALISATION CHECK` can say, every cycle, how far the wall fit is from the truth.

**Fully bimanual.** The flip already went to 90° with both hands, but the set-down sent the right
hand to a parked pose at the first lowering waypoint and the left lowered the object alone — on
screen, the old 70° handover again. Both hands now lower it, settle it and let go together; the
right hand, directly beneath the left, leaves by backing out sideways. The whole sequence lives
in one function, `cycle_legs()`, used by the robot and the tests alike, and the harness asserts
on the running node that the two hands never move relative to each other from grasp to release.

**Lesson of the day:** a measurement taken in the frame it is supposed to be checking cannot see
that frame's errors. The centring check, the harness's LiDAR and its carry model were all
self-referential in that way, and each hid something real.

## 11. 27 September, later — the retreat, and three faults underneath it

The next Gazebo run confirmed the offset fix and a two-handed cycle, then knocked the bottle over on
the way out and struck the box beside it. Three faults lay underneath, none of them in the retreat
geometry itself:

- **Joints wrapped.** The planner measured joint steps modulo 360°, but every joint stops short of
  ±180°, so a step it scored at 39° was travelled as 321° — the right upper arm spinning almost a full
  turn beside the bottle it had just stood up (`right_j2b off 4.865` rad).
- **Every wait ran on the wall clock** while the controllers ran on simulation time, on a laptop that
  simulates below real time — so each move was abandoned unfinished and the next one started early.
  Every flip segment gave up at exactly 31.5 s + 5 s. This is almost certainly the "arms do not
  converge" fault (E26) that had stood undiagnosed for weeks and been blamed on controller lag.
- **The parked pose was unreachable to the solver**, because it tips the upper arm back over the
  shoulder and `asin()` never offers that shoulder solution — so the arms had always reached and left
  parked by blind joint-space jumps.

The retreat was then redesigned to be safe whatever is around, rather than tuned to where the box
happens to lie: the hands slide straight up clear of anything on the floor before any sideways move,
back out only as far as the gripper geometry requires, and go home by a planned path; every known
object is an obstacle to the planner. Planning the trip home also exposed a blind spot in the path
search — maximising the worst clearance stops caring about everything else once one point is
unavoidably tight — so it now minimises a penalty summed over every waypoint.

**Lesson:** the joint that spun, the waits that expired and the pose that could not be solved had all
been there for weeks; each was hidden inside a motion nobody checked. Plan everything the robot does,
and check the path it actually takes, not just the points it passes through.

## 12. 28 September — one robot, and heights from the surface

The operator ran pick-place-7dof and watched the fingers close at the top of the blue box, holding
nothing. That section turned out to be a copy of the reorient code from before any of this month's
fixes, plus its own task node, and both had drifted. It waited on the wall clock with a 2 s grace, so on
a laptop simulating below real time the descent was abandoned part-way. Nothing waited for the arms to
arrive before the fingers closed. And it never read which objects are flat, so on the box the fingertip
phalanx curled straight into the face and held the pads off it.

So the two sections became one robot in code as well as in hardware. The IK, the planner, the wall fit,
the trajectory sender, the parked pose and every task primitive now live in six files shared byte for
byte, with a manifest each suite enforces; each section's `task_node.py` holds only its own cycle.
Everything reorient had learned (sim-time waits, settling, the suction carry, ground-truth checks,
planned trips home, the world as obstacles) reached pick-place by construction rather than by porting.

Every height is now measured from the surface an object lies on. A shelf is a declared box and a
`surface_z`, and the pick-place shelf came down from 0.17 to 0.10 m, which is the height reorient is
verified to stand objects up on. Checking reorient on a 0.10 m table found two faults the floor had
hidden. A bottle modelled as a capsule is 45 mm too tall at each end: obstacles are now exact boxes and
cylinders. And a fingertip swept across the object's top as the wrist turned for home: the upper hand
now slides off along its own fingers first.

**Lesson:** two copies of working code are one working copy and one that is quietly going stale. Test
a design on the case it was not built for; the floor hid two faults that a 10 cm table showed at once.

## 13. 28 September, later — perceive: it could see, it just could not say so

"It couldn't detect objects, maybe the camera wasn't working." The camera was working. The perception
node read two object heights it never loaded, so the first frame with an object in it raised
`KeyError`, the node died, and the task timed out on every object. Behind that crash stood two more
faults the old suite could not show. The measurement treated each blob as a flat rectangle, and it was
tested against the same flat rectangle. From a camera 71° down, a standing bottle is a tall silhouette
pointing at the robot, so it read as lying, 59 mm off, and ungraspable. And the robot's own parked
hands sit between the camera and the workspace: no camera position sees past them.

The vision now predicts each object's true silhouette and fits pose and resting state to its area
moments, not to a minimum-area rectangle, whose orientation flips on a rounded blob. It is tested on
real silhouettes and on rendered images. The arms move to a look pose before every look.

The section was rebuilt on the shared code: a perceived object is stood up by reorient's own
`stand_up()`, now shared as `flip_task.py`. Reorient's harness output was byte-identical before and
after that move.

**Lesson:** a test that generates its input from the model it is testing can only ever agree with it.
Generate test inputs from the world, not from the code's own picture of the world.

## 14. 28 September, later — navigate: getting there, and the stretch where it cannot see

The last section puts the robot and its three objects metres apart in a 5 m room and gives it
the whole job. It scans for them, ignores the one standing, drives to each lying one, stands it
up, backs away, and scans again until all three stand. It is built from the other three
sections, not beside them. Every primitive, the stand-up and all the seeing are the shared files.
The shared `node_base` gained two hooks: the pose fit and the object loop. What navigate adds is
the room localisation, the approach geometry, the routes and the order of work.

**The goal is inherited.** The stand-up is verified with an object 0.30 m dead ahead and its axis
across the reach. A fixed base can turn to put an object ahead, but it can never change the angle
between the object's axis and the line to it. That is why perceive has to refuse objects lying the
wrong way. A base that drives can stand square to the object's side, on either side, and that is
the park pose.

**The robot is blind for part of every approach, by geometry.**
- The mast camera sees across the room. But with the arms out of the way in the look pose, its
  bottom rows are arm, so it sees an object whole only from 1.0 m out.
- The workspace camera sees a lying object whole only inside 0.45 m.
- So between 1.0 and 0.45 m neither camera can measure the object. The approach re-measures at
  1.15 m, drives the blind 0.73 m on the LiDAR wall fix alone, and measures again at 0.42 m.
- A blob that reaches into the arm band is refused, exactly like one at the edge of the image.

**Localisation had to change with the world.** The two-wall L sits behind a fixed base. In a room,
the robot fits whichever of the four walls it can see, predicted from the last fix carried
forward by odometry. The harness's odometry is 146 mm out by the end of a run, and every arrival
still comes from the walls, within a few millimetres.

**Offline running found three faults no single section had shown.**
- **An unseen object crashed the shared stand-up.** An object the robot had not seen had an empty
  world model, and the clearance report took a minimum over it. Perceive would have crashed the
  same way if its survey ever missed one.
- **An object behind another was measured anyway.** A box half hidden behind the bottle fitted to
  a pose 288 mm from the truth. `detect` now refuses a blob that touches another object's from
  behind; on one floor, the nearer object's foot is lower in the image.
- **A hidden object stayed hidden.** The robot now scans again from 0.8 m to the side of whatever
  could be hiding it.

**Lesson:** each section was correct alone. The faults were in what only the combination
exercises: an object not yet seen, one standing behind another, a view blocked by the robot's own
arms at a range no fixed-base section ever looked at. That is why the harness runs three rooms and
not one.


## 15. 28 September — the mass budget, recomputed

With all four sections running on one robot, `MASS_BUDGET_7DOF.md` was checked against the robot
as it now is. The calculation behind it had never been kept, so it is now a script,
`mass_budget_7dof.py`, placed on the real poses from the shared planner.

- **The sensor mast was never in the payload budget.** Nor were the LiDAR, the cameras and the
  suction pump: 0.74 kg on the same 5 kg rating. The 1.19 kg of headroom is really 0.45 kg, and
  holding the 0.50 kg box puts the deck 1 % over the rating. That is tolerable only because the
  robot never drives holding an object; pick-place does turn in place with one.
- **The tipping margins were pessimistic**, because they left out the base's own mass. The worst
  stand-up pose keeps 48 mm, not 11.
- **Driving adds a braking case.** A planned stop is gentle, but an instant stop could pitch the
  parked robot onto its front caster. A deceleration limit is recommended and not yet applied.

**Lesson:** a budget whose arithmetic is not kept cannot be updated, only rewritten. Keep the
calculation next to the numbers.
