> SUPERSEDED by MASS_BUDGET_7DOF.md, which analyses the seven-DOF arm.
> Kept because it is the six-DOF baseline every 7-DOF figure is compared against.

# Mass, torque and payload budget for the bimanual arms on a Kobuki base

Written before deciding whether to widen the shoulder mounting, because the widening
question cannot be answered without this. Figures for actuators are from the
smart-servo class normally used at this scale and should be confirmed against current
datasheets before anything is ordered; the *structure* of the argument does not depend
on the last significant figure.

---

## 1. The ceiling

The Kobuki base is rated at **5 kg payload** on a hard floor (less on carpet, and its
threshold-climbing ability degrades as payload rises). Everything above the deck lives
inside that number: both arms, all twelve actuators, the mount plate, wiring, controllers,
and the objects being carried.

So the whole design obeys one inequality:

```
x1 (mechanism: arms, actuators, structure, electronics)
  + x2 (payload: the objects)
  <= 5 kg
```

Every gram spent on the mechanism is a gram unavailable for payload. That is the trade
the rest of this section quantifies.

## 2. What the simulation currently claims is not physical

`arm.xacro` declares link masses of **0.07 kg** for a 180 mm link, 0.03 kg per finger and
0.012 kg per distal segment. A 180 mm structural link with an actuator inside it is
200-400 g in reality. The simulation is roughly **5-10x light**, which is fine for
kinematics and clearance work — which is all it has been used for — but it means no
conclusion about payload or base loading can be drawn from the current model. That is
precisely why this section exists.

## 3. Torque actually required, per joint

Computed from the geometry (L1 = L2 = 0.180, LG = 0.070) with a 0.45 kg object and a
realistic hand assembly of ~0.29 kg:

| joint | moment arm | continuous torque needed | currently declared |
|---|---|---|---|
| wrist j4-j6 | 0.070 m | **0.54 N·m** | 12.0 N·m |
| elbow j3 | 0.250 m | **3.06 N·m** | 12.0 N·m |
| shoulder j2 | 0.430 m | **5.68 N·m** | 12.0 N·m |

**The wrists are over-specified by a factor of about 25, and that is my error.** I raised
them from 3.5 N·m to 12 N·m on the theory that torque saturation was causing the
convergence errors. I later established that the cause was controller *lag*, not
saturation — there was 2.2x of headroom at 3.0 N·m — and then never revisited the 12 N·m
figure. At the far end of the arm it is the most expensive place in the machine to carry
mass, because it loads every joint inboard of it.

Note that **stall torque is not a continuous rating.** Smart servos sustain roughly a
third of stall thermally, so a 12 N·m stall unit delivers about 3.5 N·m continuously. The
12 N·m figure is therefore defensible *as a stall rating at the shoulder* and indefensible
at the wrist.

## 4. Actuator selection and the mass spiral

| class | stall | continuous (stall/3) | mass | unit cost |
|---|---|---|---|---|
| XM430-W350 | 4.1 N·m | 1.37 N·m | 82 g | ~$280 |
| XH540-W270 | 7.0 N·m | 2.33 N·m | 165 g | ~$450 |
| XM540-W270 | 10.6 N·m | 3.53 N·m | 165 g | ~$500 |

Distal mass compounds: a wrist actuator sits ~0.43 m from the shoulder, so every 100 g
there adds ~0.42 N·m to the shoulder's continuous requirement. Sizing the wrists correctly
is therefore worth more than its own mass.

| option | per arm | actuators/arm | shoulder need | shoulder available |
|---|---|---|---|---|
| A — 12 N·m class everywhere | 1.60 kg | $3000 | 6.73 N·m | 3.53 N·m — short |
| B — small wrists, large shoulder/elbow | 1.35 kg | $2340 | 5.68 N·m | 3.53 N·m — short |
| C — B plus IP54 and heat-sinking | 1.57 kg | $2340 | 6.17 N·m | 2.83 N·m — short |

Option B saves **249 g per arm (498 g the pair) and $1320** over A purely by not
over-specifying the wrists.

## 5. The finding that matters: the shoulder does not close

**Every option above is under-torqued at the shoulder.** The requirement is 5.68 N·m
continuous and the best smart servo in this class delivers 3.53 N·m. This is not a margin
problem, it is a specification gap — the arm as drawn cannot hold its own payload at full
extension with actuators of this class.

Four ways to close it:

| approach | result | cost |
|---|---|---|
| **Gravity counterbalance spring** at the shoulder | cancels 50-80% of static load; actuator then sees **2.84-1.14 N·m** — comfortably inside an XM540 | ~$30, ~120 g |
| Harmonic drive + BLDC, shoulder only | CSF-8-50: 8 N·m continuous | ~$700, 240 g |
| Shorter links | 120 mm still needs 4.06 N·m — **does not close**, and costs reach | free |
| Lighter payload | 0.20 kg still needs 4.63 N·m — **does not close** | loses the task |

**The spring is the right answer**, and it is what arms in this class normally do. A static
gravity load is constant and predictable, so cancelling it mechanically rather than
electrically is nearly free in both mass and money, and it removes the continuous thermal
load that sizing is driven by. Note that shortening links and reducing payload *both fail*
to close the gap on their own — the gap is structural, not a question of degree.

## 6. Thermal and ingress protection

Sealing costs twice over, and that is the part easy to miss:

- **mass up ~30%** on sealed actuators (housing, gaskets, cable glands)
- **continuous torque down ~20%**, because a sealed unit dissipates heat worse

So IP54 turns a 3.53 N·m continuous actuator into 2.83 N·m *and* makes it heavier, moving
the shoulder requirement the wrong way at the same time. In budget terms, option C spends
450 g relative to option B and gets a weaker machine.

Recommendation: **do not seal the arms.** For an indoor household-object demonstrator
there is no ingress case to answer. If sealing is genuinely required later, the shoulder
must be re-specified with a harmonic drive, not a smart servo, and the counterbalance
spring becomes mandatory rather than optional.

## 7. Budget summary

| option | mechanism x1 | payload x2 remaining |
|---|---|---|
| A — 12 N·m everywhere | 3.95 kg | 1.05 kg |
| B — torque-matched | 3.45 kg | **1.55 kg** |
| C — B plus IP54 | 3.90 kg | 1.10 kg |

(mechanism includes both arms, a 0.45 kg mount plate and 0.30 kg of electronics/wiring)

Option B with a counterbalance spring leaves **~1.5 kg of payload against a 0.45 kg
object — a 3.3x margin**, which is the only configuration here with room for a heavier
object or a second one carried at once.

## 8. What this means for widening the shoulders

The widening question can now be asked properly. Moving the shoulders from ±120 mm to
±176 mm costs:

- a **wider and stiffer mount plate** — the span grows 47%, and plate mass rises faster
  than span because bending stiffness must keep up
- **a longer moment arm on the base** for the same arm mass, which matters for the tipping
  and threshold-climbing behaviour Kobuki is rated on, not just for total mass
- **no change in joint torque**, since the arm geometry itself is unchanged

So widening is a *base-loading and structural* question rather than an actuator one, and
it should be evaluated against the 1.55 kg of headroom option B creates — not against the
1.05 kg that the current over-specified design leaves. That is the argument for fixing the
wrist specification first and asking about the shoulders second.

## 9. Actions this analysis implies

1. **Wrist actuators j4-j6: 12 N·m -> 4 N·m class.** Saves ~500 g on the pair and $1320,
   and it was never justified — it came from a diagnosis I retracted.
2. **Add a shoulder counterbalance spring.** Without it the arm cannot hold its payload at
   full extension with any actuator in this class.
3. **Do not seal the arms** unless an ingress requirement appears; it costs mass and torque
   simultaneously.
4. **Put realistic masses in `arm.xacro`** before any dynamic claim is made from the
   simulation. The current values are 5-10x light and would flatter every result.

---

# Part 2 — benchmarked against real arms, and what we had not specified

Added after checking the analysis above against published arms in the same class. Two
things came out of it: one number that needs defending carefully, and a list of
specifications the project had simply never written down.

## 10. Payload fraction against comparable arms

| arm | payload | mass | reach | payload:mass |
|---|---|---|---|---|
| Interbotix WidowX 250 S | 0.25 kg | 1.50 kg | 0.650 m | 1:6.0 |
| Interbotix ViperX 300 S | 0.75 kg | 4.10 kg | 0.750 m | 1:5.5 |
| Kinova Gen3 lite | 0.50 kg | 5.40 kg | 0.760 m | 1:10.8 |
| uFactory xArm 5 Lite | 3.00 kg | 11.2 kg | 0.700 m | 1:3.7 |
| Franka Emika Panda | 3.00 kg | 18.0 kg | 0.855 m | 1:6.0 |
| **ours (option B)** | **0.45 kg** | **1.35 kg** | **0.430 m** | **1:3.0** |

**On raw payload fraction our estimate is optimistic by about 2x**, and that is the first
thing an examiner will notice. The defence is that arm mass is driven by REACH far more
than by payload — roughly reach^2.5 for a given payload fraction. Normalising every arm
above to our 0.430 m reach and 0.45 kg payload gives a band of **0.48 to 1.17 kg**, and our
1.35 kg sits just above it. So the estimate is defensible, but only with the reach
normalisation stated explicitly. Quoting 1:3 unqualified is indefensible.

**The constraint this exposes**, which matters more than the estimate itself:

| assumption | pair + plate + electronics | fits 5 kg Kobuki? |
|---|---|---|
| our estimate (1:3, reach-normalised) | 3.45 kg | yes |
| commercial 1:5 fraction | 5.25 kg | **no** |
| commercial 1:10 fraction | 9.75 kg | **no** |

A bimanual pair built to *typical commercial mass fractions* does not fit on a Kobuki at
all. Our design only fits because the reach is short (0.430 m against 0.65-0.86 m for
every arm above). That is a real and defensible design choice — short reach is what buys
the bimanual configuration on a small base — but it has to be stated as a choice rather
than discovered by an examiner.

## 11. Static tipping stability — was not specified anywhere

Kobuki's support polygon reaches about **140 mm forward** of the wheel axis.

| condition | CoM offset forward | limit | margin |
|---|---|---|---|
| parked, arms folded | 45.7 mm | 140 mm | +94.3 mm |
| **at the flip station (0.30 m)** | **120.9 mm** | 140 mm | **+19.1 mm** |
| full extension, loaded (0.43 m) | 158.5 mm | 140 mm | **−18.5 mm — TIPS** |
| full extension, unloaded | 116.4 mm | 140 mm | +23.6 mm |

**The robot tips forward if both arms reach full extension while loaded.** The task never
does that — the flip station is at 0.30 m — but the margin there is only 19 mm, and no
document stated it until now. The `BASE CHECK` in the runs reads 0.00 deg, which is
consistent, but a measurement is not a specification.

**This should become a hard software limit**: no commanded pose may put a loaded hand
beyond ~0.36 m of forward reach. At present nothing prevents it.

## 12. Power and endurance — was not specified

| item | figure |
|---|---|
| 12 actuators holding a loaded pose | ~4.8 A at 14.8 V = **71 W** |
| base + compute idle | ~8 W |
| endurance, 2200 mAh pack (33 Wh) | **~25 min** of continuous holding |
| endurance, 4400 mAh pack (65 Wh) | ~49 min |

Holding torque against gravity is what burns the power, so the **counterbalance spring is
also an endurance measure**, not only a torque one. That is a second independent argument
for it.

## 13. Everything else the project has not specified

Listed so the gaps are visible rather than discovered. None of these are computed above;
each is a genuine hole.

**Dynamics**
- **Inertial torque.** Every torque figure here is STATIC gravity only. The flip is slow
  (~30 s for 70 deg) so inertial terms are small, but that is an argument, not a number —
  it should be computed as tau = I*alpha and shown to be negligible.
- **Proper inertia tensors.** `arm.xacro` carries crude diagonal guesses. No dynamic claim
  should be made from the model until these are derived from geometry.
- **Centre-of-mass positions per link.** Currently assumed uniform.

**Actuation**
- **Speed-torque operating point.** Actuators are selected on torque alone; selection needs
  the point on the speed-torque curve, since torque available falls with speed.
- **Duty cycle.** "Continuous = stall/3" is used as a rule of thumb without stating an
  ambient temperature or a duty cycle to back it.
- **Safety factor convention.** No documented SF. It should be stated once and applied
  consistently.
- **Backlash and encoder resolution -> positioning accuracy.** This matters concretely: the
  jaw's capture window is +/-15 mm, so the accuracy budget must be shown to fit inside it.
- **Behaviour on power loss.** A non-backdrivable drive holds; a backdrivable one drops the
  object. Not specified, and it is a safety question.

**Structure**
- **Link deflection under load.** A 180 mm link with a ~5 N.m tip moment deflects, and that
  deflection eats the same +/-15 mm capture window. Never computed.
- **Mount plate stiffness**, which is the crux of the shoulder-widening question and is
  currently hand-waved as "mass grows faster than span".

**System**
- **Thermal duty cycle** rather than a flat 20% derate: how long can it hold before the
  actuators thermally limit?
- **Cable routing and bend radius at the wrist**, which constrains j4-j6 travel and is a
  common cause of real-world range limits.
- **Cost of the full system**, not only actuators: controllers, wiring, machining,
  fasteners, the spring, the base itself.

## 14. What to say if challenged on the weakest point

The weakest number in this document is the **1.35 kg per arm**. It is below every
commercial payload fraction and it rests on a reach-scaling argument. The honest framing:

> Arm mass at this scale is dominated by reach, not payload. Our 0.430 m reach is roughly
> 60% of the shortest comparable commercial arm, and mass scales at about reach^2.5, so a
> 1.0-1.2 kg arm is consistent with the published band once normalised. We have NOT built
> the arm, so this is an estimate with about +/-30% uncertainty, and the 1.55 kg of payload
> headroom in option B is what absorbs that uncertainty. If the arms come out at
> commercial mass fractions the design does not fit a Kobuki, and the base would have to
> change.

That last sentence is the one worth volunteering rather than conceding.

---

# Part 3 — the error budget, and what is still not specified

## 15. THE ERROR BUDGET — the most important thing this project never built

The jaw's capture window is **+/-15 mm**. Nothing had ever added up what consumes it.

| contributor | value | source |
|---|---|---|
| base parking, lateral | 9.0 mm | **measured** (aim residual, logged) |
| base heading residual 0.45 deg at 0.30 m | 2.4 mm | **measured** |
| wrist tracking lag at grasp (0.06 rad x 0.11 m) | 6.6 mm | **measured** |
| link deflection under ~5 N.m tip moment | ? | **not computed** |
| actuator backlash, 6 joints accumulated | ? | **not specified** |
| encoder resolution -> joint angle error | ? | **not specified** |
| object pose estimation error | ? | **not specified** |
| kinematic calibration error (true link lengths) | ? | **not specified** |

**Root-sum-square of the three measured terms alone: 11.4 mm of the 15 mm window — 76%.**
Five further contributors are entirely unquantified.

This is the single most useful result in this document, because it reframes the whole
debugging history. The grasp has not been failing because of one bug at a time; it has been
failing because **the error stack-up was never budgeted** and the jaw was sized without
knowing what it had to absorb. Every fix so far — the closure, the pad length, the ridges,
the wrap, the suction — has been adjusting the window while the contributors went
unmeasured.

Two consequences:

1. **The capture window is the specification that matters**, and it must be derived from the
   error budget, not chosen. If the unquantified terms add even 8 mm RSS, the total exceeds
   15 mm and the grasp is unreliable by construction regardless of jaw geometry.
2. **Reducing the largest contributor beats improving the jaw.** Base parking at 9 mm is the
   single biggest term. Tightening it, or re-aiming after parking with the wrist rather than
   the base, buys more than any further gripper change.

## 16. Domains still entirely unspecified

A coverage audit against a standard mobile-manipulator specification leaves seven domains
with nothing written down anywhere in this project:

| domain | why it matters here specifically |
|---|---|
| **Sensing specification** | LiDAR rate/FOV/resolution, camera intrinsics, IMU noise, FT sensor range and noise floor. The grasp depends on the wall-fit heading estimate, and its accuracy is never stated — only observed. |
| **Control architecture** | Update rate, latency, loop structure, gain rationale. This is the glaring one: every major failure this project has had was a control problem, and there is still no PID anywhere, only a single proportional gain turning position error into velocity. The 200 Hz controller against 1 kHz physics is unexamined. |
| **Electronics and comms bus** | Bus type and bandwidth for 12 actuators, wiring harness mass and routing, EMI. Bus latency feeds directly into the tracking lag above. |
| **Safety** | No e-stop, no specified force limits (a 30 N protective stop exists in code but in no specification), no pinch-point analysis. Two arms that close on a shared object is a pinch hazard by definition. |
| **Calibration** | The wall-fit routine is effectively a heading calibration but is not documented as one. No kinematic calibration at all, so true link lengths are assumed exact — which feeds the error budget above. |
| **Maintenance** | MTBF, wear parts (finger pads, cable flexures), serviceability. |
| **Verification matrix** | 39 offline checks exist but nothing maps requirement -> test, so coverage cannot be argued, only asserted. |

Note also that the automated audit over-reports coverage: several domains matched only on an
incidental word. Treat "covered" in that audit as "mentioned somewhere", not "specified".

## 17. Honest answer to "have we captured everything needed to set up a robot"

**No.** What exists is strong on kinematics, statics, mass and tipping — the geometric and
load-bearing side — and that is genuinely enough to defend the arm's *shape*: the 4 -> 6 DOF
argument, the reach, the handover being kinematically forced, the payload budget.

What is missing is almost everything on the **control, sensing and verification** side, plus
the error budget that ties them to the mechanical design. That asymmetry is not accidental —
it reflects where the project's effort went. It is also exactly where the failures came
from, which is worth saying out loud rather than letting it be inferred.

The three gaps to close first, in order:

1. **Finish the error budget.** Quantify the five unknown terms. Without it, no capture
   window can be justified and the grasp is tuned rather than designed.
2. **Specify the control architecture.** A proportional gain producing a 0.53 s lag is the
   root cause of the tracking errors that consume 6.6 mm of the budget.
3. **Write the verification matrix.** 39 tests with no traceability cannot be defended as
   coverage, and traceability is what turns them into evidence.
