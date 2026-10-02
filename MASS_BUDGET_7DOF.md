# Mass, torque and payload budget — SEVEN DOF per arm, on a Kobuki base

> **UPDATED 28 Sep — read Part 4 (section 18) first.** It recomputes the budget against the robot
> as it now runs, and the calculation is kept this time: `python3 mass_budget_7dof.py`.
> - **Payload:** the payload figures in sections 0 and 7 left out the sensor mast, the sensors
>   and the suction hardware. With them, 0.45 kg of payload is left, not 1.19 kg.
> - **Tipping:** the margins in sections 0 and 11 left out the Kobuki's own 2.35 kg, so they were
>   pessimistic.
> - **Driving:** navigate now drives, and braking is a new load case.

Supersedes `MASS_BUDGET.md`, which analysed the six-DOF arm. Everything that the seventh
axis does not touch is carried over unchanged and marked so; everything it does touch has
been recomputed. The two changes being costed are:

  * **j2b, a shoulder roll** — one extra actuator per arm, at the shoulder
  * **the forearm slimmed 28 mm -> 20 mm**, which was needed to clear the hand against its
    own forearm and is therefore part of the same decision

## 0. What the seventh axis costs, in one table

| | 6 DOF | 7 DOF | change |
|---|---|---|---|
| actuators | 12 | **14** | +2 |
| mechanism mass (option B) | 3.45 kg | **3.81 kg** | +364 g |
| payload remaining under the 5 kg ceiling | 1.55 kg | **1.19 kg** | -360 g — **0.45 kg** once the mast, sensors and suction are counted (§18b) |
| margin on a 0.45 kg object | 3.4x | **2.6x** | still adequate |
| actuator cost, the pair | $4680 | **$5680** | +$1000 |
| power | ~71 W | **~76 W** | endurance 25 -> 23 min |
| tipping margin at the flip station | +19.0 mm | **+11.4 mm** | superseded: **+48 mm** with the base's mass counted (§18c) |
| tipping at full extension, loaded | -18.5 mm | **-26.1 mm** | superseded: **+3 mm**, marginal rather than failing (§18c) |
| forearm bending stiffness | 100% | **36%** | see section 6a |

**The verdict: it fits, but it spends most of the remaining headroom.** The payload margin
falls from 3.4x to 2.6x and the tipping margin at the flip station from 19 mm to 11 mm.
Neither is a blocker; both mean there is no longer room for a second simultaneous object or
a heavier one without re-specifying the base.

Written before deciding whether to widen the shoulder mounting, because the widening
question cannot be answered without this. Figures for actuators are from the
smart-servo class normally used at this scale and should be confirmed against current
datasheets before anything is ordered; the *structure* of the argument does not depend
on the last significant figure.

---

## 1. The ceiling

The Kobuki base is rated at **5 kg payload** on a hard floor (less on carpet, and its
threshold-climbing ability degrades as payload rises). Everything above the deck lives
inside that number: both arms, all **fourteen** actuators, the mount plate, wiring,
controllers,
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
| **shoulder roll j2b** | 0.250 m | **2.04 N·m** | 12.0 N·m |
| shoulder j2 | 0.430 m | **5.68 N·m** | 12.0 N·m |

**Where the roll's 2.04 N·m comes from.** The roll axis runs along the upper arm, so gravity
loads it only through mass displaced *sideways* from that axis. The worst case is the upper
arm horizontal with the forearm perpendicular to it and also horizontal: the forearm's 0.25 kg
then acts at 0.090 m and the hand plus object, 0.74 kg, at 0.250 m, giving

```
tau = 9.81 x (0.25 x 0.090 + 0.74 x 0.250) = 2.04 N.m
```

That is between the elbow and the wrist in severity, which is the expected answer for a joint
sitting inboard of the elbow but carrying no bending load of its own.

**It does NOT add to the shoulder pitch requirement, and that is the whole reason it is
placed here.** The roll actuator sits on the j2 axis, so its lever arm about j2 is
essentially zero: 165 g at ~0 m adds ~0 N·m. Put the same joint at the elbow or the wrist and
it would have loaded every joint inboard of it — at the wrist, 165 g at 0.430 m would have
added 0.70 N·m to a shoulder that already does not close.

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
| A — 12 N·m class everywhere | 1.78 kg | $3500 | 6.73 N·m | 3.53 N·m — short |
| B — small wrists, large shoulder/elbow/roll | **1.53 kg** | $2840 | 5.68 N·m | 3.53 N·m — short |
| C — B plus IP54 and heat-sinking | 1.75 kg | $2840 | 6.17 N·m | 2.83 N·m — short |

Option B still saves **249 g per arm and $1320** over A by not over-specifying the wrists;
that conclusion is unaffected by the extra axis.

### Sizing the roll actuator

| class | continuous | margin on 2.04 N·m | mass | cost |
|---|---|---|---|---|
| XM430-W350 | 1.37 N·m | **0.67x — insufficient** | 82 g | $280 |
| XH540-W270 | 2.33 N·m | 1.14x — no thermal headroom | 165 g | $450 |
| **XM540-W270** | 3.53 N·m | **1.73x** | 165 g | $500 |

XM540 for the roll. XH540 is the same mass for $50 less but only 1.14x, and the roll holds a
static load for the whole duration of a flip — precisely the duty where a 14% margin
disappears into thermal derating. The mass is identical, so the choice costs nothing but money.

### The mass delta, itemised

```
+ roll actuator, XM540 class                   +165 g
+ yoke structure to carry it                    +40 g
- forearm slimmed 28 -> 20 mm (71% of section)  -23 g
                                     per arm   +182 g
                                        pair   +364 g
```

The forearm saving is small because the slimming is only in one axis of the cross-section.
It is listed because it belongs to the same decision: the 20 mm forearm is not an
optimisation, it is what made the hand clear its own forearm, and it arrived with the seventh
axis rather than separately.

## 5. The finding that matters: the shoulder does not close

**Every option above is under-torqued at the shoulder.** The requirement is 5.68 N·m
continuous and the best smart servo in this class delivers 3.53 N·m.

**The seventh axis does not change this, in either direction.** The roll sits on the j2 axis,
so it adds no pitch torque, and the shoulder requirement is still 5.68 N·m. The gap was
structural at six DOF and it is the same gap at seven. The counterbalance spring below
remains the answer and remains mandatory. This is not a margin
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

## 6a. What slimming the forearm costs — the only structural regression

The forearm went from 28 mm to 20 mm in the thin axis. That was not an optimisation: at 28 mm
the hand pressed into its own forearm by 2.0 mm through the whole descent, and the elbow
swivel cannot move a forearm out of the path of a hand mounted on its own end. So the last
two millimetres of clearance had to come from the link.

Bending stiffness goes as the cube of the dimension in the bending direction:

```
second moment of area   6.95e-8  ->  2.53e-8 m^4   = 36% of the original
tip deflection                                       2.74x larger
```

**Losing 64% of a stiffness sounds alarming and is not, at this scale.** Under the 7.26 N of
hand plus object at the end of a 180 mm link:

| forearm construction | deflection at 28 mm | at 20 mm |
|---|---|---|
| solid 6061 aluminium | 0.003 mm | **0.008 mm** |
| 2 mm-wall ABS print | 0.088 mm | **0.242 mm** |

In aluminium it is microns and irrelevant. In a printed part it becomes a quarter of a
millimetre, which is no longer nothing given the grasp has a **+/-3 mm capture window** and the
error budget in section 15 already consumes 11.4 mm of it. It does not break the budget, but
it stops being free.

**So the forearm must be metal, and that is now a requirement rather than a preference.** A
printed forearm was defensible at 28 mm and is marginal at 20 mm. This is the one place where
the seventh axis has made a structural demand rather than merely a mass one.

Torsional stiffness falls similarly. It matters less because the forearm carries little torque
about its own axis — that is what the wrist roll is for — but it is worth noting that the roll
actuator now drives a less torsionally stiff member, which is a control-bandwidth
consideration rather than a strength one.

## 7. Budget summary

| option | mechanism x1 | payload x2 remaining | 6-DOF figure |
|---|---|---|---|
| A — 12 N·m everywhere | 4.31 kg | 0.69 kg | 1.05 kg |
| B — torque-matched | 3.81 kg | **1.19 kg** | 1.55 kg |
| C — B plus IP54 | 4.25 kg | 0.75 kg | 1.10 kg |

(mechanism includes both arms, a 0.45 kg mount plate and 0.30 kg of electronics/wiring)

Option B with a counterbalance spring leaves **~1.2 kg of payload against a 0.45 kg object —
a 2.6x margin**. That is still the only viable configuration, but the conclusion has to be
restated honestly: at six DOF it had room for a heavier object or a second one carried at
once, and **at seven DOF it no longer does.** 1.19 kg against the 0.33 m tissue-box class of
object in the survey is adequate for one object at a time and nothing more.

Option A is now genuinely marginal at 0.69 kg remaining, which makes correcting the wrist
over-specification no longer merely economical but necessary.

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

### Added by the seventh axis

| action | why |
|---|---|
| **Specify the roll as XM540-W270 class** (3.53 N·m cont) | 2.04 N·m needed; XH540 gives only 1.14x and the roll holds statically for a whole flip. Same mass, +$50. |
| **The forearm must be machined metal, not printed** | at 20 mm a printed forearm deflects 0.242 mm, which is no longer negligible against a +/-3 mm pad capture. See 6a. |
| **Re-check the flip-station tipping margin on the real build** | +11.4 mm is a computed figure with 40% less margin than before; it is now thin enough that as-built mass distribution matters. |
| **Add j2b to the calibration procedure** | one more joint whose zero must be found; an uncalibrated roll shows up as a lateral grasp offset, which is the error this design can least afford. |
| **Budget the seventh encoder term** | +0.25 mm of capture window, quantified in section 15. |

## 10. Payload fraction against comparable arms

| arm | payload | mass | reach | payload:mass |
|---|---|---|---|---|
| Interbotix WidowX 250 S | 0.25 kg | 1.50 kg | 0.650 m | 1:6.0 |
| Interbotix ViperX 300 S | 0.75 kg | 4.10 kg | 0.750 m | 1:5.5 |
| Kinova Gen3 lite | 0.50 kg | 5.40 kg | 0.760 m | 1:10.8 |
| uFactory xArm 5 Lite | 3.00 kg | 11.2 kg | 0.700 m | 1:3.7 |
| Franka Emika Panda | 3.00 kg | 18.0 kg | 0.855 m | 1:6.0 |
| **ours (option B, 7 DOF)** | **0.45 kg** | **1.53 kg** | **0.430 m** | **1:3.4** |

**On raw payload fraction our estimate is optimistic by about 2x**, and that is the first
thing an examiner will notice. The defence is that arm mass is driven by REACH far more
than by payload — roughly reach^2.5 for a given payload fraction. Normalising every arm
above to our 0.430 m reach and 0.45 kg payload gives a band of **0.48 to 1.17 kg**, and our
1.35 kg sits just above it. So the estimate is defensible, but only with the reach
normalisation stated explicitly. Quoting 1:3 unqualified is indefensible.

**Seven DOF moves this from 1:3.0 to 1:3.4** — still inside the commercial band (1:3.7 to
1:10.8) and in fact still the *best* ratio in the table, which is exactly why the ratio
needs reach normalisation before it means anything. The honest reading is unchanged: our
arm looks good on this metric because it is short, not because it is efficient.

**The constraint this exposes**, which matters more than the estimate itself:

| assumption | pair + plate + electronics | fits 5 kg Kobuki? |
|---|---|---|
| our estimate (1:3.4, reach-normalised) | 3.81 kg | yes |
| commercial 1:5 fraction | 5.25 kg | **no** |
| commercial 1:10 fraction | 9.75 kg | **no** |

A bimanual pair built to *typical commercial mass fractions* does not fit on a Kobuki at
all. Our design only fits because the reach is short (0.430 m against 0.65-0.86 m for
every arm above). That is a real and defensible design choice — short reach is what buys
the bimanual configuration on a small base — but it has to be stated as a choice rather
than discovered by an examiner.

## 11. Static tipping stability — was not specified anywhere

> **Superseded by §18c.** The figures below use the centre of mass of the mechanism alone. The
> shift formula divides by the mechanism's 3.81 kg, and the 2.35 kg Kobuki underneath it is
> missing. They also disagree with each other: the table gives +19.1 mm at the flip station, the
> text +11.4 mm. The calculation was never kept, so neither can be checked. §18c recomputes the
> margins from the real poses, with the whole robot's mass. Kept below as history.

Kobuki's support polygon reaches about **140 mm forward** of the wheel axis.

| condition | CoM offset forward | limit | margin |
|---|---|---|---|
| parked, arms folded | 45.7 mm | 140 mm | +94.3 mm |
| **at the flip station (0.30 m)** | **120.9 mm** | 140 mm | **+19.1 mm** |
| full extension, loaded (0.43 m) | 166.1 mm | 140 mm | **−26.1 mm — TIPS** |

**Why the seventh axis makes this worse by 7.6 mm.** The 364 g it adds sits at the shoulders,
x = +0.080 m ahead of base centre, so the whole machine's centre of mass moves forward by
`0.364 x 0.080 / 3.81 = 7.6 mm`. That is a small shift in absolute terms and it lands on the
one margin that was already negative. The flip station goes from +19.0 mm to **+11.4 mm**,
which still holds but has lost 40% of its margin.

Note this is the cheapest place the mass could have gone. The same 364 g at the wrist
(x ~ 0.43 m) would have moved the centre of mass forward by 41 mm and taken the flip station
itself negative.
| full extension, unloaded | 116.4 mm | 140 mm | +23.6 mm |

**The robot tips forward if both arms reach full extension while loaded.** The task never
does that — the flip station is at 0.30 m — but the margin there is only 11.4 mm, and no
document stated it until now. The `BASE CHECK` in the runs reads 0.00 deg, which is
consistent, but a measurement is not a specification.

**This should become a hard software limit**: no commanded pose may put a loaded hand
beyond ~0.36 m of forward reach. At present nothing prevents it.

## 12. Power and endurance — was not specified

| item | figure |
|---|---|
| 14 actuators holding a loaded pose | ~5.1 A at 14.8 V = **76 W** |
| base + compute idle | ~8 W |
| endurance, 2200 mAh pack (33 Wh) | **~23 min** of continuous holding |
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
| forearm deflection, 20 mm section, metal | 0.008 mm | **computed** (section 6a) |
| forearm deflection if PRINTED instead | 0.242 mm | **computed** (section 6a) |
| upper-arm deflection under tip moment | ? | **not computed** |
| actuator backlash, **7** joints accumulated | ? | **not specified** |
| encoder resolution, **7** joints at 0.088 deg | 1.7 mm | **computed here** |
| elbow-swivel repeatability (j2b, new) | included above | one more joint in the chain |
| object pose estimation error | ? | **not specified** |
| kinematic calibration error (true link lengths) | ? | **not specified** |

**Root-sum-square of the three measured terms alone: 11.4 mm of the 15 mm window — 76%.**

**SEVEN DOF ADDS A TERM, and it is not free.** Every joint in the chain contributes its
encoder resolution to the hand's position error, and a seventh joint adds a seventh term.
A 12-bit smart servo resolves 360/4096 = 0.088 deg, which at the 0.430 m working radius is
0.66 mm per joint; seven of them in RSS is **1.7 mm**. Adding that to the three
measured terms gives **11.5 mm of the 15 mm window (77%)**. Six joints give 11.5 mm too; the
seventh term adds only 0.03 mm. That is negligible, but it points the wrong way on the tightest
specification in the machine. *(The three measured terms have since been replaced by gates
the code enforces; §18f has the budget as the sections now run.)*

Three further contributors remain entirely unquantified (backlash, object pose estimation,
kinematic calibration), and the note below about the +/-3 mm PAD capture still stands: this
table is against the +/-15 mm jaw window, while the flat pad's own face only spans +/-3 mm.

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

---

# Part 4 — 28 September: the budget against the robot as it now runs

## 18. What changed, and the numbers again — reproducible this time

Parts 1–3 were written for the reorient section's first 7-DOF runs. Since then:
- **The task has real objects.** The bottle is 0.45 kg, the can 0.35 kg, and the box
  **0.50 kg** — heavier than the 0.45 kg design object.
- **The grasp is suction-assisted.** There are two 30 mm cups on the left palm at −60 kPa, which
  hold 84.8 N against at most 4.9 N of weight. The fingers are rated 6 N (left) and 1.5 N
  (right). The robot now carries the suction hardware.
- **The arms have a new pose.** The look pose moves the hands to (0.14, ±0.24, 0.32), out of both
  cameras' view.
- **The robot drives.** Navigate crosses a 5 m room: 0.15 m/s in transit, 0.05 m/s near
  objects, speed ramped at 0.25 m/s². Arms are always parked while driving, and it **never drives
  holding an object**: every stand-up is done standing still.

Every figure below comes from `mass_budget_7dof.py`, which sits next to this file. It places a
stated part list at the joint positions of the ACTUAL poses the code commands: parked, the look
pose, and every waypoint of a stand-up from the shared planner itself. It imports the robot's
own kinematics, so if the geometry changes, the numbers follow. Its output is at the end of this
section.

### 18a. The mass model

One arm (option B, 7 DOF) is 1.53 kg, split as in section 4:

| part | mass | where on the arm |
|---|---|---|
| j1 yaw actuator | 165 g | at the riser foot |
| riser | 50 g | at the riser foot |
| j2 pitch actuator | 165 g | at the shoulder |
| j2b roll actuator + yoke | 205 g | at the shoulder |
| upper arm | 100 g | mid-link |
| j3 elbow actuator | 165 g | at the elbow |
| cabling | 64 g | at the elbow |
| forearm (metal) | 80 g | mid-link |
| three XM430 wrist actuators | 246 g | at the wrist |
| hand, with the cups | 290 g | at the grasp point |

The Kobuki is 2.35 kg with its battery, counted in the whole-robot centre of mass but not in
the payload.

### 18b. PAYLOAD: the mast was never in the budget

Section 7's mechanism x1 counted the arms, the mount plate and the electronics. Four other things
sit on the same deck, under the same 5 kg rating, and were never counted:

| item | mass |
|---|---|
| sensor mast: two rods, crossbar, camera boom | 0.30 kg |
| 2D LiDAR (RPLIDAR A1 class) | 0.17 kg |
| two cameras (mast and workspace) | 0.12 kg |
| suction: pump, two valves, tubing | 0.15 kg |
| **not counted before** | **0.74 kg** |

| | on the deck | left of 5.0 kg |
|---|---|---|
| section 7's x1 | 3.81 kg | 1.19 kg |
| **with the mast, sensors and suction** | **4.55 kg** | **0.45 kg** |
| … holding the can (0.35 kg) | 4.90 kg | +0.10 kg |
| … holding the bottle (0.45 kg) | 5.00 kg | 0.00 kg |
| … **holding the box (0.50 kg)** | **5.05 kg** | **−0.05 kg** |

**This is the largest correction in the update.** The headroom section 7 reported was never
there. The robot as specified is 1 % over the rating while it holds the box, and exactly at the
rating with the bottle.

Two things keep this from being a blocker today:
1. Kobuki's 5 kg is a DRIVING rating (hard floor, thresholds), and in navigate the robot never
   drives holding an object. It stands still for every stand-up. The one case of carrying with
   the base moving is pick-place, which turns in place holding its object. With the 0.50 kg box
   that is 5.05 kg, 1 % over the rating, during the gentlest thing a base does: a rotation at
   0.45 rad/s. It is still out of specification, and it should be stated rather than found.
2. The mast figure is a realistic build, not the simulation's 0.86 kg.

But the margin is gone. **Any heavier object, a second object, or a heavier LiDAR needs a
different base, or a lighter arm.** Section 8's shoulder-widening question now has no mass to
spend.

### 18c. TIPPING, recomputed with the whole robot

The support polygon is the drive wheels on the axle (x = 0) and casters at ±0.150 m. The limit
is kept at ±0.140 m, as section 11 used. Whole robot: 6.90 kg.

| pose | CoM ahead of the axle | CoM height | static margin |
|---|---|---|---|
| parked (driving) | +34.9 mm | 229 mm | **+105 mm** |
| look pose | +31.5 mm | 216 mm | **+109 mm** |
| stand-up, worst waypoint (lift, box held) | +91.8 mm | 173 mm | **+48 mm** |
| full extension, box held (hands at 0.51 m) | +136.9 mm | 186 mm | **+3 mm — marginal** |
| full extension, empty | +109.9 mm | 182 mm | +30 mm |

**Section 11's conclusion changes in degree, not in kind.** Counting the base, which is low and
centred, the task's worst pose keeps 48 mm, not 11. Full extension with the box goes from
"tips by 26 mm" to "holds by 3 mm": still no margin at all.

The software limit section 11 asked for still has not been written. Nothing stops a pose
putting a loaded hand past about 0.45 m of forward reach. The stand-up never does it: the planner
keeps its path near 0.30 m. But that is a property of the path, not a check.

### 18d. DRIVING — a load case that did not exist before

A decelerating base pitches forward about its front caster. The deceleration that lifts the
drive wheels is `g × (0.140 − x_CoM) / z_CoM`:

| pose | tips when braking at | when accelerating at | controlled ramp | margin |
|---|---|---|---|---|
| parked (the only pose it drives in) | **4.5 m/s²** | 7.5 m/s² | 0.25 m/s² | **18x** |
| look pose (never driven in) | 4.9 m/s² | 7.8 m/s² | — | — |

**Every stop the navigate node plans is gentle.** The speed falls with the distance left, down
to 0.02 m/s at the goal.

**Two stops are not gentle**: the drive guard and the lost-wall-fix stop. Both command zero
velocity at once. The DiffDrive plugin has a limit on angular acceleration only, so the wheels
stop dead, and the chassis decelerates as fast as tyre friction allows — μ = 1.0 in the model,
up to about 8 m/s². That is past the 4.5 m/s² that pitches the parked robot onto its front
caster. It would rock rather than fall, because lifting the drive wheels removes the braking
force. But it is exactly the jolt that shakes a standing object on a real robot, and the IMU is
not watched while driving.

**Recommended, and NOT yet done** (it changes how the simulated base responds, so it needs a
Gazebo run to confirm):
1. `<max_linear_acceleration>1.0</max_linear_acceleration>` on the DiffDrive plugin, giving a
   4.5x margin.
2. Ramped software stops. A guard stop from 0.15 m/s then needs 11 mm more room, inside the
   guard's 30 mm.

Turning in place puts negligible load sideways: the centre of mass is within 35 mm of the axle,
so 0.45 rad/s gives 0.007 m/s².

### 18e. TORQUE, with the task's objects

The worst case, as in section 3: one arm holding the whole object at full extension. The stand-up
shares it between two hands, so this is conservative.

| object | shoulder j2 | elbow j3 | roll j2b | wrist |
|---|---|---|---|---|
| can 0.35 kg | 4.27 N·m | 2.07 | 1.79 | 0.44 |
| bottle 0.45 kg | 4.69 N·m | 2.32 | 2.04 | 0.51 |
| **box 0.50 kg** | **4.91 N·m** | 2.44 | 2.16 | 0.54 |
| continuous available | XM540 3.53 | XM540 3.53 | XM540 3.53 | XM430 1.37 |

- **The roll figure for the bottle, 2.04 N·m, reproduces section 3 exactly.**
- **The shoulder does not.** Section 3 has 5.68 N·m for 0.45 kg, and it can't be recovered from
  section 3's stated masses. The part list above gives 4.69 N·m.

Either way, **section 5's conclusion stands**: the shoulder needs 4.3–4.9 N·m, and an XM540
sustains 3.53. The counterbalance spring remains mandatory. With it at 50 %, the box needs
2.46 N·m, inside the XM540. Elbow, roll and wrist all close, the roll at 1.6x for the box.

### 18f. THE ERROR BUDGET, as the sections now run

Section 15's three "measured" terms came from early runs: 9 mm of parking, 2.4 mm of heading,
6.6 mm of tracking lag. The code now enforces bounds on each of them, and the camera-guided
sections take one out of the chain entirely: they measure the object in the robot's own frame,
so an error in where the base is does not move the grasp.

| contributor | bound | kind |
|---|---|---|
| arm still moving when the fingers close | ≤ 2 mm (settle gate 0.004 rad) | **gate** (`settle_arms`) |
| encoder resolution, 7 joints RSS | 1.7 mm | computed (§15) |
| forearm deflection, metal | 0.008 mm | computed (§6a) |
| object position, workspace camera (perceive, navigate) | ≤ 0.7 mm | **offline** (tests: rendered images and silhouettes) |
| base pose vs the world (reorient, pick-place only) | ≤ 3 mm, 0.3° | **gate** (`LOCALISATION CHECK`) |
| base heading at a config-given object 0.30 m out | 1.2 mm (face tolerance 0.23°) | gate |
| base parking, navigate | ≤ 2.4 mm lateral, 1.2 mm reach | offline (harness, 3 rooms) — sets the stand-up geometry, not the grasp |
| backlash, kinematic calibration | not specified | still open |

| section | RSS of the bounded terms | against the pad (±3 mm) | against the jaw (±15 mm) |
|---|---|---|---|
| **perceive, navigate** (object measured by the camera) | **2.7 mm** | 90 % | 18 % |
| reorient, pick-place (object position from config) | 4.2 mm | **140 %** | 28 % |

**The reading.**
- The jaw window is now comfortable everywhere; section 15's 77 % is gone, and gone because the
  largest terms are now bounded by checks.
- The pad window is not comfortable. It is the tight specification, as section 15 warned.
- The config-driven sections can exceed it at their gate bounds. Their real runs log CENTRING
  well inside it, but the gates would allow worse.
- **The camera-guided sections fit it, which is the strongest argument for combining them**:
  measuring the object where the hand will meet it removes the base's error from the grasp.
- These are gate bounds, not measurements. The Gazebo `CENTRING` lines are the measurement.

### 18g. Actions, updated

1. **Re-specify the payload.** Count the mast, sensors and suction in every future budget. With
   them there are 0.45 kg left, and the 0.50 kg box is 1 % over the rating while held. Either
   lighten the mast (a lighter LiDAR saves about 0.1 kg), or accept that the robot does not
   drive while holding, which is how it already works.
2. **Limit the base's deceleration** (§18d): `max_linear_acceleration` on DiffDrive, plus ramped
   stops. The cheapest robustness fix in this update; it needs one Gazebo run to confirm.
3. **The counterbalance spring stays mandatory** (§18e). The box raises the shoulder need to
   4.9 N·m without it.
4. **Write the reach limit** (§11, §18c): refuse any loaded pose with the hands past 0.45 m
   forward. Full extension with the box has 3 mm of tipping margin.
5. **Keep the forearm metal** (§6a) and **calibrate j2b** (Part 2): unchanged.

### Output of `python3 mass_budget_7dof.py`

```
==============================================================================
MASS INVENTORY (option B, 7 DOF)
==============================================================================
  one arm 1.530 kg, the pair 3.060 kg
  mount plate                                   0.45 kg
  electronics and wiring                        0.30 kg
  sensor mast: 2 rods, crossbar, camera boom    0.30 kg   <- NOT in section 7
  2D LiDAR (RPLIDAR A1 class)                   0.17 kg   <- NOT in section 7
  mast camera + workspace camera                0.12 kg   <- NOT in section 7
  suction: pump, 2 valves, tubing               0.15 kg   <- NOT in section 7
  section 7 mechanism x1        3.81 kg -> payload left 1.19 kg
  with the mast, sensors, suction 4.55 kg -> payload left 0.45 kg
    holding the bottle (0.45 kg): on the deck 5.00 kg of 5.0
    holding the can    (0.35 kg): on the deck 4.90 kg of 5.0
    holding the box    (0.50 kg): on the deck 5.05 kg of 5.0

==============================================================================
CENTRE OF MASS AND TIPPING, the whole robot (Kobuki included)
==============================================================================
  total mass 6.90 kg; support polygon x -0.140 .. +0.140 m
  parked, arms folded (driving)                        CoM x  +34.9 mm z   229 mm | static margin +105.1 mm | tips braking at  4.51 m/s^2, accelerating at  7.50
  look pose (arms out of the cameras)                  CoM x  +31.5 mm z   216 mm | static margin +108.5 mm | tips braking at  4.92 m/s^2, accelerating at  7.77
  stand-up, worst waypoint (lift leg, box held)        CoM x  +91.8 mm z   173 mm | static margin  +48.2 mm | tips braking at  2.73 m/s^2, accelerating at 13.16
  full extension, box held (hands at x 0.51)           CoM x +136.9 mm z   186 mm | static margin   +3.1 mm | tips braking at  0.16 m/s^2, accelerating at 14.63
  full extension, empty                                CoM x +109.9 mm z   182 mm | static margin  +30.1 mm | tips braking at  1.63 m/s^2, accelerating at 13.49

==============================================================================
JOINT TORQUE, one arm holding the WHOLE object at full extension (worst case)
==============================================================================
  bottle 0.45 kg: shoulder 4.69  elbow 2.32  roll 2.04  wrist 0.51 N.m  (XM540 continuous 3.53, XM430 1.37)
  can    0.35 kg: shoulder 4.27  elbow 2.07  roll 1.79  wrist 0.44 N.m  (XM540 continuous 3.53, XM430 1.37)
  box    0.50 kg: shoulder 4.91  elbow 2.44  roll 2.16  wrist 0.54 N.m  (XM540 continuous 3.53, XM430 1.37)
```
