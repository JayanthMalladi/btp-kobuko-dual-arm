# BTP: Bimanual manipulator on a Kobuki base — reference base

Start here after a context purge. These files are the source of truth; update them after every work session.

| File | What it holds |
| --- | --- |
| [scope.md](scope.md) | Project goal, constraints, and answers to the scoping questions |
| [decisions.md](decisions.md) | Decision log: every design decision, its backing, and status |
| [experiments.md](experiments.md) | Experiment log: plan, setup, results, conclusion per experiment |
| [literature.md](literature.md) | Literature review tracker: papers, status, extracted numbers |
| [worklog.md](worklog.md) | Dated log of what was done each session and what comes next |
| [answers.md](answers.md) | **Answers to the guide's questions with evidence (read this first)** |
| [sim/](sim/) | Simulation code (Python + MuJoCo) and results/figures in sim/results/ |

Professor slide deck: https://claude.ai/artifact/6E93n4ScWpht73rFiHSLt9 (source script: deck/build_slides.py)
Literature review deck (26 slides): https://claude.ai/artifact/CeuEheZvHCXVjctqafQRuo (source: deck/lit_build.py)
Design experiments deck (30 slides): https://claude.ai/artifact/DtgRjoH8bc8CAXVguioJD3 (source: deck/exp_build.py; shared helpers and the 35-entry reference list in deck/decklib.py)
Teammate onboarding doc (scope, the guide's 6 questions, lit review and experiments at a glance): https://claude.ai/code/artifact/d59387d5-4d62-4abe-a494-623f968c4219
GitHub repo JayanthMalladi/btp-kobuko-dual-arm (the earlier 7-DOF ROS 2/Gazebo project) reviewed in [repo_review.md](repo_review.md).
Design comparison, ours vs the teammate's 7-DOF (Claude Doc): https://claude.ai/code/artifact/c9cfce61-5446-4168-8167-4a9131c5c29b
**Direction (D15, 2026-10-05): follow the teammate's 7-DOF repo.** Visual study guide to it: https://claude.ai/artifact/AqczkWR2Avu9RiwEkpVURW (source: guide/standup_guide.html)

**Handoff doc (2026-10-05):** [handoff/BTP_Handoff_2026-10-05.pdf](handoff/BTP_Handoff_2026-10-05.pdf): problem, solution, status, blockers, evidence, next actions.

**Verification plan (2026-10-05):** [verification_plan.md](verification_plan.md), 8 steps to reproduce and measure every claim in the report.

**B.Tech project report (rev 2, 2026-10-06):** [report/BTP_Project_Report.docx](report/BTP_Project_Report.docx) (preview [PDF](report/BTP_Project_Report_preview.pdf)), IITP template, joint team report under Dr. Atul Thakur. Teammate Dev Vrath Tewatia (2301ME16); no placeholders left. Old solo version in report/v1/.

Full research plan (Claude Doc): https://claude.ai/code/artifact/fea774cd-4248-4231-8439-9e502f7de964

## Current state (update this block every session)

- **Status (2026-09-30):** design loop 1 done in simulation, and every open item checked (E8). Every guide question has an evidence-backed answer in answers.md.
- **Design:** 4 motors per arm (yaw, shoulder pitch, elbow pitch, wrist roll) + rubber pads, L1 0.12 m, L2 0.14 m, 0.40 kg per arm, lifts 0.5 kg boxes from the floor.
- **New from E8:** the servos need their own 12 V supply (estimated 4-6 A vs the Kobuki's 5 A port); friction 0.5 is the low end of published values; real equipment 0.75 kg; SLAM alone is too coarse, so a camera-guided final approach is required.
- **Hardware:** none. All results are calculation, simulation, or published data.
- **Next step:** guide's approval of the wrist roll instead of a gripper; then SLAM rebuild and camera-guided approach in simulation.

## Phases

0. SLAM + base baseline (fresh build, deferred until the arm design settles)
1. Literature review
2. Payload budget from the base's rated payload and tip-over
3. Link lengths and reach  ┐
4. Motors and their mass    ├ one design loop, iterated
5. Actuator placement       ┘
6. Is 4 DOF (incl. gripper) enough?
7. Integration and pick trials (simulation for now)
