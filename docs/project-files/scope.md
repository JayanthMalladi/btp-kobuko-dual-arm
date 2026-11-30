# Scope and constraints

Last updated: 2026-09-30

## Goal
A bimanual (two-arm) manipulator on a Kobuki base that picks an object. Every decision must be backed by a calculation, a paper, or an experiment (guide's requirement).

## Answers from Jayanth (2026-09-30)

| Question | Answer | What it means for the plan |
| --- | --- | --- |
| Deadline | None yet; keep iterating | No fixed timeline; work phase by phase |
| Existing simulation | Don't use it; start fresh | New simulation, built for design experiments |
| Old SLAM code | Start fresh | Phase 0 is a rebuild, not a recovery |
| Where objects are | Floor only (for now) | Arms reach down past the base edge; no mast needed; forward tip-over is the key risk |
| One object or each arm alone | Both arms lift one object together (collaborative) | Closed kinematic chain; both arms must move in agreement; squeeze force matters |
| Does 4 DOF include the gripper | Yes (assume) | Each arm has 3 positioning joints + 1 gripper joint |
| Hardware / budget | No hardware yet: literature review + design experiment loops only | All experiments are simulation or calculation; hardware experiments in the plan are deferred |
| Team | Jayanth alone | Phases run one after another |

## Working rules
- Keep these markdown logs updated regularly so work survives context purges.
- Explain robotics terms plainly (Jayanth is new to robotics).
- Paper references are unverified until marked verified in literature.md.

## Defaults picked (change if needed)
- Simulator for design experiments: Python + MuJoCo (free, fast, good contact physics for a two-arm squeeze-lift, easy to script parameter sweeps). ROS 2 / Gazebo only later for SLAM and navigation.
- Thresholds (placeholders to confirm with guide): plan to 80% of rated payload, safety factor 2 on torque, 90% task feasibility.
