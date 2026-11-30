# AGENTS.md (any coding agent)

This repository is the hub of a final-year B.Tech robotics project (Kobuki base + two arms, IIT Patna).
Before doing anything, read in this order:

1. `docs/handoff/README.md`: what the project is, what was done, what to trust, reading order.
2. `docs/handoff/05_trust_and_caveats.md`: which numbers are real. Never repeat a number without checking it here.
3. `workspace/README.md`: how the unified workspace on the PC is laid out and who does what.

Roles (from 2026-12-01):
- **Codex = coordinator.** Writes specs, dispatches work to Hermes, reviews evidence, keeps logs. Full rules:
  `workspace/AGENTS.coordinator.md` (installed as `AGENTS.md` at the workspace root by `workspace/setup_workspace.ps1`).
- **Hermes = worker.** Writes code, runs simulations and tests, produces evidence. Rules: `workspace/HERMES_WORKER.md`.

Shared notes from the old cloud project folder are copied under `docs/project-files/` (experiment log, EXP specs,
decisions, literature, early MuJoCo sim). The ROS 2 / Gazebo code in this repo (`src/` and colcon workspaces) is the
October 2026 7-DOF baseline; November experiment code lives in the Hermes workspace on the PC (see `workspace/README.md`).

Standing rules that apply to every agent:
- Every number needs a source (file, log, or command output). Mark guesses as guesses.
- Every simulation result needs a real-physics video that was reviewed frame by frame before it is reported.
- A well-evidenced negative result is a valid finding. Do not force a fix unless Jayanth asks.
- Decisions that change scope, delete things, or spend money need Jayanth's typed approval.
- Explain robotics terms plainly; Jayanth is new to robotics. Glossary: `docs/handoff/09_glossary.md`.
