# Unified BTP workspace (Codex coordinator + Hermes worker)

From 2026-12-01 the project runs with **Codex as the coordinating agent** and **Hermes as the worker agent**.
This folder holds what is needed to set that up on Jayanth's Windows PC.

## Layout after setup

```
D:\btp-workspace\              <- open Codex here
  AGENTS.md                    <- Codex coordinator rules (copy of repo\workspace\AGENTS.coordinator.md)
  REVISIONS.md                 <- guide's latest changes; overrides older plans
  specs\                       <- new specs Codex writes
  logs\COORDINATOR_LOG.md      <- Codex's running log
  repo\                        <- this GitHub repo: docs\handoff\ (start here), docs\project-files\ (old notes, EXP specs), Oct 7-DOF code
  hermes\   -> D:\hermes\btp-aws-workspace     (junction) Hermes's live workspace; hermes-box\work\ = git repo with all Nov EXP branches, results, videos, EXPERIMENT_LOG.md (master)
  legacy\   -> D:\prime-agent-harness\btp      (junction) older local workspace: teammate's bimanual_ws, Oct report and decks
```

Nothing is moved. `hermes\` and `legacy\` are junctions (folder links), so Hermes's own paths, worktrees and the
`btp` profile keep working. Hermes still runs inside `hermes\hermes-box\work` and keeps its own `SOUL.md`/`AGENTS.md`
there, so it never picks up the coordinator rules by mistake.

## Who does what

| | Codex (coordinator) | Hermes (worker) |
|---|---|---|
| Plans, writes specs | yes | no |
| Writes code, runs Gazebo/MuJoCo, tests | no | yes |
| Checks evidence and videos frame by frame | yes | produces them |
| Keeps logs, updates handoff docs, reports to Jayanth | yes | writes result summaries + log rows |
| Rules | `AGENTS.coordinator.md` | `HERMES_WORKER.md` (+ its `SOUL.md`) |

## Setup steps

1. Merge the GitHub PR that added this folder (or the script checks out its branch for you).
2. Open PowerShell and run:
   ```
   cd D:\
   git clone https://github.com/JayanthMalladi/btp-kobuko-dual-arm.git btp-setup-tmp
   powershell -ExecutionPolicy Bypass -File btp-setup-tmp\workspace\setup_workspace.ps1
   ```
   (After it finishes you can delete `D:\btp-setup-tmp`; the workspace has its own clone in `D:\btp-workspace\repo`.)
3. Fill in `D:\btp-workspace\REVISIONS.md` with what the guide changed, or tell Codex in the first session.
4. Open Codex in `D:\btp-workspace` (CLI: `cd D:\btp-workspace` then `codex`; or open the folder in the Codex app).
   If Codex's sandbox refuses to write through the `hermes\` link, allow that folder as writable in Codex's settings.
5. First prompt to Codex:
   > Read AGENTS.md, REVISIONS.md and repo\docs\handoff\README.md. Then read hermes\hermes-box\work\EXPERIMENT_LOG.md.
   > Summarise the project state, the open items, and what you propose next. Do not start any work yet.

## Known gaps

- The handoff docs (`repo/docs/handoff/`) were written without direct access to `D:\hermes\btp-aws-workspace`, so
  Codex should check them against the live Hermes log and results in its first session.
- The exact command to run Hermes with the `btp` profile on Windows was not verified; Codex should confirm it with
  `hermes --help` and record it in `logs\COORDINATOR_LOG.md`.
- No source covers 2026-10-10 to 2026-11-23 in detail.
