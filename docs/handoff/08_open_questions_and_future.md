# 08. Open questions, pending decisions and future work (as of 2026-11-30)

Primary sources: `memory: btp-exp-i-2026-11-29.md` (hardware status and decisions asked 2026-11-29/30),
`project-files: btp/experiment_log/EXPERIMENT_LOG.md` (last rows), the open-questions study guide artifact
https://claude.ai/artifact/NzGtBfv8PsHnmLHHNkUBg8 (8 questions; not re-read for this handoff).

## 1. Decisions Jayanth was asked for (2026-11-29 14:45 UTC, still open)

| # | Question | Options given | Source |
| --- | --- | --- | --- |
| 1 | Gear direction (eccentric bearing fails all 5 joints, SF 0.03-0.25) | (a) redesign the cycloidal gear, (b) planetary + one cycloidal, (c) ask the guide | `memory: btp-exp-i-2026-11-29.md` |
| 2 | Steel dowel pins + inserts? (no-spend rule: does the lab have them?) | yes / no | same; first asked 2026-11-25 |
| 3 | j1 ratio: 15:1 or 14:1? Also confirm which j1 part is fixed (pins vs disc). 14:1 = ~7% less torque margin. | | `memory: btp-results-2026-11-27b.md` |
| 4 | Base: Kobuki is ~8.8 kg over rating; wider deck vs a different base | guide to decide | EXP-F |
| 5 | Print a gear stage vs keep simulating | | `memory: btp-exp-i-2026-11-29.md` |
| 6 | Real motor labels / datasheets (NEMA23 and NEMA17 specs are assumed) | | 2026-11-30 08:45 UTC note |

## 2. What Jayanth needs from the guide (Dr. Thakur)

- Accept the **negative 6-DOF finding** (not viable on this base for cap/drawer; arm vs base/mast, sharing adds nothing)
  as a research result, or define what would change the question (base, mounting, tasks).
- Base decision: keep Kobuki with a reach limit (Option B chosen) and/or a wider deck; or a base with >= 30 kg payload.
- Gear direction (above), and whether printing a test stage is wanted now.
- Whether the **hand swap** (6 N hand turns the cap) is an accepted design change; whether stronger grip is allowed.
- Whether the shortened **13 cm drawer pull** is acceptable as the task.
- Older unresolved items: D5 wrist-roll approval (Sep, now moot); AI-generated figure policy (Oct,
  `project-files: btp/worklog.md` 2026-10-06); confirm the midterm slide-2 contribution split (Oct).

## 3. Proposed next experiments (offered, not launched)

| Proposal | Why | Source |
| --- | --- | --- |
| **I-2b hooked handles**: handle bars with a 20-25 mm gap behind them so fingers hook the bar | Drawer failed by 3.3 mm on pad slip at ~10 N (113.7/117) | EXP-I spec, coordinator log |
| **Cap break-away model (I-1c)**: resist-only plugin with energy check (tau*v <= 0) giving a real 0.2 N m break-away | Gazebo cap is damping only; Coulomb friction welds in DART | `memory: btp-exp-i-2026-11-29.md` |
| Coordination modes for W2 (lf, joint) | EXP-H only built W1 versions | coordinator log |
| Coupled / coordinated planner as default | Separate arm timelines knocked the bottle over (EXP-G) | `memory: btp-exp-g-2026-11-28.md` |
| Bigger j4 (and all joints) eccentric bearing; fix output-pin holes and printed pins; regenerate base-layout files | EXP-D2 strength failures | `memory: btp-exp-i-2026-11-29.md` |
| Resolve 14:1 vs 15:1 and the pin-gap ~r_p question (offset applied twice?) | EXP-D2 RC flags | `memory: btp-results-2026-11-27b.md` |
| Check j2 motor torque-speed at 15 rad/s | Unchecked | 2026-11-30 note |
| Physics videos for EXP-E/E2/F claims (tip-over with and without the 225 mm limit) | Video rule; EXP-S steps 4 never run | EXP-S spec |
| EXP-A loose ends: arm-arm 32.1 vs 38.7 mm; harness count 31 vs 64 | Deferred "later" by Jayanth | EXP-C spec |
| Bench j1 gear stage print test | "if asked" | `memory: btp-exp-i-2026-11-29.md` |
| Merge experiment branches / commit log / plan doc update | Re-asked after the PC move; no answer recorded | `memory: btp-local-move-2026-11-25.md` |

## 4. Hardware plans

- **Physical Kobuki tip test (in progress, Jayanth):** 2 kg on a wooden stick; predicted tip at 25 cm forward/back/side,
  18 cm diagonal (safe 20/14 cm); measurements to be compared with the calc. See
  [04c_nov_experiments_V_S_to_I.md](04c_nov_experiments_V_S_to_I.md).
- Jayanth plans a physical test **with light arms and a 2 kg payload** (2026-11-30 09:10 UTC note).
- Lab constraint: no spending. Lab has Accu NEMA23-56-3-1.8, a 3D printer, PLA and ABS. Bearings printed for the
  prototype, ordered for a real build. Both gear pin variants to be tested physically (steel dowel; printed pins
  supported both ends) (N11).
- Earlier hardware checks never done: pad friction tilt test, servo current (Sep); shoulder counterbalance spring
  sizing, separate actuator battery (~76 W, ~5.1 A at 14.8 V, >= 23 min) (`project-files: btp/verification_plan.md`
  step 7); caster fix in the repo (`base.xacro` line 131, `mass_budget_7dof.py` line 65).
- Local workspace open items (2026-11-24): bench spring characterisation (j2), confirm mass at build (<= 4.9 kg), j2
  thermal soak, commit untracked files, MuJoCo ladder tiers, CyberGear lead time (GIM6010-8 fallback)
  (`project-files: btp/onboarding/local_workspace_review_2026-11-24.md`). These belong to the 7-DOF Dynamixel/CyberGear
  line of work and may be superseded by the NEMA plan (inferred).

## 5. Documentation and housekeeping gaps

- The GitHub repo has only the 2026-10-02 snapshot; November code lives only on the PC with no remote. Pushing the
  `hermes-box\work` branches somewhere (with Jayanth's approval) would remove a single point of failure (inferred
  recommendation).
- `project-files: btp/README.md` "Current state" block was last updated for Oct; the Nov state is in
  `experiment_log/EXPERIMENT_LOG.md` and these handoff docs.
- Repo README is stale (6-DOF, missing folders).
