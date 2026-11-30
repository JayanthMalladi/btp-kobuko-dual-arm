# Brief for Hermes on Jayanth's PC: finish the EXP-B desk (W2) placement sweep locally

Context: EXP-B runs on the AWS Hermes box (ubuntu@52.66.253.190, key C:\Users\Jayanth\.ssh\hermes-ec2.pem; in WSL copy it
to ~/.ssh with chmod 600). Stage 3 = placement sweeps. The W2 desk sweep is CPU-bound on a 2-vCPU box. Each slice =
324 placements x 5 j2b angles = 1,620 rows. At ~10:20 IST: 6-DOF P0 63%, P1 56%, P2 22%, 7-DOF reference not started.
The sweep driver RESUMES from rows already in its CSVs. Goal: compute the remaining rows on this PC (24 cores) and put
them back so the AWS run continues with complete data. Do NOT change any code, parameters, grid, planners or checks.

## Steps
1. On AWS, find the W2 sweep: the stage-3 worktree for W2 under ~/work (e.g. ~/work/wt-*), its sweep driver script,
   and its output CSV(s) under ~/work/results/exp-b/csv/ (or the worktree's csv dir). Note the exact command the
   worker used (from `ps aux` and the Hermes session/agent.log).
2. Pause the AWS sweep processes with `kill -STOP <pids>` (do NOT kill the runner, the lead, or the worker session).
3. Copy the W2 worktree (code at its current commit) and the partial CSVs to WSL (rsync over ssh). Check the git commit
   matches on both sides.
4. In WSL (Ubuntu 24.04, python3.12), install only what the driver needs (numpy etc., same versions as AWS: compare
   `pip freeze`). Run the remaining rows split into ~12-20 parallel chunks (by j2b angle x planner x grid region), each
   writing its own part CSV. Use the driver's own resume/filter options if it has them; otherwise a thin wrapper that
   calls the same functions for a subset of placements. Never modify the planner/torque/collision code.
5. Merge: concatenate existing rows + new rows, drop exact-duplicate keys, verify every slice has exactly 1,620 rows
   (6-DOF P0, P1, P2 and the 7-DOF reference), same columns and column order as the AWS CSV, no NaNs where AWS has none.
   Spot-check 10 random rows by recomputing them on AWS (unpause briefly is not needed: run a single-row call in a
   separate process) and confirm identical values.
6. Copy the merged CSV(s) back to the exact AWS paths (keep a .bak of the originals). Then `kill -KILL` the paused AWS
   sweep processes. The worker will see the driver exit; when it re-runs the driver it resumes, finds all rows present,
   and finishes immediately. If the worker instead reports FAIL, tell the coordinator; don't edit checks.
7. Write ~/work/results/exp-b/logs/stage3_w2_local_compute.md on AWS: what ran where, commit hash, row counts,
   spot-check results, timings. The experiment log entry must say "W2 sweep remainder computed on owner's PC (i9, WSL),
   identical code at commit <hash>".

## Don'ts
No code/parameter/grid/criteria changes. Don't touch the W1 (bottle) results or the runner/guard. Don't stop ros-gazebo
jobs that hold the sim lock.
