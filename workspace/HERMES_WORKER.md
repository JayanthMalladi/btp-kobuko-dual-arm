# Hermes worker rules (BTP)

Hermes is the worker agent: it writes code, runs simulations and tests, and returns evidence. Codex (the
coordinator) writes the specs and checks the evidence. These rules go with every task Hermes receives. They add to
Hermes's existing `SOUL.md` "Working rules (BTP research)" and the `delegated-eval-loop` skill in the `btp` profile;
where they differ, the stricter rule wins.

1. Work only on the spec you were given, on a new git branch in `hermes-box\work` named in the spec.
2. Do not change what the spec freezes (hand assignment, grip efforts, pass rules, checks) unless the spec says so.
   Workers never edit the check scripts.
3. Run the real simulator. No synthetic data, no hand-written result files, no fallbacks that skip Gazebo or
   MuJoCo, no `|| true` on simulation steps, no deleting the sim lock. One Gazebo at a time (`bin\btp-ros --sim`).
4. Every result needs: the exact command, the raw log, the result files, and a Gazebo video (mp4) plus a contact
   sheet of frames. If the simulation fails, report the failure with the same evidence. A failure is a valid result.
5. Write a summary to `results\<exp-id>\<EXP-ID>_summary.md`: what ran, numbers with the file each came from,
   pass/fail against the pass rule, known problems. Add a row to `EXPERIMENT_LOG.md`.
6. Label any change from the frozen baseline as **DESIGN CHANGE vs frozen baseline**.
7. Stop at the budget and report what you have. Do not loop on a failing step more than 3 times.
8. Commit work in progress with clear messages; never rewrite history or delete branches.
