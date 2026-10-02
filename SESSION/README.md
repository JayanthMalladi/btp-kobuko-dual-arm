# SESSION — what to read, in order

> **START HERE:** `SESSION2_HANDOVER.txt`, and jump straight to the
> **`NEXT SESSION TASKS`** block at the very bottom. Five tasks in order, the first
> being the centre regrasp — which is the fix everything else has been an attempt to
> avoid. The block also states what must NOT be touched (`pick-place`).


Written 2026-09-19 just before a context compaction.

1. **`SESSION2_HANDOVER.txt`** — start here. Everything from the session that still
   matters: current state per section, the six fixes that made pick-place work, the
   sensors added, what's open, every key number, and the process lessons.
2. **`STATE.txt`** — machine-generated snapshot of test counts, file inventory and
   parameter values at the moment of writing. Use it to tell whether the tree has
   drifted since.
3. `../ERROR_CATALOGUE.txt` — all 30+ faults with root causes, and a `crosscheck.py`
   that re-derives each from the shipped files.
4. `../SESSION_HANDOVER.txt` — the earlier session. Largely superseded; useful only for
   the history of faults E1–E30.

## The one habit that matters

Run the harness before every zip:

```bash
cd <section>/src/*_behavior && python3 test/harness.py
```

It instantiates the real `TaskNode` and drives its real `cycle()` against a fake robot.
Four bugs reached the user's laptop because this did not exist — a string passed where a
float belonged, a missing argument, three unassigned attributes, and a 148° rotation.
All four are caught in seconds.

## Immediate next action

`reorient` has the gain fix applied but **`reorient.zip` is stale** — rebuild it:

```bash
cd ~/Desktop/project && rm -f reorient.zip && \
  zip -r -q reorient.zip reorient \
  -x '*__pycache__*' '*.pyc' '*/build/*' '*/install/*' '*/log/*' '*.DS_Store'
```
