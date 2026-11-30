# EXP-V: Video evidence for the BTP findings

Owner: Hermes on Jayanth's PC, btp profile (Opus lead high, Haiku workers, lead-written checks, guard on).
Spec by the coordinator, 2026-11-26 22:18 IST, from Jayanth: "we need video evidences too, so ask hermes to do that too",
plus his framing: "this is a research and a design problem, so if we have enough evidence that it doesn't work, we can disprove it".
Branch exp-v-videos from the current master/experiment branches (read-only use of their results). Do not push.
Do NOT touch D:\prime-agent-harness. Do NOT interrupt EXP-C step 5. Max 2 workers while EXP-C or EXP-F run.

## Goal
Short videos that show each key finding happening, made from the SAME data and models as the reported numbers,
so a reviewer (guide, panel) can see the evidence and not just read it. Failures are shown as plainly as successes.

## Rules
- Every clip is generated from logged trajectories / saved configs / the same sim models used in the experiment.
  No staged or hand-tuned motion. Name the source file(s) for each clip.
- Label every clip on screen (caption bar): experiment ID, configuration, what is being shown, the pass rule,
  the measured number, and PASS / FAIL. Also label the kind of video: "Gazebo physics", "MuJoCo physics",
  or "kinematic replay (no physics)".
- Highlight the evidence: contact/collision pairs in red (EXP-C), CoG point and support polygon on the floor
  (tip-over clips), the 225 mm reach envelope (Option B).
- MP4 (H.264), 1280x720, 30 fps, 10-60 s each. Plus one PNG keyframe per clip.
- Rendering order of preference: Gazebo camera sensor / offscreen render (headless, EGL) -> MuJoCo offscreen
  (mujoco.Renderer, EGL or OSMesa) -> matplotlib/pyvista replay of the URDF meshes. If Gazebo rendering does not work
  in WSL headless, say so in the log and fall back. Installing ffmpeg / render libs in WSL is allowed (infrastructure).

## Clips
1. EXP-C, 6-DOF arm clash (the main evidence that 6-DOF fails on this base): Gazebo W1 (bottle cap) and W2 (desk drawer)
   nominal runs, and the best design-change config from step 4, showing the arm-to-base/mast contact (42-52 mm intrusion).
   Side-by-side or follow-up with the 7-DOF reference on the same task. Use EXP-C step 5 runs; if a run was not recorded,
   re-run it once in Gazebo under the sim lock (after EXP-C finishes).
2. Tip-over, V0 (motors at joints) with 500 g payload at the worst EXP-E/E2 pose: physics sim showing it tipping
   (margin about -53 mm), with CoG leaving the support polygon.
3. Option B (chosen 2026-11-26): same V0 robot with the 225 mm loaded-reach limit, at a pose that stays upright,
   with the envelope drawn; plus one W2 end-of-pull pose that is still feasible.
4. Option A (logged, not pursued): V2 belt layout + 0.50 kg plate at the worst pose, upright with about 0 mm margin.
   For comparison only.
5. EXP-A/B (if trajectories exist): 6-DOF steep reorient (50-90 deg) self-collision vs 7-DOF clearing it.
6. EXP-D: cycloidal gear animation (disc, rollers, output pins turning at the j1 15:1 ratio) from the STEP/DXF geometry,
   and the pin FEA stress plots for steel / supported-both-ends / cantilever (cantilever shown failing, SF 0.57-0.93).
7. EXP-F (after it finishes): one clip per base option tried (outriggers, wider deck, ballast, shoulder mount, 3e geometry)
   at the worst pose, showing the margin and the relaxed reach it allows. Add this as the last EXP-F step or run it
   right after EXP-F.

## Scheduling
- Clips 2-6 need no Gazebo: start now with max 2 workers (MuJoCo / replay), behind EXP-C in priority.
- Clip 1 uses Gazebo: after EXP-C step 5 ends, sharing the sim lock with EXP-F (EXP-F keeps priority).
- Clip 7: after EXP-F.

## Outputs
results/exp-v/: clip MP4s, keyframes/*.png, INDEX.md (one row per clip: file, experiment, what it proves, kind of video,
PASS/FAIL, source data files, the number shown), and a 2-3 min "highlights" MP4 that strings clips 1-4 with title cards.
Log an EXPERIMENT_LOG.md entry.

## Checks (lead writes first)
- Every MP4 opens with ffprobe, has duration >= 10 s, 1280x720, and >= 300 frames (except the highlights reel).
- Every number in a caption matches its source result file (scripted compare).
- Every clip in INDEX.md exists and names at least one existing source file.
- Kind-of-video label present on every clip.
- 7-DOF/6-DOF default regression suites unchanged (no code changes outside results/exp-v and a render script folder).
