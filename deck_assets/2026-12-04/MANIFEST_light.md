# Light-mode animations (Codex re-renders, 4 Dec 2026)

For each clip: a 12-frame contact sheet (`*_sheet.png`, 4x3, frames at the midpoints of 12 equal time bins) and two full-resolution key frames (`*_key1.png`, `*_key2.png`, 1920x1080). The mp4s are not copied. All clips are 1920x1080, 30 fps, silent H.264.

| Clip (full path) | Duration | Key frames (time) | Validation (from the clip folder's README/review.md) |
|---|---:|---|---|
| D:\btp-workspace\visuals\V01b_cycloidal_light\gear_A_assemble_spin.mp4 | 9.0 s | key1 8.6 s assembled front cutaway; key2 4.9 s parts seating | Kinematics and per-frame clearance files byte-identical to the dark export; original validator reused and passed |
| D:\btp-workspace\visuals\V01b_cycloidal_light\gear_B_running_loop.mp4 | 15.0 s | key1 3.0 s, key2 9.0 s running cutaway | same as above |
| D:\btp-workspace\visuals\V01b_cycloidal_light\gear_B_running_loop_slowed.mp4 | 30.0 s | key1 6.0 s, key2 18.0 s (B at half speed) | same as above |
| D:\btp-workspace\visuals\V01b_cycloidal_light\gear_C_weak_point_loop.mp4 | 10.0 s | key1 1.25 s, key2 4.58 s red lobe highlight at the pin | same as above |
| D:\btp-workspace\visuals\V02_spm_wrist_light\V02_spm_wrist.mp4 | 15.0 s | key1 8.5 s cone with straight-down cap grip (green tick); key2 11.9 s side-grip demand outside the cone (red arrow, cross) | 19 meshes match dark vertex-for-vertex; poses/camera match at all 451 samples; validator passed unchanged (75 deg limit) |
| D:\btp-workspace\visuals\V03_elbow_swivel_light\V03_elbow_swivel.mp4 | 15.0 s | key1 5.6 s elbow mid-swivel around the fixed wrist; key2 10.6 s upper arm red near the mast | Poses match dark at all 451 samples; links 180 mm; 0 mm wrist drift; original checks ran without edits |
| D:\btp-workspace\visuals\V04b_tipping_light\V04b_tipping.mp4 | 15.0 s | key1 1.0 s start pose; key2 14.5 s final hold, CoM line still past the tipping edge | 174 drawing paths match at 8 poses; states match at all 450 frames; overshoot still 29.7 mm; review.py byte-identical and passed |
| D:\btp-workspace\visuals\V05_belt_drive_light\V05_belt_drive.mp4 | 15.0 s | key1 10.6 s belt drive with tight-side stripe, forearm lifting; key2 14.5 s final hold, motor on the mast | 57 meshes, 451 motion samples and 8,193 belt samples match dark exactly; original validation passed |

The validation column reports what Codex wrote in each folder; I did not re-run validate.py / review.py myself. I did check every contact sheet and the key frames by eye. In V04b the centre-of-mass marker and red strip are small at full-frame size; crop in if it is used as a report figure.
