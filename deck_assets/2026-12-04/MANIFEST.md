# Deck assets, 4 Dec 2026 (for the 5 Dec report and script)

All files are PNG, 1600 px wide or smaller, each under 2 MB. Stills are single frames pulled with ffmpeg from Gazebo recordings (real physics runs). Animation sheets are 12-frame contact sheets (4 x 3 grid, frames at the midpoints of 12 equal time bins). The mp4 files themselves are not copied.

## Stills

| File | Source video | Time (s) | Notes |
|---|---|---:|---|
| stills/w1_cap.png | D:\hermes\btp-aws-workspace\results\gazebo_videos\exph_w1_seq_tipfix_v2.mp4 | 20.0 | EXP-H seq_tipfix_v2, W1 bottle cap. Both hands on bottle and cap. Run result in overlay: cap turned 415 deg of 360 needed, PASS. |
| stills/w1_cap_alt1.png | same | 14.0 | Alternate, hands closing on the cap. |
| stills/w1_cap_alt2.png | same | 17.0 | Alternate, mid-turn. |
| stills/w1_cap_alt3.png | same | 26.0 | Alternate, mid-turn. |
| stills/w2_drawer.png | D:\hermes\btp-aws-workspace\results\gazebo_videos\expi_i2_run2.mp4 | 8.7 | EXP-I I-2 run 2 (handle mu 1.5, grasp +0.048), W2 drawer. Hands on handle, drawer partly open. Run result in overlay: drawer moved 113.7 mm of 117 mm needed, FAIL. |
| stills/w2_drawer_alt1.png | same | 8.4 | Alternate, grasp on handle at start of pull. |
| stills/w2_drawer_alt2.png | same | 9.0 | Alternate, drawer further out. |
| stills/w2_drawer_alt3.png | same | 9.5 | Alternate, near end of pull. |
| stills/shoulder_45Nm.png | D:\hermes\btp-aws-workspace\hermes-box\work\results\exp-videos-v2-2026-12-04\runs\mgA_v2\video\rec.mp4 | 7.0 | mgA_v2: printed gear, shoulder effort cap **4.5 N.m** (numbers.json `effort_cap_n_m: 4.5`; the file name keeps the requested "45Nm"). Left arm horizontal (j2 = 0), 0.5 kg payload, verdict HOLD. No text overlay in this video. |
| stills/shoulder_A0_12Nm.png | D:\hermes\btp-aws-workspace\hermes-box\work\results\exp-videos-2026-12-04b\A0\rec.mp4 | 20.0 | A0 gate, shoulder effort cap 12 N.m, left arm horizontal (j2 = 0), 0.5 kg payload, 10 s hold, verdict HOLD. |

The two shoulder videos show no separate payload object in the hand; the 0.5 kg payload is the value in each run's numbers.json. The orange bottle in those frames is part of the scene.

The drawer video's camera crops the top of the mast; arms, base and drawer are all in frame.

## Animation contact sheets

| Sheet | Animation (full path) | Duration | Resolution | What it shows |
|---|---|---:|---|---|
| animations/01_cycloidal_gear_01_sheet.png | D:\btp-workspace\visuals\01_cycloidal_gear\gear_01.mp4 | 32.0 s | 1920x1080, 30 fps | Light-theme explainer of the shoulder cycloidal gear: parts, eccentric driving the disc (30:1, input vs output angle), PLA lobe weak point, capacity bars. |
| animations/V01_cycloidal_sheet.png | D:\btp-workspace\visuals\V01_cycloidal\V01_cycloidal.mp4 | 85.0 s | 1920x1080, 30 fps | Long dark-theme explainer of the single-stage cycloidal reducer: disc profile, running cutaway, output pin/hole failure check, what the gear can carry. Superseded by the V01b clips. |
| animations/V01b_gear_A_assemble_spin_sheet.png | D:\btp-workspace\visuals\V01b_cycloidal\gear_A_assemble_spin.mp4 | 9.0 s | 1920x1080, 30 fps | Parts seat along the shaft, camera orbits 30 deg, front view dissolves to cutaway (play once). |
| animations/V01b_gear_B_running_loop_sheet.png | D:\btp-workspace\visuals\V01b_cycloidal\gear_B_running_loop.mp4 | 15.0 s | 1920x1080, 30 fps | Looping front cutaway; front and rear discs orbit out of phase. |
| animations/V01b_gear_B_running_loop_slowed_sheet.png | D:\btp-workspace\visuals\V01b_cycloidal\gear_B_running_loop_slowed.mp4 | 30.0 s | 1920x1080, 30 fps | Same as B at half speed. |
| animations/V01b_gear_C_weak_point_loop_sheet.png | D:\btp-workspace\visuals\V01b_cycloidal\gear_C_weak_point_loop.mp4 | 10.0 s | 1920x1080, 30 fps | Close-up loop of the fixed pins; red highlight moves between PLA lobes (weak point). |
| animations/V02_spm_wrist_sheet.png | D:\btp-workspace\visuals\V02_spm_wrist\V02_spm_wrist.mp4 | 15.0 s | 1920x1080, 30 fps | SPM wrist reach cone (schematic): sweep reveals the cone, green tick for straight-down cap grip, red arrow where the drawer handle's horizontal grip is outside the cone. |
| animations/V03_elbow_swivel_sheet.png | D:\btp-workspace\visuals\V03_elbow_swivel\V03_elbow_swivel.mp4 | 15.0 s | 1920x1080, 30 fps | Hand fixed on the bottle cap while the elbow swivels a full turn; red when the upper arm swings toward the mast, green when away. |
| animations/V04_tipping_sheet.png | D:\btp-workspace\visuals\V04_tipping\V04_tipping.mp4 | 15.0 s | 1920x1080, 30 fps | EXP-L home-pose tipping: weight line moves toward the front-caster guide but stays past it. Earlier version of V04b. |
| animations/V04b_tipping_sheet.png | D:\btp-workspace\visuals\V04b_tipping\V04b_tipping.mp4 | 15.0 s | 1920x1080, 30 fps | Revised tipping clip: CoM projection moves 188.9 to 179.7 mm as motors move to the shoulder pedestal, still 29.7 mm past the 150 mm tipping edge. |
| animations/V05_belt_drive_sheet.png | D:\btp-workspace\visuals\V05_belt_drive\V05_belt_drive.mp4 | 15.0 s | 1920x1080, 30 fps | Elbow motor moves back to the mast; belt over two equal pulleys lifts the forearm; tight side highlighted. |

Not included as animations: work/native.mp4, work/preview.mp4, tools/*.mp4, V01_cycloidal/gpu_check.mp4 and 01_cycloidal_gear/gear_01.manimgx.mp4 (intermediate renders), and V06_research_story / V07_charts (static PNG/SVG only, no video).
