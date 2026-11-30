# Simulation code

Requirements: `python3 -m pip install mujoco numpy scipy matplotlib`. Run each script from this folder.

| Script | Experiment | Output |
| --- | --- | --- |
| btp_model.py | Shared constants (Kobuki, motors with sources), tip-over maths, kinematics | - |
| design_eval.py | Static evaluation of a design on the object set + motor sizing loop | - |
| e3_sweep.py | E3.1 link sweep + E4 loop (~2 min on 4 cores) | results/e3_sweep_*.csv |
| e6_dof.py / e_select.py / e6_final.py | E6.1 DOF tolerance study and combined selection | results/e6_*.json, e_select.csv |
| e2_e5.py / e2_e5b.py | E2.3 payload/tip, E5.1 placement, heavier-object sizing | results/e2_e5*.json |
| e7_mujoco.py | E7.2 MuJoCo lift, mass/shape/braking sweeps, tip-over check (~10 min) | results/e7_mujoco.json |
| e8_checks.py | E8.1 friction sweep, E8.2 servo power, E8.3 equipment layouts (~1 min on 4 cores) | results/e8_checks.json |
| make_figures.py | Figures for the report | results/fig_*.png |
