"""Tolerance curves for the final candidates (fixed geometry, motors sized by the design loop)."""
import json, numpy as np
from design_eval import *
import e6_dof as E6
C = {
 "4 DOF: 3 joints + gripper (top pinch)": dict(v="pinch-4", L1=0.24, L2=0.14, xs=0.06, ys=0.06, gap=0.08, widths=(0.14, 0.20, 0.26, 0.32)),
 "4 DOF: 3 joints + pad (gripper unused)": dict(v="squeeze-4", L1=0.12, L2=0.14, xs=0.10, ys=0.06, gap=0.02, widths=(0.06, 0.10, 0.14, 0.18)),
 "4 DOF: 3 joints + wrist roll + pad (recommended)": dict(v="squeeze-5r", L1=0.12, L2=0.14, xs=0.10, ys=0.06, gap=0.02, widths=(0.06, 0.10, 0.14, 0.18)),
 "5 DOF: 3 joints + wrist roll + gripper": dict(v="pinch-5r", L1=0.22, L2=0.18, xs=0.10, ys=0.08, gap=0.08, widths=(0.14, 0.20, 0.26, 0.32)),
 "6 DOF: 3 joints + wrist pitch + roll + gripper": dict(v="pinch-6", L1=0.08, L2=0.10, xs=0.10, ys=0.06, gap=0.02, widths=(0.14, 0.20, 0.26, 0.32)),
}
out = {}
for name, c in C.items():
    p = dict(DEFAULTS, **E6.VARIANTS[c["v"]], L1=c["L1"], L2=c["L2"], xs=c["xs"], ys=c["ys"], widths=c["widths"])
    motors, r, _ = size_motors(p)
    if motors is None:
        print(name, "motor sizing failed", r["fails"]); continue
    p["motors"] = motors
    curve = []
    for e, eth in E6.LEVELS:
        s, res = E6.success(p, c["gap"], e, eth, 1000, seed=7)
        curve.append(dict(pos_err_cm=e * 100, yaw_err_deg=eth, success=round(s, 3), fails={k: v for k, v in res.items() if k != "ok"}))
    out[name] = dict(c, motors=motors, arm_kg=round(arm_mass(p, motors), 3), objects_ok=r["frac"], curve=curve)
    print(f"{name:52s} arm {out[name]['arm_kg']:.3f} kg objects {r['frac']:.2f} |", " ".join(f"{x['success']*100:3.0f}%" for x in curve))
json.dump(out, open("results/e6_final.json", "w"), indent=1, default=str)
