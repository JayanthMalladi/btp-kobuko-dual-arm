"""Follow-ups: tip-only capacity, wrist-motor placement, and designs sized for heavier objects."""
import numpy as np, json
from design_eval import *
import btp_model
from e2_e5 import CHOSEN, carry_pose_masses

# A 2:1 belt reduction on the STS3250 (estimate: +30 g for pulleys/belt, 90 % efficiency)
btp_model.MOTORS["STS3250+2:1belt"] = dict(mass=0.0745 + 0.03, stall=4.9 * 2 * 0.9, cont=1.57 * 2 * 0.9,
                                            feedback=True, src="estimate: STS3250 with 2:1 belt, 90% eff.")
out = {}
p = dict(CHOSEN)
motors, r, _ = size_motors(p)

# tip-only capacity: ignore motor limits, only tip-over (1 cm margin) and reach
def tip_cap(q, motors):
    last = 0
    for m in np.arange(0.1, 4.01, 0.05):
        rr = evaluate(dict(q, m_obj=m), motors)
        if rr["frac"] < 0.999: return round(last, 2), rr["fails"]
        last = m
    return round(last, 2), {}
for label, extra in [("baseline", {}), ("equipment at rear edge", dict(equip_pos=(-0.11, 0, 0.16))),
                     ("+0.5 kg counterweight", dict(counterweight=0.5)), ("no equipment on base", dict(equip_mass=0.001))]:
    out.setdefault("tip_capacity", {})[label] = tip_cap(dict(p, **extra), motors)
    print("tip-only capacity", label, out["tip_capacity"][label])

# wrist roll motor moved to the shoulder (cable/shaft drive): take its mass off the tip
q = dict(p, n_wrist=0)
mw, rw, _ = size_motors(q)
out["wrist_at_shoulder"] = dict(tau_sh=round(rw["tau_sh"], 3), tau_el=round(rw["tau_el"], 3), motors=mw,
                                note="wrist motor mass moved from tip to shoulder; transmission mass not added")
print("wrist at shoulder:", out["wrist_at_shoulder"], "vs joints tau_sh", round(r["tau_sh"], 3), "tau_el", round(r["tau_el"], 3))

# design sized for heavier objects
for m_obj in (0.25, 0.5, 0.75, 1.0, 1.25):
    q = dict(p, m_obj=m_obj)
    mm, rr, _ = size_motors(q)
    out.setdefault("sized_for", {})[m_obj] = dict(motors=mm, arm_kg=round(arm_mass(q, mm), 3) if mm else None,
                                                  tau_yaw=round(rr["tau_yaw"], 2), tau_sh=round(rr["tau_sh"], 2),
                                                  margin_cm=round(100 * rr["min_margin"], 2) if rr["ok"] else None)
    print("sized for", m_obj, out["sized_for"][m_obj])
json.dump(out, open("results/e2_e5b.json", "w"), indent=1, default=str)
