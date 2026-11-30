"""E2 (payload / tip-over) and E5 (motor placement) on the chosen design."""
import numpy as np, json
from design_eval import *

CHOSEN = dict(DEFAULTS, strategy="squeeze", ee="pad", n_wrist=1, widths=(0.06, 0.10, 0.14, 0.18),
              L1=0.12, L2=0.14, xs=0.10, ys=0.06)

def capacity(p, motors):
    """Largest object mass (kg) the design lifts for EVERY object in the set, and what limits it."""
    last_ok, limit = 0.0, None
    for m in np.arange(0.1, 3.01, 0.05):
        q = dict(p, m_obj=m)
        r = evaluate(q, motors)
        why = None
        if r["frac"] < 0.999:
            why = "tip-over" if "tip-over" in r["fails"] else ",".join(r["fails"])
        elif r["tau_yaw"] > MOTORS[motors["yaw"]]["cont"]:
            why = "yaw motor (squeeze)"
        elif p["sf"] * r["tau_sh"] > MOTORS[motors["shoulder"]]["cont"]:
            why = "shoulder motor"
        elif p["sf"] * r["tau_el"] > MOTORS[motors["elbow"]]["cont"]:
            why = "elbow motor"
        if why:
            return round(last_ok, 2), why
        last_ok = m
    return round(last_ok, 2), "none up to 3 kg"

def carry_pose_masses(p, motors, m_obj, w=0.10, h=0.10, gap=0.02):
    xo = KOBUKI_RADIUS + gap + w / 2
    items = [(KOBUKI_MASS, KOBUKI_COM), (p["equip_mass"], np.array(p["equip_pos"]))]
    if p["counterweight"]: items.append((p["counterweight"], np.array(p["cw_pos"])))
    for left in (True, False):
        tgt = np.array([xo, (w / 2) * (1 if left else -1), h / 2 + p["lift"]])
        q = ik_ypp(p, tgt, left)[:3]
        items += arm_masses(p, q, motors, left)[0]
    items.append((m_obj, np.array([xo, 0, h / 2 + p["lift"]])))
    return items

def max_braking(items):
    lo, hi = 0.0, 20.0
    for _ in range(40):
        a = (lo + hi) / 2
        if dynamic_margin(items, (-a, 0)) > 0: lo = a
        else: hi = a
    return lo

if __name__ == "__main__":
    out = {}
    p = dict(CHOSEN)
    motors, r, hist = size_motors(p)
    out["motors"] = motors; out["loop_history"] = [(h[0], round(h[1], 3), round(h[2], 3), round(h[3], 3)) for h in hist]
    out["arm_kg"] = round(arm_mass(p, motors), 3)
    out["nominal"] = {k: (round(float(v), 4) if isinstance(v, (float, np.floating)) else v) for k, v in r.items()}
    print("motors", motors, "arm kg", out["arm_kg"]); print("loop", out["loop_history"]); print("nominal", out["nominal"])

    # ---- E2: payload budget
    fixed_equipment = p["equip_mass"]
    budget = dict(rated=KOBUKI_RATED_PAYLOAD, planned_80pct=0.8 * KOBUKI_RATED_PAYLOAD,
                  arms=2 * out["arm_kg"], equipment=fixed_equipment)
    out["budget"] = budget
    caps = {}
    for label, extra in [("baseline (equipment 0.9 kg at x=-5 cm)", {}),
                         ("equipment moved to rear edge (x=-11 cm)", dict(equip_pos=(-0.11, 0, 0.16))),
                         ("+0.5 kg counterweight at rear", dict(counterweight=0.5)),
                         ("+1.0 kg counterweight at rear", dict(counterweight=1.0)),
                         ("friction mu=0.3", dict(mu=0.3)), ("friction mu=0.8", dict(mu=0.8))]:
        q = dict(p, **extra)
        caps[label] = capacity(q, motors)
        print("capacity", label, caps[label])
    out["capacity"] = caps
    # rated-payload check at the tip-limited capacity
    m_cap = caps["baseline (equipment 0.9 kg at x=-5 cm)"][0]
    budget["object_at_capacity"] = m_cap
    budget["total_at_capacity"] = round(2 * out["arm_kg"] + fixed_equipment + m_cap, 3)
    # dynamic: braking limit while carrying 0.5 kg
    for m_obj in (0.5, m_cap):
        a = max_braking(carry_pose_masses(p, motors, m_obj))
        out.setdefault("max_braking_ms2", {})[str(m_obj)] = round(a, 2)
        print(f"max braking decel carrying {m_obj} kg: {a:.2f} m/s^2")
    # static margin sweep vs object mass for a chart
    out["margin_vs_mass"] = [(round(m, 2), round(100 * edge_margin(combined_com(carry_pose_masses(p, motors, m))[1][:2]), 2))
                             for m in np.arange(0, 2.01, 0.1)]

    # ---- E5: where the elbow motor sits
    out["placement"] = {}
    for pl in ("joints", "belt", "linkage"):
        q = dict(p, placement=pl)
        m5, r5, _ = size_motors(q)
        cap = capacity(q, m5)
        out["placement"][pl] = dict(motors=m5, arm_kg=round(arm_mass(q, m5), 3), tau_sh=round(r5["tau_sh"], 3),
                                    tau_el=round(r5["tau_el"], 3), margin_cm=round(100 * r5["min_margin"], 2), capacity=cap)
        print("placement", pl, out["placement"][pl])
    json.dump(out, open("results/e2_e5.json", "w"), indent=1, default=float)
