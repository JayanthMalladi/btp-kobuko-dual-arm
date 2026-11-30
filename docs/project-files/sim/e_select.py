"""Design loop (Phases 3-4-6 together): for every geometry, size motors on the object set (E3/E4),
then test tolerance to base pose error (E6).  Keep designs that (a) handle every object in the set
and (b) succeed >= 90 % at +-3 cm / +-8 deg base error; rank by arm mass."""
import numpy as np, json, csv
from multiprocessing import Pool
from design_eval import *
import e6_dof as E6

SETS = {"squeeze": dict(widths=(0.06, 0.10, 0.14, 0.18)),
        "pinch": dict(widths=(0.14, 0.20, 0.26, 0.32))}

def job(a):
    v, L1, L2, xs, ys = a
    V = E6.VARIANTS[v]; strat = V["strategy"]
    p = dict(DEFAULTS, **V, **SETS[strat], L1=L1, L2=L2, xs=xs, ys=ys)
    motors, r, _ = size_motors(p)
    if motors is None or r["frac"] < 0.999:
        return None
    p["motors"] = motors
    best = (-1, None)
    for gap in (0.02, 0.04, 0.06, 0.08):
        if E6.success(p, gap, 0, 0, 1)[0] < 1: continue
        sc = E6.success(p, gap, 0.03, 8, 150)[0]
        if sc > best[0]: best = (sc, gap)
    if best[1] is None: return None
    m = arm_mass(p, motors)
    return dict(variant=v, L1=L1, L2=L2, xs=xs, ys=ys, gap=best[1], tol_success=best[0], arm_kg=round(m, 4),
                margin_cm=round(r["min_margin"] * 100, 2), tau_yaw=round(r["tau_yaw"], 3), tau_sh=round(r["tau_sh"], 3),
                tau_el=round(r["tau_el"], 3), motors="/".join(motors[k] for k in ("yaw", "shoulder", "elbow")))

if __name__ == "__main__":
    Ls = np.round(np.arange(0.08, 0.241, 0.02), 2)
    grid = [(v, a, b, xs, ys) for v in ("squeeze-4", "pinch-4", "squeeze-5r", "pinch-5r")
            for a in Ls for b in Ls for xs in (-0.02, 0.02, 0.06, 0.10) for ys in (0.04, 0.06, 0.08, 0.10)]
    with Pool() as pool:
        rows = [r for r in pool.map(job, grid, chunksize=10) if r]
    with open("results/e_select.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    for v in ("squeeze-4", "pinch-4", "squeeze-5r", "pinch-5r"):
        ok = sorted([r for r in rows if r["variant"] == v and r["tol_success"] >= 0.9], key=lambda r: (r["arm_kg"], -r["tol_success"]))
        allv = [r for r in rows if r["variant"] == v]
        print(f"{v}: {len(allv)} designs handle all objects, {len(ok)} also meet tolerance")
        for r in ok[:5]: print("   ", r)
