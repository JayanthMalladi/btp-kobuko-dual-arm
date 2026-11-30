"""E3.1 + E4 loop: sweep link lengths and shoulder placement, size motors, score designs."""
import itertools, csv, sys
import numpy as np
from design_eval import *

STRATS = {
    "squeeze": dict(strategy="squeeze", ee="pad", widths=(0.06, 0.10, 0.14, 0.18)),
    "pinch":   dict(strategy="pinch", ee="gripper", widths=(0.14, 0.20, 0.26, 0.32)),
}
Ls = np.round(np.arange(0.08, 0.261, 0.02), 3)
XS = (-0.06, -0.02, 0.02, 0.06, 0.10)
YS = (0.04, 0.06, 0.08, 0.10, 0.12)

def one(args):
    strat, extra, (L1, L2, xs, ys) = args
    p = dict(DEFAULTS, **STRATS[strat], L1=L1, L2=L2, xs=xs, ys=ys, **(extra or {}))
    return row(strat, p, L1, L2, xs, ys)

def run(strat, extra=None, out=None):
    from multiprocessing import Pool
    with Pool() as pool:
        rows = pool.map(one, [(strat, extra, g) for g in itertools.product(Ls, Ls, XS, YS)])
    if out:
        with open(out, "w", newline="") as f:
            wr = csv.DictWriter(f, fieldnames=list(rows[0])); wr.writeheader(); wr.writerows(rows)
    return rows

def row(strat, p, L1, L2, xs, ys):
    if True:
        motors, r, _ = size_motors(p)
        return (dict(strategy=strat, L1=L1, L2=L2, xs=xs, ys=ys, frac=r["frac"],
                         feasible=motors is not None and r["frac"] >= 0.999,
                         arm_kg=arm_mass(p, motors) if motors else np.nan,
                         margin_cm=r["min_margin"] * 100 if r["ok"] else np.nan,
                         tau_yaw=r["tau_yaw"], tau_sh=r["tau_sh"], tau_el=r["tau_el"],
                         motors="/".join(motors[k] for k in ("yaw", "shoulder", "elbow")) if motors else "",
                         fails=";".join(f"{k}:{v}" for k, v in r["fails"].items())))

if __name__ == "__main__":
    for s in STRATS:
        rows = run(s, out=f"results/e3_sweep_{s}.csv")
        feas = [r for r in rows if r["feasible"]]
        print(s, "designs:", len(rows), "fully feasible:", len(feas),
              "best frac:", max(r["frac"] for r in rows))
        for r in sorted(feas, key=lambda r: (r["arm_kg"], -r["margin_cm"]))[:8]:
            print("  L1 %.2f L2 %.2f xs %+.2f ys %.2f  arm %.3f kg  margin %.1f cm  tau y/s/e %.2f/%.2f/%.2f  %s"
                  % (r["L1"], r["L2"], r["xs"], r["ys"], r["arm_kg"], r["margin_cm"], r["tau_yaw"], r["tau_sh"], r["tau_el"], r["motors"]))
