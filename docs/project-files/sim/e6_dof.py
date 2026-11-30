"""E6.1: Is 4 DOF (incl. gripper) enough?

The Kobuki can turn on the spot and drive, so it can line up with the object; extra arm joints buy
tolerance to the base stopping in the wrong place.  For each arm configuration we find the most
tolerant link lengths / shoulder position, then measure grasp+lift success against random base
pose errors (dx, dy, dtheta).

Variants ('+g' = gripper, counted as a DOF as the guide does):
  squeeze-4  : yaw-pitch-pitch + pad (+ unused gripper DOF)
  squeeze-5r : yaw-pitch-pitch-wristRoll + pad
  pinch-4    : yaw-pitch-pitch + g                  <- literal "4 DOF incl. gripper"
  pinch-5r   : yaw-pitch-pitch-wristRoll + g
  pinch-5p   : yaw-pitch-pitch-wristPitch + g
  pinch-6    : yaw-pitch-pitch-wristPitch-wristRoll + g
"""
import numpy as np, json, itertools
from multiprocessing import Pool
from design_eval import *

LEVELS = [(0.00, 0), (0.01, 2), (0.02, 5), (0.03, 8), (0.05, 12), (0.08, 20)]
REQ = (0.03, 8)          # design requirement level used to pick the most tolerant geometry
LG = 0.07                # wrist axis -> finger centre for variants with a wrist pitch
WRIST_KG = MOTORS["STS3215-12V"]["mass"] + BRACKET_KG
MOTORS_SQ = dict(yaw="STS3250-12V", shoulder="STS3250-12V", elbow="STS3215-12V", gripper="STS3215-12V")
MOTORS_PI = dict(yaw="STS3215-12V", shoulder="STS3250-12V", elbow="STS3215-12V", gripper="STS3215-12V")
VARIANTS = {
    "squeeze-4": dict(strategy="squeeze", ee="pad", wrist="", n_wrist=0),
    "squeeze-5r": dict(strategy="squeeze", ee="pad", wrist="r", n_wrist=1),
    "pinch-4": dict(strategy="pinch", ee="gripper", wrist="", n_wrist=0),
    "pinch-5r": dict(strategy="pinch", ee="gripper", wrist="r", n_wrist=1),
    "pinch-5p": dict(strategy="pinch", ee="gripper", wrist="p", n_wrist=1),
    "pinch-6": dict(strategy="pinch", ee="gripper", wrist="pr", n_wrist=2),
}
OBJ = {"squeeze": (0.10, 0.10, 0.10), "pinch": (0.20, 0.06, 0.10)}   # (across, depth, height)

def fa_dir(q):
    q1, q2, q3 = q
    return np.array([np.cos(q1) * np.cos(q2 + q3), np.sin(q1) * np.cos(q2 + q3), np.sin(q2 + q3)])

def ang_mod180(a):
    a = (a + np.pi / 2) % np.pi - np.pi / 2
    return abs(a)

def try_grasp(p, xo, yo, psi):
    strat, wr = p["strategy"], p["wrist"]
    w, d, h = OBJ[strat]
    motors = p.get("motors") or (MOTORS_SQ if strat == "squeeze" else MOTORS_PI)
    c, s = np.cos(psi), np.sin(psi)
    ax_depth, ax_across = np.array([c, s, 0]), np.array([-s, c, 0])
    ctr = np.array([xo, yo, 0.0])
    fixed = [(KOBUKI_MASS, KOBUKI_COM), (p["equip_mass"], np.array(p["equip_pos"]))]
    for dz in (0.0, p["lift"]):
        arms = []
        for left in (True, False):
            sg = 1 if left else -1
            if strat == "squeeze":
                tgt = ctr + sg * (w / 2) * ax_across + [0, 0, h / 2 + dz]
            else:
                tgt = ctr + sg * (w / 2 - 0.03) * ax_across + [0, 0, max(h - 0.025, 0.02) + dz]
            wpt = tgt + [0, 0, LG] if "p" in wr else tgt      # wrist pitch: gripper hangs vertically
            sol = ik_ypp(p, wpt, left)
            if sol is None: return "reach"
            q = sol[:3]
            S, E, T, u = arm_points(p, q, left)
            if E[2] < 0.03: return "elbow"
            fa = fa_dir(q)
            if strat == "squeeze":
                if wr == "":
                    alpha = ang_mod180(q[0] - psi)
                else:
                    alpha = np.arcsin(min(1, abs(ax_across @ fa)))
                P = squeeze_force(p, alpha)
                if P is None: return "alignment"
                if wr == "" and P * np.hypot(*(T - S)[:2]) > MOTORS[motors["yaw"]]["cont"]: return "yaw torque"
            else:
                if "p" in wr:
                    q4 = -np.pi / 2 - (q[1] + q[2])
                    if abs(q4) > np.radians(120): return "wrist limit"
                    tool = np.array([0, 0, -1.0])
                else:
                    tool = fa
                    if abs((q[1] + q[2]) + np.pi / 2) > p["tool_tol"]: return "gripper tilt"
                if "r" in wr:
                    ang = np.arcsin(min(1, abs(ax_depth @ tool)))
                else:
                    ang = ang_mod180(q[0] - psi)       # closing axis stays in the arm plane
                if ang > p["yaw_tol"]: return "gripper yaw"
            mm, _ = arm_masses(p, q, motors, left)
            arms += mm
        obj = [(p["m_obj"], ctr + [0, 0, h / 2 + dz])] if dz > 0 else []
        if edge_margin(combined_com(fixed + arms + obj)[1][:2]) < p["min_margin"]:
            return "tip-over"
    return "ok"

def success(p, gap, e, eth, n, seed=0):
    rng = np.random.default_rng(seed)
    w, d, h = OBJ[p["strategy"]]
    xo0 = KOBUKI_RADIUS + gap + d / 2
    res = {}
    for _ in range(n):
        dx, dy = rng.uniform(-e, e, 2); dth = np.radians(rng.uniform(-eth, eth))
        xo = max(xo0 + dx, KOBUKI_RADIUS + 0.005 + d / 2)
        r = try_grasp(p, xo, dy, dth)
        res[r] = res.get(r, 0) + 1
    return res.get("ok", 0) / n, res

def score(args):
    vname, L1, L2, xs, ys = args
    p = dict(DEFAULTS, **VARIANTS[vname], L1=L1, L2=L2, xs=xs, ys=ys)
    best = (-1, None)
    for gap in (0.02, 0.04, 0.06, 0.08):
        if success(p, gap, 0, 0, 1)[0] < 1:      # must work with a perfect stop
            continue
        sc = success(p, gap, *REQ, 120)[0]
        if sc > best[0]:
            best = (sc, gap)
    return (vname, L1, L2, xs, ys, best[0], best[1])

if __name__ == "__main__":
    Ls = np.round(np.arange(0.08, 0.241, 0.02), 2)
    grid = [(v, L1, L2, xs, ys) for v in VARIANTS for L1 in Ls for L2 in Ls
            for xs in (0.02, 0.06, 0.10) for ys in (0.06, 0.08, 0.10)]
    with Pool() as pool:
        scored = pool.map(score, grid, chunksize=20)
    out = {}
    for v in VARIANTS:
        cand = sorted([s for s in scored if s[0] == v and s[6] is not None], key=lambda s: -s[5])
        if not cand:
            print(v, "no feasible design"); continue
        _, L1, L2, xs, ys, sc, gap = cand[0]
        p = dict(DEFAULTS, **VARIANTS[v], L1=L1, L2=L2, xs=xs, ys=ys)
        curve = []
        for e, eth in LEVELS:
            s_, res = success(p, gap, e, eth, 600, seed=1)
            curve.append(dict(pos_err_cm=e * 100, yaw_err_deg=eth, success=s_,
                              fails={k: v2 for k, v2 in res.items() if k != "ok"}))
        out[v] = dict(L1=L1, L2=L2, xs=xs, ys=ys, gap=gap, n_feasible_designs=len(cand), curve=curve)
        print(f"{v:11s} L1 {L1:.2f} L2 {L2:.2f} xs {xs:+.2f} ys {ys:.2f} gap {gap:.2f} | " +
              " ".join(f"{c['success']*100:3.0f}%" for c in curve), "| worst fails:", curve[-1]["fails"])
    json.dump(out, open("results/e6_dof.json", "w"), indent=1)
