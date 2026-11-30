"""Static evaluation of one design on the floor-pick task set (used by E2, E3, E4, E5).

Grasp strategy: both arms squeeze the object's left/right faces with pads (or closed gripper
sides); the squeeze force is perpendicular to each arm's vertical plane, so it is produced by
the YAW joint; the pitch joints carry the object's weight.
"""
import numpy as np
from btp_model import *

DEFAULTS = dict(
    L1=0.16, L2=0.16, xs=0.02, ys=0.07, zs=0.175,
    m_obj=0.5, mu=0.5, sf=1.5, lift=0.08,
    equip_mass=0.9, equip_pos=(-0.05, 0.0, 0.16), counterweight=0.0, cw_pos=(-0.11, 0.0, 0.14),
    placement="joints",          # 'joints' | 'belt' | 'linkage' : where the elbow motor sits
    ee="pad",                    # 'pad' | 'gripper'
    widths=(0.06, 0.10, 0.14, 0.18), heights=(0.05, 0.10, 0.15),
    strategy="squeeze",          # 'squeeze': pads on side faces, force from yaw joint
                                 # 'pinch'  : each gripper pinches the object from above near one end
    depth=0.06, grip_open=0.07, tool_tol=np.radians(20), yaw_tol=np.radians(20), finger=0.04,
    min_margin=0.01,             # m, required static tip margin
)

def ee_mass(p, motors):
    """End effector + any wrist motors (lumped at the tip)."""
    wrist = p.get("n_wrist", 0) * (MOTORS["STS3215-12V"]["mass"] + BRACKET_KG)
    if p["ee"] == "gripper":
        return GRIPPER_KG_NO_MOTOR + MOTORS[motors["gripper"]]["mass"] + wrist
    return PAD_KG + wrist

def ik_ypp(p, target, left=True):
    """Analytic IK for yaw-pitch-pitch. Returns (q1,q2,q3, alpha) or None."""
    ys = p["ys"] if left else -p["ys"]
    dx, dy = target[0] - p["xs"], target[1] - ys
    r, z = np.hypot(dx, dy), target[2] - p["zs"]
    L1, L2 = p["L1"], p["L2"]
    D = (r * r + z * z - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if abs(D) > 0.999:          # out of reach (or fully stretched = singular)
        return None
    q3 = -np.arccos(D)          # elbow up
    q2 = np.arctan2(z, r) - np.arctan2(L2 * np.sin(q3), L1 + L2 * np.cos(q3))
    q1 = np.arctan2(dy, dx)
    alpha = abs(q1)             # angle between arm plane and the object's face (face along x)
    return q1, q2, q3, alpha

def arm_points(p, q, left=True):
    ys = p["ys"] if left else -p["ys"]
    q1, q2, q3 = q
    S = np.array([p["xs"], ys, p["zs"]])
    u = np.array([np.cos(q1), np.sin(q1), 0.0])
    E = S + p["L1"] * (np.cos(q2) * u + np.array([0, 0, np.sin(q2)]))
    T = E + p["L2"] * (np.cos(q2 + q3) * u + np.array([0, 0, np.sin(q2 + q3)]))
    return S, E, T, u

def arm_masses(p, q, motors, left=True):
    """List of (mass, position) for one arm in pose q."""
    S, E, T, u = arm_points(p, q, left)
    mm = [
        (MOTORS[motors["yaw"]]["mass"], S - np.array([0, 0, 0.03])),
        (MOTORS[motors["shoulder"]]["mass"] + BRACKET_KG, S),
        (LINK_KG_PER_M * p["L1"], (S + E) / 2),
        (LINK_KG_PER_M * p["L2"], (E + T) / 2),
        (ee_mass(p, motors), T),
        (BRACKET_KG, E),
    ]
    m_el = MOTORS[motors["elbow"]]["mass"]
    if p["placement"] == "joints":
        mm.append((m_el, E))
    elif p["placement"] == "belt":            # motor at shoulder, belt + 2 pulleys + tensioner ~0.06 kg
        mm += [(m_el, S), (0.03, S), (0.03, E)]
    elif p["placement"] == "linkage":         # parallelogram: motor at shoulder, parallel rod ~ L1
        mm += [(m_el, S), (LINK_KG_PER_M * p["L1"] + 0.02, (S + E) / 2)]
    return mm, (S, E, T, u)

def pitch_torques(p, q, motors, f_down, left=True):
    """Gravity torque magnitude at shoulder and elbow pitch joints (N*m), plus f_down at the tip."""
    mm, (S, E, T, u) = arm_masses(p, q, motors, left)
    def lever(point, pivot):   # horizontal lever arm in the arm plane
        return np.dot(point - pivot, u)
    # masses carried by the elbow joint: everything outboard of E (link2, ee, the forearm half of transmission)
    outboard_E = [(m, x) for m, x in mm if np.dot(x - E, u) > 1e-9 or np.allclose(x, T)]
    tau_el = sum(m * G * lever(x, E) for m, x in outboard_E if not np.allclose(x, E)) + f_down * lever(T, E)
    outboard_S = [(m, x) for m, x in mm if not np.allclose(x[:2], S[:2])]
    tau_sh = sum(m * G * lever(x, S) for m, x in outboard_S) + f_down * lever(T, S)
    return abs(tau_sh), abs(tau_el)

def squeeze_force(p, alpha):
    """Pad force per arm needed to hold the object by friction, SF applied."""
    fv = p["m_obj"] * G * p["sf"] / 2
    k = p["mu"] ** 2 * np.cos(alpha) ** 2 - np.sin(alpha) ** 2
    if k <= 0.05 * p["mu"] ** 2:      # misalignment eats (almost) all friction
        return None
    return fv / np.sqrt(k)

def pinch_ok(p, q, left=True):
    """Top pinch: forearm near vertical and gripper closing direction near the x axis."""
    q1, q2, q3 = q
    return abs((q2 + q3) + np.pi / 2) <= p["tool_tol"] and abs(q1) <= p["yaw_tol"]

def evaluate(p, motors, want_detail=False):
    """Run the whole task set. Returns dict of metrics."""
    fixed = [(KOBUKI_MASS, KOBUKI_COM), (p["equip_mass"], np.array(p["equip_pos"]))]
    if p["counterweight"] > 0:
        fixed.append((p["counterweight"], np.array(p["cw_pos"])))
    res = dict(n=0, ok=0, tau_yaw=0.0, tau_sh=0.0, tau_el=0.0, min_margin=np.inf, fails={})
    rows = []
    for w in p["widths"]:
        for h in p["heights"]:
            res["n"] += 1
            best = None
            # base may stop anywhere from bumper contact to 15 cm further; pick the safest feasible stop
            for gap in np.arange(0.02, 0.17, 0.01):
                xo = KOBUKI_RADIUS + gap + w / 2
                reason, worst = None, None
                taus = [0, 0, 0]
                margins = []
                if p["strategy"] == "pinch":
                    xo = KOBUKI_RADIUS + gap + p["depth"] / 2
                    if p["depth"] > p["grip_open"] or w < 0.10:
                        reason = "object shape"; worst = reason; break
                for dz in (0.0, p["lift"]):
                    if p["strategy"] == "squeeze":
                        tgtL = np.array([xo, w / 2, h / 2 + dz])
                    else:
                        tgtL = np.array([xo, w / 2 - 0.03, max(h - 0.025, 0.02) + dz])
                    tgtR = tgtL * np.array([1, -1, 1])
                    sL, sR = ik_ypp(p, tgtL, True), ik_ypp(p, tgtR, False)
                    if sL is None or sR is None:
                        reason = "reach"; break
                    qL, qR = sL[:3], sR[:3]
                    S, E, T, u = arm_points(p, qL, True)
                    if E[2] < 0.03 or E[2] > 0.60:
                        reason = "elbow position"; break
                    if p["strategy"] == "squeeze":
                        P = squeeze_force(p, sL[3])
                        if P is None:
                            reason = "alignment (friction)"; break
                        rh = np.hypot(*(T - S)[:2])
                    else:
                        if not (pinch_ok(p, qL) and pinch_ok(p, qR, False)):
                            reason = "gripper orientation"; break
                        P, rh = 0.0, 0.0   # grip force comes from the gripper motor, not the yaw joint
                    tsh, tel = pitch_torques(p, qL, motors, p["m_obj"] * G / 2, True)
                    taus = [max(taus[0], P * rh), max(taus[1], tsh), max(taus[2], tel)]
                    mmL, _ = arm_masses(p, qL, motors, True); mmR, _ = arm_masses(p, qR, motors, False)
                    obj = [(p["m_obj"], np.array([xo, 0, h / 2 + dz]))] if dz > 0 else []
                    # also check the grasp pose itself with the object still on the floor (dz=0) -> arms only
                    margins.append(edge_margin(combined_com(fixed + mmL + mmR + obj)[1][:2]))
                if reason is None:
                    m = min(margins)
                    if m < p["min_margin"]:
                        reason = "tip-over"
                if reason is None:
                    cand = (m, gap, taus)
                    if best is None or m > best[0]:
                        best = cand
                else:
                    worst = reason
            if best is None:
                res["fails"][worst] = res["fails"].get(worst, 0) + 1
                rows.append((w, h, False, worst))
                continue
            res["ok"] += 1
            m, gap, taus = best
            res["tau_yaw"] = max(res["tau_yaw"], taus[0]); res["tau_sh"] = max(res["tau_sh"], taus[1])
            res["tau_el"] = max(res["tau_el"], taus[2]); res["min_margin"] = min(res["min_margin"], m)
            rows.append((w, h, True, f"gap {gap:.2f} m, margin {m*100:.1f} cm"))
    res["frac"] = res["ok"] / res["n"]
    if want_detail:
        res["rows"] = rows
    return res

def arm_mass(p, motors):
    m = sum(MOTORS[motors[k]]["mass"] for k in ("yaw", "shoulder", "elbow"))
    m += LINK_KG_PER_M * (p["L1"] + p["L2"]) + 2 * BRACKET_KG + ee_mass(p, motors)
    if p["placement"] == "belt": m += 0.06
    if p["placement"] == "linkage": m += LINK_KG_PER_M * p["L1"] + 0.02
    return m

def size_motors(p, max_iter=6):
    """Phase 3-4 loop: torques -> motors -> masses -> torques ... until motors stop changing."""
    motors = dict(yaw="XL430-W250", shoulder="XL430-W250", elbow="XL430-W250", gripper="STS3215-12V")
    history = []
    for it in range(max_iter):
        r = evaluate(p, motors)
        if r["ok"] == 0:
            return None, r, history
        new = dict(motors)
        # Squeeze force already contains SF; gravity torques do not -> apply SF to pitch joints.
        new["yaw"] = pick_motor(r["tau_yaw"], 1.0)
        new["shoulder"] = pick_motor(r["tau_sh"], p["sf"])
        new["elbow"] = pick_motor(r["tau_el"], p["sf"])
        history.append((dict(motors), r["tau_yaw"], r["tau_sh"], r["tau_el"]))
        if None in (new["yaw"], new["shoulder"], new["elbow"]):
            return None, r, history
        if new == motors:
            return motors, r, history
        motors = new
    return motors, evaluate(p, motors), history
