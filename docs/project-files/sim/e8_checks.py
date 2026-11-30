"""E8: closing the open items from design loop 1.

E8.1  Pad friction sweep: analytic capacity and MuJoCo lift test at mu = 0.25 ... 0.8.
E8.2  Power budget: servo current from MuJoCo joint torques (linear current-torque model from
      Feetech no-load and stall currents) against the Kobuki 12 V / 5 A arm port.
E8.3  Equipment from real parts (masses from datasheets / forums) and where it sits:
      tip-over capacity and payload budget for each layout, including a laptop.
"""
import numpy as np, json
from multiprocessing import Pool
from design_eval import *
from e2_e5 import CHOSEN, capacity
import e7_mujoco as E7

MOT = dict(yaw="STS3250-12V", shoulder="STS3250-12V", elbow="STS3215-12V", gripper="STS3215-12V")

# ---------------- E8.1 friction ----------------
MUS = (0.25, 0.3, 0.4, 0.5, 0.65, 0.8)
MASSES = tuple(round(x, 2) for x in np.arange(0.1, 1.61, 0.1))

def mj_job(args):
    mu, m = args
    E7.P["mu"] = mu
    r = E7.run(m)
    return mu, m, r["lifted"], r["slip_cm"], r["max_tau"][:4]

# ---------------- E8.2 power ----------------
# Feetech product pages (feetechrc.com): STS3250-12V no-load 0.28 A, stall 4.2 A at 4.9 N*m;
# STS3215-12V no-load 0.18 A, stall 2.7 A at 2.94 N*m.  Linear model I = I0 + (Is - I0) * tau / tau_s.
CUR = {"STS3250-12V": (0.28, 4.2, 4.9), "STS3215-12V": (0.18, 2.7, 2.94)}
JOINT_MOT = ["STS3250-12V", "STS3250-12V", "STS3215-12V", "STS3215-12V"] * 2

def current(motor, tau, moving=True):
    i0, istall, ts = CUR[motor]
    return (i0 if moving else 0.0) + (istall - i0) * min(abs(tau), ts) / ts

# ---------------- E8.3 equipment ----------------
# (name, kg, (x, y, z) in base frame, source)
PARTS = {
    "pi5":     (0.050, (-0.10, 0.00, 0.14), "Raspberry Pi 5 board ~46-50 g (ghacks / retailer pages)"),
    "jetson":  (0.174, (-0.09, 0.00, 0.15), "Jetson Orin Nano devkit 174 g (NVIDIA forum)"),
    "lidar":   (0.110, (-0.08, 0.00, 0.19), "RPLIDAR C1 110 g (Slamtec spec)"),
    "camera":  (0.072 + 0.06, (0.06, 0.00, 0.32), "RealSense D435 72 g (Intel forum) + ~60 g mast (estimate)"),
    "plate":   (0.36, (0.00, 0.00, 0.13), "3 mm acrylic top plate, 0.36 m dia (estimate from density 1.18 g/cm3)"),
    "driver":  (0.10, (-0.05, 0.00, 0.14), "servo bus board + wiring + DC-DC (estimate)"),
    "laptop":  (1.80, (0.00, 0.00, 0.16), "typical 14-15 inch laptop 1.5-2.0 kg (estimate)"),
}
LAYOUTS = {
    "Pi 5 + lidar + camera (design-loop-1 guess was 0.9 kg)": ["pi5", "lidar", "camera", "plate", "driver"],
    "Jetson Orin Nano + lidar + camera": ["jetson", "lidar", "camera", "plate", "driver"],
    "Laptop on the centre of the plate": ["laptop", "lidar", "camera", "plate", "driver"],
    "Laptop pushed to the rear edge": ["laptop@rear", "lidar", "camera", "plate", "driver"],
}

def lump(names):
    ms, ps = [], []
    for n in names:
        if n == "laptop@rear":
            m, pos, _ = PARTS["laptop"]; pos = (-0.08, 0.0, 0.16)
        else:
            m, pos, _ = PARTS[n]
        ms.append(m); ps.append(pos)
    ms = np.array(ms); ps = np.array(ps)
    return float(ms.sum()), tuple(np.round((ms[:, None] * ps).sum(0) / ms.sum(), 4))

def tip_cap(q):
    last = 0.0
    for m in np.arange(0.1, 4.01, 0.05):
        rr = evaluate(dict(q, m_obj=m), MOT)
        if rr["frac"] < 0.999: return round(last, 2)
        last = m
    return round(last, 2)

if __name__ == "__main__":
    out = {}
    p = dict(CHOSEN)
    arm_kg = arm_mass(p, MOT)

    # E8.1 analytic
    out["friction_analytic"] = {mu: capacity(dict(p, mu=mu), MOT) for mu in MUS}
    print("analytic capacity (SF 1.5):", out["friction_analytic"])
    # minimum mu to hold 0.5 kg with the yaw at its rated torque and no safety factor
    lo, hi = 0.05, 1.0
    for _ in range(30):
        mu = (lo + hi) / 2
        if capacity(dict(p, mu=mu, sf=1.0), MOT)[0] >= 0.5: hi = mu
        else: lo = mu
    out["mu_min_0p5kg_no_sf"] = round(hi, 3)
    print("min mu for 0.5 kg, no safety factor:", out["mu_min_0p5kg_no_sf"])
    # E8.1 MuJoCo
    jobs = [(mu, m) for mu in MUS for m in MASSES]
    with Pool() as pool:
        res = pool.map(mj_job, jobs)
    mj = {}
    for mu, m, ok, slip, tau in res:
        mj.setdefault(mu, []).append(dict(m=m, lifted=ok, slip_cm=slip, tau=tau))
    out["friction_mujoco"] = mj
    out["friction_mujoco_max_lifted"] = {}
    for mu in MUS:
        rows = sorted(mj[mu], key=lambda r: r["m"])
        best = 0.0
        for r in rows:
            if r["lifted"]: best = r["m"]
            else: break
        out["friction_mujoco_max_lifted"][mu] = best
    print("MuJoCo max lifted mass by mu:", out["friction_mujoco_max_lifted"])

    # E8.2 power from the nominal MuJoCo run (0.5 kg, mu 0.5)
    E7.P["mu"] = 0.5
    r, log = E7.run(0.5, record=True)
    t = np.array(log["t"]); tau = np.abs(np.array(log["tau"]))
    I = np.array([[current(JOINT_MOT[j], tau[k, j]) for j in range(8)] for k in range(len(t))])
    tot = I.sum(1)
    phase = {"approach (t<1 s)": t < 1.0, "squeeze (1-2 s)": (t >= 1.0) & (t < 2.0),
             "lift (2-4 s)": (t >= 2.0) & (t < 4.0), "hold (4-7 s)": t >= 4.0}
    out["power"] = {k: dict(peak_A=round(float(tot[m].max()), 2), mean_A=round(float(tot[m].mean()), 2),
                            per_joint_peak_A=[round(float(x), 2) for x in I[m].max(0)])
                    for k, m in phase.items()}
    worst = sum(current(JOINT_MOT[j], MOTORS[JOINT_MOT[j]]["cont"]) for j in range(8))
    stall = sum(CUR[JOINT_MOT[j]][1] for j in range(8))
    out["power_bounds"] = dict(all_at_rated_A=round(worst, 2), all_stalled_A=round(stall, 2), port_A=5.0)
    # battery endurance (Kobuki Li-ion 14.8 V, 2200 / 4400 mAh) for servo load only at hold current
    hold_W = 12 * out["power"]["hold (4-7 s)"]["mean_A"]
    out["power_bounds"]["hold_W"] = round(hold_W, 1)
    out["power_bounds"]["battery_Wh"] = {"2200 mAh": round(14.8 * 2.2, 1), "4400 mAh": round(14.8 * 4.4, 1)}
    print("power:", json.dumps(out["power"], indent=1)); print("bounds:", out["power_bounds"])

    # E8.3 equipment layouts
    out["equipment"] = {}
    for name, parts in LAYOUTS.items():
        m, pos = lump(parts)
        q = dict(p, equip_mass=m, equip_pos=pos)
        cap = tip_cap(q)
        total = 2 * arm_kg + m + 0.5
        items = carry = None
        from e2_e5 import carry_pose_masses, max_braking
        brake = max_braking(carry_pose_masses(q, MOT, 0.5))
        out["equipment"][name] = dict(equip_kg=round(m, 3), equip_com=pos, tip_capacity_kg=cap,
                                      total_on_base_kg=round(total, 2), pct_of_4kg=round(100 * total / 4.0),
                                      max_brake_ms2=round(brake, 2))
        print(name, out["equipment"][name])
    out["parts"] = {k: dict(kg=v[0], pos=v[1], src=v[2]) for k, v in PARTS.items()}
    json.dump(out, open("results/e8_checks.json", "w"), indent=1, default=float)
