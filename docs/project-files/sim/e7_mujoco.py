"""E7.2 / E2.3 physics check in MuJoCo: the chosen design squeezes and lifts a box off the floor.

The base is a free body resting on its real contact points (2 wheels + 2 casters), so tipping is
not assumed - it emerges from the physics.  Servos are position-controlled with their torque
limited to the datasheet continuous torque; the squeeze comes from commanding the yaw joints
inward past the contact, so the pads press with the yaw motor's torque limit.
"""
import numpy as np, json, sys
import mujoco
from design_eval import *
from e2_e5 import CHOSEN

P = dict(CHOSEN)
MOT = dict(yaw="STS3250-12V", shoulder="STS3250-12V", elbow="STS3215-12V", wrist="STS3215-12V")
PAD_T = 0.01

def arm_xml(side, p):
    s = 1 if side == "L" else -1
    L1, L2 = p["L1"], p["L2"]
    lk = LINK_KG_PER_M
    cont = {k: MOTORS[v]["cont"] for k, v in MOT.items()}
    body = f"""
    <body name="{side}_yaw" pos="{p['xs']} {s*p['ys']} {p['zs']}">
      <joint name="{side}_q1" axis="0 0 1" damping="0.3" armature="0.01"/>
      <geom type="box" size="0.012 0.02 0.017" pos="0 0 -0.03" mass="{MOTORS[MOT['yaw']]['mass']}" contype="0" conaffinity="0" rgba=".2 .2 .2 1"/>
      <body name="{side}_sh">
        <joint name="{side}_q2" axis="0 -1 0" damping="0.3" armature="0.01"/>
        <geom type="box" size="0.012 0.02 0.017" mass="{MOTORS[MOT['shoulder']]['mass'] + BRACKET_KG}" contype="0" conaffinity="0" rgba=".2 .2 .2 1"/>
        <geom type="capsule" fromto="0 0 0 {L1} 0 0" size="0.01" mass="{lk*L1}" contype="0" conaffinity="0" rgba=".7 .7 .75 1"/>
        <body name="{side}_el" pos="{L1} 0 0">
          <joint name="{side}_q3" axis="0 -1 0" damping="1.5" armature="0.01"/>
          <geom type="box" size="0.012 0.02 0.017" mass="{MOTORS[MOT['elbow']]['mass'] + BRACKET_KG}" contype="0" conaffinity="0" rgba=".2 .2 .2 1"/>
          <geom type="capsule" fromto="0 0 0 {L2} 0 0" size="0.01" mass="{lk*L2}" contype="0" conaffinity="0" rgba=".7 .7 .75 1"/>
          <body name="{side}_wr" pos="{L2} 0 0">
            <joint name="{side}_q4" axis="1 0 0" damping="0.5" armature="0.005"/>
            <geom type="box" size="0.01 0.01 0.01" mass="{MOTORS[MOT['wrist']]['mass'] + BRACKET_KG}" contype="0" conaffinity="0"/>
            <geom name="{side}_pad" type="box" size="0.03 {PAD_T/2} 0.03" pos="0 {-s*PAD_T/2} 0" mass="{PAD_KG}"
                  friction="{p['mu']} 0.01 0.001" condim="4" contype="2" conaffinity="2" rgba=".9 .3 .2 1"/>
          </body>
        </body>
      </body>
    </body>"""
    acts = f"""
    <position name="{side}_a1" joint="{side}_q1" kp="40" forcerange="-{cont['yaw']} {cont['yaw']}" forcelimited="true"/>
    <position name="{side}_a2" joint="{side}_q2" kp="300" forcerange="-{cont['shoulder']} {cont['shoulder']}" forcelimited="true"/>
    <position name="{side}_a3" joint="{side}_q3" kp="300" forcerange="-{cont['elbow']} {cont['elbow']}" forcelimited="true"/>
    <position name="{side}_a4" joint="{side}_q4" kp="100" forcerange="-{cont['wrist']} {cont['wrist']}" forcelimited="true"/>"""
    return body, acts

def build(p, m_obj, w=0.10, h=0.10, gap=0.02, gravity=(0, 0, -9.81), weld=False):
    xo = KOBUKI_RADIUS + gap + w / 2
    bL, aL = arm_xml("L", p); bR, aR = arm_xml("R", p)
    if weld:
        weld_geom = f'<geom name="obj" type="box" size="{w/2} {w/2} {h/2}" pos="{xo} 0 {h/2 + p["lift"]}" mass="{m_obj}" contype="0" conaffinity="0" rgba=".9 .8 .3 1"/>'
        free_obj = '<body name="obj" pos="0.9 0.9 0.05"><freejoint/><geom type="box" size="0.01 0.01 0.01" mass="0.001"/></body>'
    else:
        weld_geom = ""
        free_obj = f'<body name="obj" pos="{xo} 0 {h/2 + 0.0005}"><freejoint/><geom name="obj" type="box" size="{w/2} {w/2} {h/2}" mass="{m_obj}" friction="{p["mu"]} 0.01 0.001" condim="4" contype="1" conaffinity="3" rgba=".9 .8 .3 1"/></body>'
    xml = f"""
<mujoco model="btp_bimanual">
  <option timestep="0.0005" integrator="implicitfast" gravity="{gravity[0]} {gravity[1]} {gravity[2]}" cone="elliptic" impratio="10" noslip_iterations="5"/>
  <worldbody>
    <light pos="0 0 2"/>
    <geom name="floor" type="plane" size="2 2 0.1" friction="{p['mu']} 0.01 0.001" contype="1" conaffinity="1"/>
    <body name="base" pos="0 0 0">
      <freejoint/>
      <geom type="cylinder" size="{KOBUKI_RADIUS} 0.05" pos="0 0 0.0624" mass="{KOBUKI_MASS}" contype="0" conaffinity="0" rgba=".3 .3 .3 1"/>
      <geom name="wheel_l" type="sphere" size="0.035" pos="0 0.115 0.035" mass="0.01" friction="1 0.01 0.001" contype="4" conaffinity="1"/>
      <geom name="wheel_r" type="sphere" size="0.035" pos="0 -0.115 0.035" mass="0.01" friction="1 0.01 0.001" contype="4" conaffinity="1"/>
      <geom name="caster_f" type="sphere" size="0.017" pos="0.115 0 0.017" mass="0.01" friction="1 0.01 0.001" contype="4" conaffinity="1"/>
      <geom name="caster_b" type="sphere" size="0.017" pos="-0.135 0 0.017" mass="0.01" friction="1 0.01 0.001" contype="4" conaffinity="1"/>
      <geom type="box" size="0.05 0.08 0.02" pos="{p['equip_pos'][0]} {p['equip_pos'][1]} {p['equip_pos'][2]}" mass="{p['equip_mass']}" contype="0" conaffinity="0" rgba=".2 .4 .8 1"/>
      {bL}
      {bR}
      {weld_geom}
    </body>
    {free_obj}
  </worldbody>
  <actuator>{aL}{aR}</actuator>
</mujoco>"""
    return xml, xo

def ik4(p, tgt, left):
    """Yaw-pitch-pitch IK, then the wrist roll that best lines the pad up with the object's face."""
    q1, q2, q3, _ = ik_ypp(p, tgt, left)
    s = 1 if left else -1
    R3 = rotz(q1) @ roty(-q2) @ roty(-q3)
    grid = np.linspace(-1.2, 1.2, 481)
    score = [(R3 @ rotx(a) @ np.array([0, -s, 0]))[1] * -s for a in grid]
    return np.array([q1, q2, q3, grid[int(np.argmax(score))]])

def run(m_obj, w=0.10, h=0.10, gravity=(0, 0, -9.81), squeeze_in=0.03, T=7.0, record=False, weld=False):
    p = dict(P)
    xml, xo = build(p, m_obj, w, h, gravity=gravity, weld=weld)
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    jn = [f"{s}_q{i}" for s in "LR" for i in range(1, 5)]
    qadr = [model.jnt_qposadr[model.joint(n).id] for n in jn]
    def targets(dz, y_off):
        out = []
        for left in (True, False):
            sg = 1 if left else -1
            surf = ik4(p, np.array([xo, sg * (w / 2 + PAD_T + max(y_off, 0)), h / 2 + dz]), left)
            inner = ik4(p, np.array([xo, sg * (w / 2 + PAD_T + y_off), h / 2 + dz]), left)
            surf[0] = inner[0]          # yaw pushes past the surface -> squeeze at the yaw torque limit
            out.append(surf)
        return np.concatenate(out)
    q_open = targets(0.0, 0.02); q_sq = targets(0.0, -squeeze_in); q_lift = targets(p["lift"], -squeeze_in)
    if weld:
        q_open = q_sq = q_lift = targets(p["lift"], 0.0)
    for i, a in enumerate(qadr): data.qpos[a] = q_open[i]
    data.ctrl[:] = q_open
    mujoco.mj_forward(model, data)
    obj_id = model.body("obj").id; base_id = model.body("base").id
    cb = model.geom("caster_b").id; cf = model.geom("caster_f").id
    wl = model.geom("wheel_l").id; wr = model.geom("wheel_r").id
    padL = model.geom("L_pad").id; padR = model.geom("R_pad").id; pz0 = None
    z0 = None; log = dict(t=[], obj_z=[], base_tilt_deg=[], caster_b_N=[], caster_f_N=[], tau=[])
    max_tau = np.zeros(8); min_cb = np.inf; min_wheel = np.inf; max_tilt = 0.0
    f6 = np.zeros(6)
    while data.time < T:
        t = data.time
        if t < 1.0: c = q_open
        elif t < 2.0:
            a = min(1.0, (t - 1.0) / 0.6); c = (1 - a) * q_open + a * q_sq
        elif t < 4.0:
            a = (t - 2.0) / 2.0; a = a * a * (3 - 2 * a)
            c = (1 - a) * q_sq + a * q_lift
        else: c = q_lift
        data.ctrl[:] = c
        mujoco.mj_step(model, data)
        if z0 is None and t > 0.5: z0 = data.xpos[obj_id][2]
        if pz0 is None and t > 1.9: pz0 = (data.geom_xpos[padL][2] + data.geom_xpos[padR][2]) / 2; oz_sq = data.xpos[obj_id][2]
        if int(data.time / 0.0005) % 20 == 0:
            fb = ff = fw = 0.0
            for k in range(data.ncon):
                con = data.contact[k]
                if wl in (con.geom1, con.geom2) or wr in (con.geom1, con.geom2):
                    mujoco.mj_contactForce(model, data, k, f6); fw += f6[0]
                if cb in (con.geom1, con.geom2):
                    mujoco.mj_contactForce(model, data, k, f6); fb += f6[0]
                if cf in (con.geom1, con.geom2):
                    mujoco.mj_contactForce(model, data, k, f6); ff += f6[0]
            R = data.xmat[base_id].reshape(3, 3)
            tilt = np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))
            tau = data.actuator_force.copy()
            if t > 1.0: max_tau = np.maximum(max_tau, np.abs(tau))
            if t > 1.0:
                min_cb = min(min_cb, fb); min_wheel = min(min_wheel, fw); max_tilt = max(max_tilt, tilt)
            if record:
                log["t"].append(round(t, 3)); log["obj_z"].append(float(data.xpos[obj_id][2])); log["base_tilt_deg"].append(float(tilt))
                log["caster_b_N"].append(float(fb)); log["caster_f_N"].append(float(ff)); log["tau"].append(tau.tolist())
    rise = data.xpos[obj_id][2] - z0
    pad_rise = (data.geom_xpos[padL][2] + data.geom_xpos[padR][2]) / 2 - pz0
    slip = pad_rise - (data.xpos[obj_id][2] - oz_sq)
    R = data.xmat[base_id].reshape(3, 3); tilt = np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))
    lim = np.array([MOTORS[MOT[k]]["cont"] for k in ("yaw", "shoulder", "elbow", "wrist")] * 2)
    res = dict(m_obj=m_obj, rise_cm=round(100 * rise, 2), pad_rise_cm=round(100 * pad_rise, 2), slip_cm=round(100 * slip, 2), lifted=bool(rise > 0.05 and slip < 0.02), base_tilt_deg=round(float(tilt), 2),
               min_rear_caster_N=round(float(min_cb), 2), min_wheels_N=round(float(min_wheel), 2),
               max_base_tilt_deg=round(float(max_tilt), 2), tipped=bool(max_tilt > 3.0),
               max_tau=[round(float(x), 3) for x in max_tau], tau_limit=lim.tolist(),
               saturated=[jn[i] for i in range(8) if max_tau[i] > 0.98 * lim[i]])
    return (res, log) if record else res

def tip_mass_analytic(w=0.10, h=0.10, gap=0.02):
    from e2_e5 import carry_pose_masses
    motors = dict(yaw=MOT["yaw"], shoulder=MOT["shoulder"], elbow=MOT["elbow"], gripper="STS3215-12V")
    lo, hi = 0.0, 10.0
    for _ in range(40):
        m = (lo + hi) / 2
        if edge_margin(combined_com(carry_pose_masses(P, motors, m, w, h, gap))[1][:2]) > 0: lo = m
        else: hi = m
    return lo

if __name__ == "__main__":
    out = {}
    res, log = run(0.5, record=True)
    out["nominal_0.5kg"] = res; out["nominal_log"] = log
    print("nominal:", res)
    out["mass_sweep"] = []
    for m in (0.25, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.2):
        r = run(m); out["mass_sweep"].append(r)
        print("mass", m, r["rise_cm"], r["slip_cm"], r["lifted"], r["max_base_tilt_deg"], r["min_wheels_N"], r["saturated"])
    out["shape_sweep"] = []
    for w, h in ((0.06, 0.10), (0.14, 0.10), (0.18, 0.10), (0.10, 0.05), (0.10, 0.15), (0.18, 0.15)):
        r = run(0.5, w=w, h=h); r["w"] = w; r["h"] = h; out["shape_sweep"].append(r)
        print("shape", w, h, r["rise_cm"], r["slip_cm"], r["lifted"], r["max_tau"][:4], r["saturated"])
    out["braking"] = []
    for a in (1, 2, 3, 4, 5, 6, 8):
        r = run(0.5, gravity=(a, 0, -9.81)); r["decel"] = a; out["braking"].append(r)
        print("braking", a, r["rise_cm"], r["slip_cm"], r["lifted"], r["max_base_tilt_deg"], r["min_wheels_N"], r["tipped"])
    out["tip_analytic_kg"] = tip_mass_analytic()
    out["tip_sim"] = []
    for m in np.arange(1.0, 3.01, 0.1):
        r = run(float(m), weld=True, T=3.0); r["m"] = float(m); out["tip_sim"].append(r)
        print("tip", round(m, 2), r["max_base_tilt_deg"], r["min_wheels_N"], r["tipped"])
        if r["tipped"]: break
    print("analytic tip mass", out["tip_analytic_kg"])
    json.dump(out, open("results/e7_mujoco.json", "w"), default=float)
