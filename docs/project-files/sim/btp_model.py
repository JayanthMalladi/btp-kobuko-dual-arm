"""Shared model for the BTP design experiments.

Frames: base frame at the floor under the Kobuki's centre, x forward, y left, z up.
Units: SI (m, kg, N, N*m). All sourced numbers carry their source in a comment.
"""
import numpy as np

G = 9.81

# ---------------- Kobuki (sources: Yujin spec page, kobuki_description URDF) ----------------
KOBUKI_MASS = 2.35            # kg, small battery (kobuki.yujinrobot.com/about2)
KOBUKI_RADIUS = 0.1758        # m, diameter 351.5 mm (same source)
KOBUKI_HEIGHT = 0.1248        # m, height 124.8 mm (same source)
KOBUKI_COM = np.array([0.0, 0.0, 0.06])   # URDF puts base inertial at base_link origin; z assumed mid-height
KOBUKI_RATED_PAYLOAD = 5.0    # kg hard floor (Kobuki specs); 4.0 on carpet
# Ground contacts (URDF joint origins): wheels at y=+-0.115, casters at x=+0.115 and x=-0.135
SUPPORT = np.array([[0.115, 0.0], [0.0, 0.115], [-0.135, 0.0], [0.0, -0.115]])  # CCW polygon

# ---------------- Motor catalogue ----------------
# cont = continuous torque used for design.  Dynamixel: ROBOTIS guidance continuous = 0.2 x stall
# (robotis.us/robotis-blog/torque-ratings).  Feetech ST3215-C047: datasheet rated 10 kg*cm.
# MG996R: no maker continuous figure; 0.2 x stall used (same conservative rule).
MOTORS = {
    #  name            mass kg  stall N*m  cont N*m  feedback   source
    "MG996R":        dict(mass=0.055, stall=1.08, cont=0.216, feedback=False, src="servodatabase.com (6 V)"),
    "XL430-W250":    dict(mass=0.0572, stall=1.5, cont=0.30, feedback=True, src="ROBOTIS e-Manual (12 V)"),
    "STS3215-12V":   dict(mass=0.055, stall=2.94, cont=0.98, feedback=True, src="Seeed/Feetech ST3215-C047 datasheet; mass servodatabase"),
    "STS3250-12V":   dict(mass=0.0745, stall=4.9, cont=1.57, feedback=True, src="Feetech STS3250 product page (rated 16 kg*cm @12 V)"),
    "XM430-W350":    dict(mass=0.082, stall=4.1, cont=0.82, feedback=True, src="ROBOTIS e-Manual (12 V)"),
    "XM540-W270":    dict(mass=0.165, stall=10.6, cont=2.12, feedback=True, src="ROBOTIS e-Manual (12 V)"),
}

# ---------------- Materials / parts (engineering estimates, flagged as such) ----------------
LINK_KG_PER_M = 0.30   # 20x20x1.5 mm Al square tube: (20^2-17^2) mm^2 * 2700 kg/m^3 = 0.30 kg/m
BRACKET_KG = 0.015     # per joint bracket + screws (estimate)
PAD_KG = 0.020         # rubber-faced pad (estimate)
GRIPPER_KG_NO_MOTOR = 0.035  # printed fingers + linkage (estimate)

def pick_motor(required, sf=1.5, allowed=None):
    """Lightest motor whose continuous torque >= sf * required."""
    names = allowed or [k for k, v in MOTORS.items() if v["feedback"]]
    ok = [n for n in names if MOTORS[n]["cont"] >= sf * required]
    if not ok:
        return None
    return min(ok, key=lambda n: (MOTORS[n]["mass"], -MOTORS[n]["cont"]))

# ---------------- Tip-over ----------------
def edge_margin(p_xy, poly=SUPPORT):
    """Signed distance (m) from point to the support polygon boundary; >0 inside."""
    d = np.inf
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        e = b - a
        nrm = np.array([e[1], -e[0]]) / np.linalg.norm(e)   # outward normal for CCW polygon
        d = min(d, -np.dot(p_xy - a, nrm))
    return d

def combined_com(masses_pos):
    m = sum(mm for mm, _ in masses_pos)
    c = sum(mm * np.asarray(p) for mm, p in masses_pos) / m
    return m, c

def dynamic_margin(masses_pos, acc_xy=(0.0, 0.0)):
    """Margin with a base acceleration (pseudo-force shifts the ZMP by -a*h/g).
    acc_xy is the base acceleration; braking while driving forward = negative x."""
    m, c = combined_com(masses_pos)
    zmp = c[:2] - np.asarray(acc_xy) * c[2] / G
    return edge_margin(zmp)

# ---------------- Arm kinematics (yaw - pitch - pitch [+ wrist]) ----------------
def rotz(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
def roty(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
def rotx(a):
    c, s = np.cos(a), np.sin(a); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
ROT = {"yaw": rotz, "pitch": lambda a: roty(-a), "roll": rotx}   # pitch>0 = link tilts up

def fk(joints, lengths, q, base_pos):
    """joints: list of 'yaw'|'pitch'|'roll'; lengths[i] = link length after joint i.
    Returns list of joint positions, tip position, tip rotation."""
    R = np.eye(3); p = np.asarray(base_pos, float).copy(); pts = []
    for jt, L, qi in zip(joints, lengths, q):
        pts.append(p.copy())
        R = R @ ROT[jt](qi)
        p = p + R @ np.array([L, 0, 0])
    return pts, p, R
