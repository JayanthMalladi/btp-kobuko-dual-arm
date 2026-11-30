import json, csv, numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
# Fig 1: tolerance curves
d = json.load(open("results/e6_final.json"))
fig, ax = plt.subplots(figsize=(7, 4))
for name, v in d.items():
    xs = [f"±{c['pos_err_cm']:.0f} cm\n±{c['yaw_err_deg']}°" for c in v["curve"]]
    ax.plot(range(len(xs)), [100 * c["success"] for c in v["curve"]], marker="o", label=name, lw=2.5 if "recommended" in name else 1.3)
ax.set_xticks(range(len(xs))); ax.set_xticklabels(xs, fontsize=8)
ax.set_ylabel("grasp + lift success (%)"); ax.set_xlabel("base stopping error (position, heading)")
ax.axhline(90, color="grey", ls="--", lw=0.8); ax.legend(fontsize=7, loc="lower left"); ax.set_ylim(0, 105)
ax.set_title("E6.1: tolerance to base positioning error, 1000 random trials per level")
fig.tight_layout(); fig.savefig("results/fig_e6_tolerance.png", dpi=150)
# Fig 2: MuJoCo mass sweep + tip
e7 = json.load(open("results/e7_mujoco.json"))
fig, ax = plt.subplots(1, 2, figsize=(9, 3.5))
ms = [r["m_obj"] for r in e7["mass_sweep"]]; ax[0].plot(ms, [r["rise_cm"] for r in e7["mass_sweep"]], "o-")
ax[0].axvline(1.10, color="grey", ls="--", lw=0.8); ax[0].text(1.11, 2, "predicted slip\n1.10 kg", fontsize=7)
ax[0].set_xlabel("object mass (kg)"); ax[0].set_ylabel("object lifted (cm), target 8"); ax[0].set_title("Grip limit (MuJoCo)")
tm = [r["m"] for r in e7["tip_sim"]]; ax[1].plot(tm, [r["min_wheels_N"] for r in e7["tip_sim"]], "o-")
ax[1].axvline(e7["tip_analytic_kg"], color="grey", ls="--", lw=0.8); ax[1].text(e7["tip_analytic_kg"] - 0.55, 15, f"calculated tip\n{e7['tip_analytic_kg']:.2f} kg", fontsize=7)
ax[1].set_xlabel("object mass held in carry pose (kg)"); ax[1].set_ylabel("load on drive wheels (N)"); ax[1].set_title("Tip-over (MuJoCo vs calculation)")
fig.tight_layout(); fig.savefig("results/fig_e7_limits.png", dpi=150)
# Fig 3: link sweep map (squeeze), lightest feasible arm per (L1, L2)
rows = [r for r in csv.DictReader(open("results/e3_sweep_squeeze.csv")) if r["feasible"] == "True"]
Ls = sorted({float(r["L1"]) for r in csv.DictReader(open("results/e3_sweep_squeeze.csv"))})
M = np.full((len(Ls), len(Ls)), np.nan)
for r in rows:
    i, j = Ls.index(float(r["L1"])), Ls.index(float(r["L2"]))
    M[i, j] = np.nanmin([M[i, j], float(r["arm_kg"])])
fig, ax = plt.subplots(figsize=(5, 4))
im = ax.imshow(M, origin="lower", cmap="viridis_r"); fig.colorbar(im, label="lightest feasible arm (kg)")
ax.set_xticks(range(len(Ls))); ax.set_xticklabels([f"{x:.2f}" for x in Ls], rotation=90, fontsize=7)
ax.set_yticks(range(len(Ls))); ax.set_yticklabels([f"{x:.2f}" for x in Ls], fontsize=7)
ax.set_xlabel("L2 forearm (m)"); ax.set_ylabel("L1 upper arm (m)"); ax.set_title("E3.1: which link lengths work (blank = fails)", fontsize=9)
fig.tight_layout(); fig.savefig("results/fig_e3_linkmap.png", dpi=150)
print("ok")
