import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

parts = ["Lobe–pin contact\n(Hertz, PLA)", "Disc body\n(von Mises, PLA)", "Output pin\n(bending, steel)", "Pin hole\n(bearing, PLA)"]
u = [1.00, 1.566 / 50, 8.9 / 530, 0.654 / 50]
lab = ["1.00  (25 MPa reached: this sets the 4.52 N·m limit)", "0.031  (1.57 of 50 MPa)",
       "0.017  (8.9 of 530 MPa)", "0.013  (0.65 of 50 MPa)"]
col = ["#B03A2E", "#0B5D5B", "#0B5D5B", "#0B5D5B"]

fig, ax = plt.subplots(figsize=(12, 4.8), dpi=200)
y = list(range(len(parts)))[::-1]
ax.barh(y, u, color=col, height=0.55)
for yi, ui, t in zip(y, u, lab):
    ax.text(ui + 0.015, yi, t, va="center", fontsize=12)
ax.axvline(1.0, ls="--", color="#333", lw=1.2)
ax.set_yticks(y)
ax.set_yticklabels(parts, fontsize=12)
ax.set_xlim(0, 1.75)
ax.set_xlabel("Utilisation = peak stress / allowable", fontsize=12)
ax.set_title("Printed PLA cycloidal stage at its 4.52 N·m limit (ideal fit): which part is closest to failing?",
             fontsize=13, loc="left")
for s in ("top", "right"):
    ax.spines[s].set_visible(False)
note = ("ANALYTIC. Contact: EXP-O cycloid generator, Hertz Eq. 2.10, 25 MPa allowable. "
        "Disc body: EXP-Q 2D plane-stress FEA on the real lobe outline.\n"
        "Pin: EXP-Q beam model, 6 mm steel. With print clearance the same contact limit is reached at about 1.1 N·m.")
fig.text(0.01, 0.015, note, fontsize=8.5, color="#555")
fig.tight_layout(rect=(0, 0.08, 1, 1))
fig.savefig("utilisation_at_limit.png")
