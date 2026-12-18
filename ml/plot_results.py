"""Draws training_curve.png from results.json."""
import json, os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

here = os.path.dirname(os.path.abspath(__file__))
r = json.load(open(os.path.join(here, "results.json")))
plt.style.use("dark_background")
fig, (a, b) = plt.subplots(1, 2, figsize=(10, 4.6), facecolor="#0a1424", gridspec_kw={"width_ratios": [1.4, 1]})
rounds = [h["round"] for h in r["history"]]
a.plot(rounds, [100 * h["validation_success"] for h in r["history"]], color="#00d8f0", marker="o", linewidth=2)
a.set(title="Learning: flights completed after each round", xlabel="DAgger round", ylabel="Validation flights completed (%)", ylim=(50, 100), xticks=rounds)
names = [("straight_line", "Straight line", "#5f7f99"), ("neural", "Neural pilot", "#00d8f0")]
bars = b.barh([n for _, n, _ in names], [100 * r[k]["success"] for k, _, _ in names], color=[c for _, _, c in names], height=.5)
b.bar_label(bars, fmt="%.1f%%", padding=4)
b.set(title=f"{r['test_flights']} unseen test flights completed", xlim=(0, 115), xticks=[0, 25, 50, 75, 100])
for ax in (a, b):
    ax.set_facecolor("#0a1424")
    ax.spines[["top", "right"]].set_visible(False)
    ax.grid(axis="y" if ax is a else "x", color="#1d3a57", linewidth=.7); ax.set_axisbelow(True)
fig.tight_layout()
fig.savefig(os.path.join(here, "training_curve.png"), dpi=150)
