"""python3 scripts/plot_carla_log.py results/carla_log.csv -> results/carla_run.png"""
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

d = np.genfromtxt(sys.argv[1], delimiter=",", names=True)
fig, ax = plt.subplots(1, 3, figsize=(14, 4))
ax[0].plot(d["x"], d["y"]); ax[0].set_aspect("equal"); ax[0].set_title("Driven path")
ax[1].plot(d["t"], d["speed_kmh"]); ax[1].plot(d["t"], d["target_kmh"], "k--"); ax[1].set_title("Speed [km/h]")
ax[2].plot(d["t"], d["cte"]); ax[2].set_title("Cross-track error [m]")
for a in ax: a.grid(alpha=0.3)
fig.tight_layout(); fig.savefig("results/carla_run.png", dpi=150)
print("RMS cross-track error: %.3f m" % np.sqrt(np.mean(d["cte"] ** 2)))
