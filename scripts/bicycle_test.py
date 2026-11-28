"""
Offline check of the PID + Pure Pursuit controllers on a kinematic bicycle
model (no CARLA needed). Path: a straight, a 90-degree bend and an S-curve.

    python3 scripts/bicycle_test.py   ->  results/bicycle_test.png
"""
import math
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from controllers import PID, PurePursuit

HERE = os.path.dirname(os.path.abspath(__file__))


def make_path():
    pts = [(x, 0.0) for x in np.arange(0, 40, 1.0)]
    for a in np.linspace(-math.pi / 2, 0, 30):              # 90 deg bend, R = 20 m
        pts.append((40 + 20 * math.cos(a), 20 + 20 * math.sin(a)))
    for s in np.arange(1, 80, 1.0):                         # S-curve going north
        pts.append((60 + 6 * math.sin(s / 12.0), 20 + s))
    return pts


def run(target_kmh=30.0, dt=0.05):
    path = make_path()
    L = 2.9
    x, y, yaw, v = 0.0, 2.0, 0.0, 0.0                       # start 2 m off the path
    pid, pp = PID(0.8, 0.1, 0.05), PurePursuit(wheelbase=L)
    log, idx = [], 0
    for k in range(4000):
        target = target_kmh / 3.6
        acc_cmd = pid.step(target - v, dt)                  # -1..1 -> throttle / brake
        accel = 3.0 * acc_cmd if acc_cmd > 0 else 6.0 * acc_cmd
        steer, idx, cte = pp.steer(path, x, y, yaw, v, idx)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += v / L * math.tan(steer) * dt
        v = max(0.0, v + accel * dt)
        log.append((k * dt, x, y, v * 3.6, cte, math.degrees(steer)))
        if idx >= len(path) - 3:
            break
    return np.array(path), np.array(log)


if __name__ == "__main__":
    path, log = run()
    fig, ax = plt.subplots(1, 3, figsize=(14, 4))
    ax[0].plot(path[:, 0], path[:, 1], "k--", label="path")
    ax[0].plot(log[:, 1], log[:, 2], label="vehicle"); ax[0].set_aspect("equal")
    ax[0].legend(); ax[0].set_title("Path tracking")
    ax[1].plot(log[:, 0], log[:, 3]); ax[1].axhline(30, ls="--", c="k")
    ax[1].set_title("Speed [km/h] (PID)"); ax[1].set_xlabel("t [s]")
    ax[2].plot(log[:, 0], log[:, 4]); ax[2].set_title("Cross-track error [m]"); ax[2].set_xlabel("t [s]")
    for a in ax: a.grid(alpha=0.3)
    fig.tight_layout()
    os.makedirs(os.path.join(HERE, "..", "results"), exist_ok=True)
    out = os.path.join(HERE, "..", "results", "bicycle_test.png")
    fig.savefig(out, dpi=150)
    after = log[log[:, 0] > 10]
    print(f"reached end in {log[-1, 0]:.1f} s | max |CTE| after 10 s: {np.max(np.abs(after[:, 4])):.2f} m | "
          f"RMS CTE after 10 s: {np.sqrt(np.mean(after[:, 4] ** 2)):.2f} m | "
          f"mean speed after 10 s: {np.mean(after[:, 3]):.1f} km/h")
    print("saved", out)
