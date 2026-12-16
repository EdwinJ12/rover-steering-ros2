"""Scripted drive through all four modes -> docs/simulation.svg

Run from the repo root:  python tools/simulate.py
Compares 'steer first, then drive' against driving while the wheels are still turning.
"""
import os
import sys

import matplotlib

matplotlib.use("Agg")
matplotlib.rcParams["svg.fonttype"] = "none"
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from rover_steering.kinematics import SteeringMode as M, compute_wheel_commands, six_wheel_layout  # noqa: E402
from rover_steering.sim import RoverSim  # noqa: E402

WHEELS = six_wheel_layout(0.30, 0.25)
DT = 0.02
# (mode, vx, vy, wz, seconds)
SCRIPT = [
    (M.ACKERMANN, 0.5, 0.0, 0.0, 3.0),
    (M.ACKERMANN, 0.5, 0.0, 0.5, 4.0),
    (M.FOUR_WHEEL, 0.5, 0.0, -0.8, 4.0),
    (M.CRAB, 0.4, 0.3, 0.0, 3.0),
    (M.PIVOT, 0.0, 0.0, 1.0, 2.5),
]
COLORS = {M.ACKERMANN: "#2b6cb0", M.FOUR_WHEEL: "#2f855a", M.CRAB: "#c05621", M.PIVOT: "#805ad5"}


def run(steer_first):
    sim = RoverSim(WHEELS, steer_first=steer_first)
    path, scrub, t = [], [], 0.0
    for mode, vx, vy, wz, secs in SCRIPT:
        command = compute_wheel_commands(WHEELS, mode, vx, vy, wz, max_wheel_speed=1.0)
        for _ in range(int(secs / DT)):
            r = sim.step(command, DT)
            path.append((sim.x, sim.y, mode))
            scrub.append((t, r.scrub))
            t += DT
    return path, scrub


path, scrub_gated = run(True)
_, scrub_free = run(False)

fig, (a, b) = plt.subplots(1, 2, figsize=(13, 5))
for mode in COLORS:
    pts = [(x, y) for x, y, m in path if m is mode]
    pts = pts[:: max(1, len(pts) // 60)] + pts[-1:]  # thin the path: keeps the SVG small
    if len(set(pts)) == 1:
        a.plot(*pts[0], "o", ms=7, color=COLORS[mode], label=mode.value)
    else:
        a.plot(*zip(*pts), "-", lw=2.5, color=COLORS[mode], label=mode.value)
a.set_aspect("equal")
a.set_title("Rover path (top view, start at origin)")
a.set_xlabel("x (m)")
a.set_ylabel("y (m)")
a.legend()
a.grid(alpha=0.3)

peak_gated = max(s for _, s in scrub_gated)
peak_free = max(s for _, s in scrub_free)
scrub_free = scrub_free[::3]
scrub_gated = scrub_gated[::3]
b.plot(*zip(*scrub_free), color="#c53030", lw=1, label="drive while steering")
b.plot(*zip(*scrub_gated), color="#2f855a", lw=1.6, label="steer first, then drive")
b.set_title("Wheel scrub (RMS wheel conflict)")
b.set_xlabel("time (s)")
b.set_ylabel("m/s")
b.legend()
b.grid(alpha=0.3)

os.makedirs("docs", exist_ok=True)
fig.savefig("docs/simulation.svg", bbox_inches="tight")
print(f"peak scrub  steer-first: {peak_gated:.4f} m/s")
print(f"peak scrub  free:        {peak_free:.4f} m/s")
print("wrote docs/simulation.svg")
