"""Draw the wheel layout for each steering mode -> docs/steering_modes.svg

Run from the repo root:  python tools/plot_modes.py
"""
import math
import os
import sys

import matplotlib

matplotlib.use("Agg")
matplotlib.rcParams["svg.fonttype"] = "none"
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from rover_steering.kinematics import SteeringMode, compute_wheel_commands, six_wheel_layout  # noqa: E402

WHEELS = six_wheel_layout(0.30, 0.25)
CASES = [
    ("Ackermann (v=0.5, wz=0.6)", SteeringMode.ACKERMANN, dict(vx=0.5, vy=0.0, wz=0.6)),
    ("Four-wheel steer (v=0.5, wz=0.6)", SteeringMode.FOUR_WHEEL, dict(vx=0.5, vy=0.0, wz=0.6)),
    ("Crab (vx=0.4, vy=0.3)", SteeringMode.CRAB, dict(vx=0.4, vy=0.3, wz=0.0)),
    ("Pivot (wz=1.0)", SteeringMode.PIVOT, dict(vx=0.0, vy=0.0, wz=1.0)),
]
LEN, WID = 0.14, 0.05


def wheel_patch(x, y, angle):
    c, s = math.cos(angle), math.sin(angle)
    pts = [(-LEN / 2, -WID / 2), (LEN / 2, -WID / 2), (LEN / 2, WID / 2), (-LEN / 2, WID / 2)]
    return Polygon([(x + px * c - py * s, y + px * s + py * c) for px, py in pts],
                   closed=True, fc="#2b6cb0", ec="black")


fig, axes = plt.subplots(1, 4, figsize=(16, 4.6))
for ax, (title, mode, cmd) in zip(axes, CASES):
    ax.add_patch(Rectangle((-0.22, -0.2), 0.44, 0.4, fc="#e2e8f0", ec="gray"))
    ax.annotate("", xy=(0.2, 0), xytext=(0.0, 0), arrowprops=dict(arrowstyle="->", color="gray"))
    for c, w in zip(compute_wheel_commands(WHEELS, mode, max_wheel_speed=1.0, **cmd), WHEELS):
        ax.add_patch(wheel_patch(w.x, w.y, c.steer_angle))
        d = math.copysign(1.0, c.speed) if c.speed else 0.0
        L = abs(c.speed) * 0.45
        ax.annotate("", xy=(w.x + d * L * math.cos(c.steer_angle), w.y + d * L * math.sin(c.steer_angle)),
                    xytext=(w.x, w.y), arrowprops=dict(arrowstyle="->", color="#c53030", lw=1.6))
        ax.text(w.x, w.y - 0.11, f"{math.degrees(c.steer_angle):.0f}°", ha="center", fontsize=7)
    ax.set_xlim(-0.6, 0.6)
    ax.set_ylim(-0.5, 0.5)
    ax.set_aspect("equal")
    ax.set_title(title, fontsize=10)
    ax.axis("off")
fig.suptitle("Top view, front = right. Blue = wheel heading, red arrow = rolling velocity", fontsize=10)
os.makedirs("docs", exist_ok=True)
fig.savefig("docs/steering_modes.svg", bbox_inches="tight")
print("wrote docs/steering_modes.svg")
