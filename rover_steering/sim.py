"""Planar kinematic simulation of the rover, closing the loop on the controller.

No ROS dependency. Models the parts that matter for steering:
  * steering joints have a finite slew rate (they cannot snap to a new angle)
  * optional "steer first, then drive": wheel speeds are held at zero until
    every wheel is within ``gate_tol`` of its target angle
  * the body motion is recovered from what the wheels actually do
    (estimate_body_twist), and the pose is integrated from that.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence

from .kinematics import Wheel, WheelCommand, estimate_body_twist


@dataclass(frozen=True)
class StepResult:
    vx: float       # body-frame velocity actually achieved
    vy: float
    wz: float
    scrub: float    # RMS wheel conflict, m/s (0 = no slip)
    gated: bool     # True if drive was held back while wheels were still steering


class RoverSim:
    def __init__(
        self,
        wheels: Sequence[Wheel],
        max_steer_rate: float = 1.5,   # rad/s per steering joint
        steer_first: bool = True,
        gate_tol: float = 0.02,        # rad (~1.1 deg)
    ):
        self.wheels = list(wheels)
        self.max_steer_rate = max_steer_rate
        self.steer_first = steer_first
        self.gate_tol = gate_tol
        self.angles: List[float] = [0.0] * len(self.wheels)
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

    def step(self, commands: Sequence[WheelCommand], dt: float) -> StepResult:
        if len(commands) != len(self.wheels):
            raise ValueError("one command per wheel is required")
        limit = self.max_steer_rate * dt
        for i, c in enumerate(commands):
            err = c.steer_angle - self.angles[i]
            self.angles[i] += max(-limit, min(limit, err))

        worst = max(abs(c.steer_angle - a) for c, a in zip(commands, self.angles))
        gated = self.steer_first and worst > self.gate_tol

        actual = [
            WheelCommand(c.name, a, 0.0 if gated else c.speed)
            for c, a in zip(commands, self.angles)
        ]
        vx, vy, wz, scrub = estimate_body_twist(self.wheels, actual)

        c, s = math.cos(self.theta), math.sin(self.theta)
        self.x += (vx * c - vy * s) * dt
        self.y += (vx * s + vy * c) * dt
        self.theta += wz * dt
        return StepResult(vx, vy, wz, scrub, gated)
