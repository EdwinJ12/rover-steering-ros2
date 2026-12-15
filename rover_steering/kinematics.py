"""Wheel-level kinematics for a six-wheel, all-wheel-independent-steering rover.

This module has NO ROS dependency, so it can be unit tested anywhere.

Frame convention (ROS REP-103): x forward, y left, rotation positive
counter-clockwise (left turn). Wheel positions are given relative to the
body origin.

Core idea
---------
A rigid body with twist (Vx, Vy, W) at its origin moves the point at
(x, y) with velocity::

    vx_i = Vx - W * y
    vy_i = Vy + W * x

Each wheel must roll along that velocity vector to avoid scrubbing, so::

    steer angle = atan2(vy_i, vx_i)
    wheel speed = hypot(vx_i, vy_i)

The four steering modes differ only in how the operator command
(vx, vy, wz) is turned into a body twist, i.e. where the instantaneous
centre of rotation (ICR) is placed.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from typing import List, Optional, Sequence, Tuple

EPS = 1e-9
HALF_PI = math.pi / 2.0


class SteeringMode(str, Enum):
    ACKERMANN = "ackermann"    # ICR on the rear axle line
    FOUR_WHEEL = "four_wheel"  # ICR on the middle axle line, front/rear counter-steer
    CRAB = "crab"              # all wheels parallel, translate at an angle
    PIVOT = "pivot"            # spin about the body centre

    @classmethod
    def parse(cls, value: str) -> "SteeringMode":
        try:
            return cls(value.strip().lower())
        except ValueError:
            valid = ", ".join(m.value for m in cls)
            raise ValueError(
                f"unknown steering mode {value!r}; valid modes: {valid}"
            ) from None


@dataclass(frozen=True)
class Wheel:
    name: str
    x: float  # metres, forward of body origin
    y: float  # metres, left of body origin


@dataclass(frozen=True)
class WheelCommand:
    name: str
    steer_angle: float  # radians, within [-pi/2, pi/2]
    speed: float        # m/s along the wheel heading; negative = rolling backwards


def six_wheel_layout(axle_spacing: float, half_track: float) -> List[Wheel]:
    """Front / middle / rear axles, left and right.

    Order is FL, ML, RL, FR, MR, RR. Middle axle sits at the body origin.
    """
    if axle_spacing <= 0 or half_track <= 0:
        raise ValueError("axle_spacing and half_track must be positive")
    return [
        Wheel("FL", axle_spacing, half_track),
        Wheel("ML", 0.0, half_track),
        Wheel("RL", -axle_spacing, half_track),
        Wheel("FR", axle_spacing, -half_track),
        Wheel("MR", 0.0, -half_track),
        Wheel("RR", -axle_spacing, -half_track),
    ]


def body_twist(
    mode: SteeringMode, vx: float, vy: float, wz: float, rear_axle_x: float
) -> Tuple[float, float, float]:
    """Map the operator command to a body twist (Vx, Vy, W) for the given mode.

    vx: forward speed (m/s), vy: sideways speed (m/s, crab mode only),
    wz: yaw rate (rad/s, ignored in crab mode).
    """
    if mode is SteeringMode.ACKERMANN:
        # Zero velocity at the rear axle line (x = rear_axle_x) => rear wheels stay straight.
        return vx, -wz * rear_axle_x, wz
    if mode is SteeringMode.FOUR_WHEEL:
        # Zero velocity on the middle axle line => front and rear counter-steer.
        return vx, 0.0, wz
    if mode is SteeringMode.CRAB:
        return vx, vy, 0.0
    if mode is SteeringMode.PIVOT:
        return 0.0, 0.0, wz
    raise ValueError(f"unhandled mode {mode!r}")


def compute_wheel_commands(
    wheels: Sequence[Wheel],
    mode: SteeringMode,
    vx: float,
    vy: float,
    wz: float,
    max_wheel_speed: Optional[float] = None,
) -> List[WheelCommand]:
    """Steering angle and rolling speed for every wheel.

    * Steering angles are folded into [-pi/2, pi/2]; if a wheel would need to
      point backwards it is steered the short way round and rolled in reverse.
    * If any wheel would exceed ``max_wheel_speed`` all speeds are scaled by
      the same factor, so the motion shape (ICR location) is preserved.
    * A wheel with ~zero velocity keeps a steer angle of 0.
    """
    if not wheels:
        raise ValueError("wheels must not be empty")
    rear_axle_x = min(w.x for w in wheels)
    Vx, Vy, W = body_twist(mode, vx, vy, wz, rear_axle_x)

    commands: List[WheelCommand] = []
    for w in wheels:
        wvx = Vx - W * w.y
        wvy = Vy + W * w.x
        speed = math.hypot(wvx, wvy)
        if speed < EPS:
            commands.append(WheelCommand(w.name, 0.0, 0.0))
            continue
        angle = math.atan2(wvy, wvx)
        if angle > HALF_PI + EPS:
            angle -= math.pi
            speed = -speed
        elif angle < -HALF_PI - EPS:
            angle += math.pi
            speed = -speed
        commands.append(WheelCommand(w.name, angle, speed))

    if max_wheel_speed is not None:
        if max_wheel_speed <= 0:
            raise ValueError("max_wheel_speed must be positive")
        peak = max(abs(c.speed) for c in commands)
        if peak > max_wheel_speed:
            k = max_wheel_speed / peak
            commands = [WheelCommand(c.name, c.steer_angle, c.speed * k) for c in commands]
    return commands


def estimate_body_twist(
    wheels: Sequence[Wheel], commands: Sequence[WheelCommand]
) -> Tuple[float, float, float, float]:
    """Inverse kinematics: what motion do the wheels actually produce?

    Least-squares fit of a rigid-body twist (Vx, Vy, W) to the wheel velocity
    vectors. Returns (Vx, Vy, W, scrub) where ``scrub`` is the RMS residual in
    m/s: how much the wheels fight each other. 0 means a perfect no-slip fit.
    """
    n = len(wheels)
    if n == 0 or n != len(commands):
        raise ValueError("wheels and commands must be non-empty and the same length")
    mx = [c.speed * math.cos(c.steer_angle) for c in commands]
    my = [c.speed * math.sin(c.steer_angle) for c in commands]
    xb = sum(w.x for w in wheels) / n
    yb = sum(w.y for w in wheels) / n
    mxb = sum(mx) / n
    myb = sum(my) / n
    denom = sum((w.x - xb) ** 2 + (w.y - yb) ** 2 for w in wheels)
    if denom < EPS:
        raise ValueError("wheel layout is degenerate")
    W = sum(
        (my[i] - myb) * (wheels[i].x - xb) - (mx[i] - mxb) * (wheels[i].y - yb)
        for i in range(n)
    ) / denom
    Vx = mxb + W * yb
    Vy = myb - W * xb
    sq = sum(
        (mx[i] - (Vx - W * wheels[i].y)) ** 2 + (my[i] - (Vy + W * wheels[i].x)) ** 2
        for i in range(n)
    )
    return Vx, Vy, W, math.sqrt(sq / n)
