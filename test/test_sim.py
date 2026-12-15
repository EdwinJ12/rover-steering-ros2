import math

import pytest

from rover_steering.kinematics import (
    SteeringMode,
    compute_wheel_commands,
    estimate_body_twist,
    six_wheel_layout,
)
from rover_steering.sim import RoverSim

WHEELS = six_wheel_layout(0.30, 0.25)
DT = 0.01


def cmds(mode, vx=0.0, vy=0.0, wz=0.0):
    return compute_wheel_commands(WHEELS, mode, vx, vy, wz)


@pytest.mark.parametrize(
    "mode,vx,vy,wz",
    [
        (SteeringMode.ACKERMANN, 0.5, 0.0, 0.4),
        (SteeringMode.FOUR_WHEEL, 0.5, 0.0, -0.7),
        (SteeringMode.CRAB, 0.4, 0.3, 0.0),
        (SteeringMode.PIVOT, 0.0, 0.0, 1.1),
    ],
)
def test_forward_then_inverse_kinematics_round_trip(mode, vx, vy, wz):
    """Wheel commands -> body twist recovers the intended twist with zero scrub."""
    from rover_steering.kinematics import body_twist

    expected = body_twist(mode, vx, vy, wz, min(w.x for w in WHEELS))
    Vx, Vy, W, scrub = estimate_body_twist(WHEELS, cmds(mode, vx, vy, wz))
    assert (Vx, Vy, W) == pytest.approx(expected, abs=1e-9)
    assert scrub == pytest.approx(0.0, abs=1e-9)


def test_inconsistent_wheels_produce_scrub():
    c = cmds(SteeringMode.FOUR_WHEEL, 0.5, 0.0, 0.5)
    bad = [c[0].__class__(c[0].name, -c[0].steer_angle, c[0].speed)] + list(c[1:])
    assert estimate_body_twist(WHEELS, bad)[3] > 0.01


def settle(sim, command, seconds=3.0):
    for _ in range(int(seconds / DT)):
        sim.step(command, DT)


def test_straight_drive_covers_expected_distance():
    sim = RoverSim(WHEELS)
    command = cmds(SteeringMode.ACKERMANN, 0.5)
    for _ in range(int(4.0 / DT)):
        sim.step(command, DT)
    assert sim.x == pytest.approx(2.0, abs=1e-6)
    assert sim.y == pytest.approx(0.0, abs=1e-6)
    assert sim.theta == pytest.approx(0.0, abs=1e-9)


def test_pivot_rotates_in_place():
    sim = RoverSim(WHEELS)
    command = cmds(SteeringMode.PIVOT, wz=1.0)
    settle(sim, command, 1.0)  # let the wheels steer round first
    x0, y0, th0 = sim.x, sim.y, sim.theta
    for _ in range(int(2.0 / DT)):
        sim.step(command, DT)
    assert sim.theta - th0 == pytest.approx(2.0, abs=1e-6)
    assert math.hypot(sim.x - x0, sim.y - y0) < 1e-6


def test_crab_moves_diagonally_without_turning():
    sim = RoverSim(WHEELS)
    command = cmds(SteeringMode.CRAB, 0.4, 0.3)
    settle(sim, command, 1.0)
    x0, y0 = sim.x, sim.y
    for _ in range(int(2.0 / DT)):
        sim.step(command, DT)
    assert sim.x - x0 == pytest.approx(0.8, abs=1e-6)
    assert sim.y - y0 == pytest.approx(0.6, abs=1e-6)
    assert sim.theta == pytest.approx(0.0, abs=1e-9)


def test_steer_first_gate_holds_drive_until_wheels_aligned():
    sim = RoverSim(WHEELS, steer_first=True)
    command = cmds(SteeringMode.CRAB, 0.4, 0.3)  # needs 37 deg on every wheel
    first = sim.step(command, DT)
    assert first.gated and first.vx == 0.0
    assert sim.x == 0.0 and sim.y == 0.0


def test_steer_first_keeps_scrub_low_but_driving_while_steering_does_not():
    command = cmds(SteeringMode.FOUR_WHEEL, 0.5, 0.0, 0.8)

    def worst_scrub(steer_first):
        sim = RoverSim(WHEELS, steer_first=steer_first)
        return max(sim.step(command, DT).scrub for _ in range(int(3.0 / DT)))

    assert worst_scrub(True) < 0.01
    assert worst_scrub(False) > 0.05


def test_step_rejects_wrong_command_count():
    with pytest.raises(ValueError):
        RoverSim(WHEELS).step(cmds(SteeringMode.CRAB, 0.1, 0.1)[:3], DT)
