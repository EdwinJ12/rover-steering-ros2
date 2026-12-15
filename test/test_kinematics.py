import math

import pytest

from rover_steering.kinematics import (
    SteeringMode,
    compute_wheel_commands,
    six_wheel_layout,
)

WHEELS = six_wheel_layout(axle_spacing=0.30, half_track=0.25)
BY_NAME = {w.name: w for w in WHEELS}


def run(mode, vx=0.0, vy=0.0, wz=0.0, limit=None):
    return {c.name: c for c in compute_wheel_commands(WHEELS, mode, vx, vy, wz, limit)}


def test_straight_line_all_modes_that_allow_it():
    for mode in (SteeringMode.ACKERMANN, SteeringMode.FOUR_WHEEL):
        cmds = run(mode, vx=0.5)
        for c in cmds.values():
            assert c.steer_angle == pytest.approx(0.0)
            assert c.speed == pytest.approx(0.5)


def test_reverse_uses_negative_speed_not_180_degree_steer():
    cmds = run(SteeringMode.FOUR_WHEEL, vx=-0.5)
    for c in cmds.values():
        assert c.steer_angle == pytest.approx(0.0)
        assert c.speed == pytest.approx(-0.5)


def test_stationary_commands_are_zero():
    for mode in SteeringMode:
        for c in run(mode).values():
            assert c.speed == 0.0
            assert c.steer_angle == 0.0


def test_ackermann_rear_wheels_straight_front_steer_toward_turn():
    cmds = run(SteeringMode.ACKERMANN, vx=0.5, wz=0.4)  # left turn
    assert cmds["RL"].steer_angle == pytest.approx(0.0)
    assert cmds["RR"].steer_angle == pytest.approx(0.0)
    assert cmds["FL"].steer_angle > 0
    assert cmds["FR"].steer_angle > 0


def test_ackermann_inner_wheel_steers_more_than_outer():
    cmds = run(SteeringMode.ACKERMANN, vx=0.5, wz=0.4)  # left turn => left is inner
    assert cmds["FL"].steer_angle > cmds["FR"].steer_angle


def test_ackermann_wheel_axes_meet_at_one_point_on_rear_axle():
    cmds = run(SteeringMode.ACKERMANN, vx=0.5, wz=0.4)
    rear_x = min(w.x for w in WHEELS)
    ys = []
    for name in ("FL", "FR"):
        w, a = BY_NAME[name], cmds[name].steer_angle
        t = (w.x - rear_x) / math.sin(a)  # walk along the wheel's axle line to x = rear_x
        ys.append(w.y + t * math.cos(a))
    assert ys[0] == pytest.approx(ys[1])


def test_four_wheel_front_and_rear_counter_steer_middle_straight():
    cmds = run(SteeringMode.FOUR_WHEEL, vx=0.5, wz=0.4)
    for side in ("L", "R"):
        assert cmds["F" + side].steer_angle == pytest.approx(-cmds["R" + side].steer_angle)
        assert cmds["M" + side].steer_angle == pytest.approx(0.0)
    assert cmds["FL"].steer_angle > 0


def test_crab_all_wheels_parallel_at_commanded_heading():
    cmds = run(SteeringMode.CRAB, vx=0.4, vy=0.3)
    heading = math.atan2(0.3, 0.4)
    for c in cmds.values():
        assert c.steer_angle == pytest.approx(heading)
        assert c.speed == pytest.approx(0.5)


def test_crab_ignores_yaw_rate():
    a = run(SteeringMode.CRAB, vx=0.4, vy=0.0, wz=0.0)
    b = run(SteeringMode.CRAB, vx=0.4, vy=0.0, wz=2.0)
    assert a == b


def test_pivot_wheels_are_tangent_to_circle_about_centre():
    cmds = run(SteeringMode.PIVOT, wz=1.0)
    for name, c in cmds.items():
        w = BY_NAME[name]
        vec = (c.speed * math.cos(c.steer_angle), c.speed * math.sin(c.steer_angle))
        assert vec[0] * w.x + vec[1] * w.y == pytest.approx(0.0, abs=1e-9)  # velocity ⟂ radius
        assert math.hypot(*vec) == pytest.approx(math.hypot(w.x, w.y))      # |v| = W * r


def test_pivot_direction_reverses_with_yaw_sign():
    pos = run(SteeringMode.PIVOT, wz=1.0)
    neg = run(SteeringMode.PIVOT, wz=-1.0)
    for name in pos:
        assert neg[name].speed == pytest.approx(-pos[name].speed)
        assert neg[name].steer_angle == pytest.approx(pos[name].steer_angle)


@pytest.mark.parametrize("mode", list(SteeringMode))
@pytest.mark.parametrize("vx,vy,wz", [(0.5, 0.2, 0.6), (-0.3, -0.4, -1.2), (1.0, 0.0, 2.0)])
def test_steer_angle_always_within_plus_minus_90_degrees(mode, vx, vy, wz):
    for c in run(mode, vx, vy, wz).values():
        assert -math.pi / 2 - 1e-9 <= c.steer_angle <= math.pi / 2 + 1e-9


def test_speed_limit_scales_all_wheels_and_preserves_ratios():
    free = run(SteeringMode.FOUR_WHEEL, vx=1.0, wz=2.0)
    limited = run(SteeringMode.FOUR_WHEEL, vx=1.0, wz=2.0, limit=0.5)
    assert max(abs(c.speed) for c in limited.values()) == pytest.approx(0.5)
    peak = max(abs(c.speed) for c in free.values())
    for name in free:
        assert limited[name].speed == pytest.approx(free[name].speed * 0.5 / peak)
        assert limited[name].steer_angle == pytest.approx(free[name].steer_angle)


def test_speed_limit_not_applied_when_not_exceeded():
    free = run(SteeringMode.ACKERMANN, vx=0.2, wz=0.1)
    limited = run(SteeringMode.ACKERMANN, vx=0.2, wz=0.1, limit=5.0)
    assert free == limited


def test_parse_mode_is_case_insensitive_and_rejects_garbage():
    assert SteeringMode.parse(" CRAB ") is SteeringMode.CRAB
    with pytest.raises(ValueError):
        SteeringMode.parse("drift")


def test_layout_rejects_non_positive_dimensions():
    with pytest.raises(ValueError):
        six_wheel_layout(0.0, 0.25)
