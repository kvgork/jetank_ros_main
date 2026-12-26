"""Pure-helper tests for tools/robot_check.py (no ROS, no hardware)."""

import importlib.util
from pathlib import Path

import pytest

_PATH = Path(__file__).resolve().parents[1] / 'tools' / 'robot_check.py'
_SPEC = importlib.util.spec_from_file_location('robot_check', _PATH)
rc = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(rc)


def _snap(left, right, ldir='fwd', rdir='fwd'):
    snap = {'left_pwm': left, 'right_pwm': right}
    for side, d in (('left', ldir), ('right', rdir)):
        snap[f'{side}_fwd'] = 1.0 if d == 'fwd' else 0.0
        snap[f'{side}_rev'] = 1.0 if d == 'rev' else 0.0
    return snap


def test_load_params_real_file():
    p = rc.load_motor_params()
    assert p['track_width'] > 0 and p['max_linear_velocity'] > 0
    assert 0 < p['max_duty'] <= 1


def test_load_params_missing_file_gives_defaults(tmp_path):
    assert rc.load_motor_params(tmp_path / 'nope.yaml') == rc.MOTOR_DEFAULTS


def test_load_params_custom(tmp_path):
    f = tmp_path / 'm.yaml'
    f.write_text('robot_controller:\n  ros__parameters:\n    track_width: 0.2\n'
                 '    max_linear_velocity: 0.5\n    max_duty: 0.8\n')
    p = rc.load_motor_params(f)
    assert p['track_width'] == 0.2 and p['max_linear_velocity'] == 0.5
    assert p['max_duty'] == 0.8 and p['max_angular_velocity'] == 2.0


def test_expected_odom_clamps_to_max_speed():
    p = dict(rc.MOTOR_DEFAULTS, max_linear_velocity=0.3, max_angular_velocity=1.0)
    assert rc.expected_odom(0.4, 0.0, 1.5, p) == (pytest.approx(0.225), 0.0)
    assert rc.expected_odom(0.0, -2.0, 1.5, p) == (0.0, 0.75)


def test_compare_driver_match_and_one_lsb():
    applied = [0.8, 0.5, -0.5, 0.0, 0.0]
    byte = int(255 * 0.5)
    ok = _snap(byte * 16 / 4096, byte * 16 / 4096 + 16 / 4096, 'fwd', 'rev')
    assert rc.compare_driver(ok, applied) == []


def test_compare_driver_flags_pwm_and_direction():
    applied = [0.8, 0.5, -0.5, 0.0, 0.0]
    bad = _snap(0.9, 0.49, 'rev', 'rev')
    problems = rc.compare_driver(bad, applied)
    assert any('left direction' in x for x in problems)
    assert any('left PWM' in x for x in problems)


def test_compare_driver_zero_is_off():
    assert rc.compare_driver(_snap(0.0, 0.0, 'off', 'off'), [0, 0, 0, 0, 0]) == []


def test_pick_and_steady_applied():
    s = [[0.1, 1, 1, 0, 1], [0.5, 0.4, 0.4, 0, 0], [1.0, 0.3, 0.3, 0, 0]]
    assert rc.pick_applied(s, 0.8) == s[1]
    assert rc.steady_applied(s) == s[2]
    assert rc.pick_applied([], 0.8) is None and rc.steady_applied([]) is None


def _rot(roll, pitch, yaw):
    """R(base <- imu) for URDF rpy (fixed-axis X, Y, Z)."""
    import math
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def _sensor(rot, f_base):
    """Return the accelerometer reading (imu axes) for a specific force in base axes."""
    return [sum(rot[r][c] * f_base[r] for r in range(3)) for c in range(3)]


@pytest.mark.parametrize('rpy', [(0, 0, 0), (-1.5708, 0, 0), (1.5708, 0, 1.5708),
                                 (0.3, -0.2, 2.5)])
def test_imu_mount_rpy_round_trip(rpy):
    import math
    rot = _rot(*rpy)
    tilt = math.radians(25)
    rest = _sensor(rot, (0, 0, 9.81))
    lifted = _sensor(rot, (9.81 * math.sin(tilt), 0, 9.81 * math.cos(tilt)))
    got = rc.imu_mount_rpy(rest, lifted)
    assert sum(_rot(*got), []) == pytest.approx(sum(rot, []), abs=1e-6)


def test_imu_mount_rpy_rejects_small_tilt():
    assert rc.imu_mount_rpy((0, 0, 9.81), (0.5, 0, 9.8)) is None


def test_vec_angle_deg():
    assert rc.vec_angle_deg((0, 0, 1), (0, 0, 5)) == pytest.approx(0)
    assert rc.vec_angle_deg((0, -9.8, 0), (0, 0, 1)) == pytest.approx(90)
