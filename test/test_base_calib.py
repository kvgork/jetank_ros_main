"""Hardware-free tests for tools/base_calib.py (pure helpers only)."""
import importlib.util
import math
from pathlib import Path

import pytest

_PATH = Path(__file__).resolve().parents[1] / 'tools' / 'base_calib.py'
_spec = importlib.util.spec_from_file_location('base_calib', _PATH)
bc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(bc)

P = {'max_linear_velocity': 1.0, 'max_angular_velocity': 12.0, 'track_width': 0.11,
     'duty_intercept_straight': 0.3, 'duty_intercept_spin': 0.5, 'max_duty': 0.8}


def forward_duty(v, max_lin, intercept):
    """Mirror the C++ duty map formula, without alpha or the max_duty cap."""
    return intercept + (1.0 - intercept) * abs(v) / max_lin


def test_straight_cmd_inverts_duty_map():
    for d in bc.STRAIGHT_DUTIES:
        v = bc.straight_cmd(d, P)
        assert forward_duty(v, 1.0, 0.3) == pytest.approx(d)


def test_spin_cmd_inverts_duty_map():
    for d in bc.SPIN_DUTIES:
        w = bc.spin_cmd(d, P)
        assert forward_duty(w * 0.11 / 2, 1.0, 0.5) == pytest.approx(d)


def test_fit_line_exact():
    a, b = bc.fit_line([0, 1, 2], [1, 3, 5])
    assert (a, b) == (pytest.approx(2.0), pytest.approx(1.0))


def test_fit_line_needs_two_distinct_points():
    with pytest.raises(ValueError):
        bc.fit_line([1], [1])
    with pytest.raises(ValueError):
        bc.fit_line([1, 1], [1, 2])


def test_step_speed_ignores_acceleration():
    # 0.3 s of acceleration, then 0.1 m/s
    samples = [(t / 10, 0.5 + (0.0 if t < 3 else 0.1 * (t - 3) / 10)) for t in range(31)]
    assert bc.step_speed(samples) == pytest.approx(0.1)


def test_step_rate_mean_of_tail():
    samples = [(t / 10, 0.0 if t < 10 else 2.0) for t in range(30)]
    assert bc.step_rate(samples) == pytest.approx(2.0)


def test_rear_range_wraps_around_zero():
    inc = math.radians(1.0)
    ranges = [5.0] * 360
    for i in list(range(0, 11)) + list(range(350, 360)):
        ranges[i] = 0.5  # beams around laser angle 0 (= straight back)
    assert bc.rear_range(ranges, 0.0, inc) == pytest.approx(0.5)


def test_rear_range_drops_bad_beams():
    inc = math.radians(1.0)
    ranges = [float('nan')] * 360
    ranges[0] = 0.1   # below 0.15
    ranges[1] = float('inf')
    assert bc.rear_range(ranges, 0.0, inc) is None


def test_front_min_ignores_side_wall():
    inc = math.radians(1.0)
    ranges = [5.0] * 360
    for k in range(20, 61):  # wall parallel on the right, 0.35 m to the side
        ranges[180 - k] = 0.35 / math.sin(math.radians(k))
    assert bc.front_min(ranges, 0.0, inc) > 1.0


def test_front_min_ignores_arm_base():
    inc = math.radians(1.0)
    ranges = [5.0] * 360
    ranges[180] = 0.1   # arm base, ignored
    ranges[190] = 0.8
    assert bc.front_min(ranges, 0.0, inc) == pytest.approx(0.8 * math.cos(math.radians(10)))


def test_yaw_rate_about_up_vector():
    up = (0.0, -1.0, 0.0)
    assert bc.yaw_rate((0.0, -0.5, 0.0), (0.0, 0.02, 0.0), up) == pytest.approx(0.52)


def test_fit_recovers_synthetic_robot():
    # real robot: v = 0.3 * (d - 0.25), w = 4.0 * (d - 0.45)
    st = [(d, 0.3 * (d - 0.25)) for d in bc.STRAIGHT_DUTIES]
    sp = [(d, 4.0 * (d - 0.45)) for d in bc.SPIN_DUTIES]
    fit = bc.fit_params(st, sp, P)
    y = fit['yaml']
    assert y['duty_intercept_straight'] == pytest.approx(0.25, abs=1e-3)
    assert y['duty_intercept_spin'] == pytest.approx(0.45, abs=1e-3)
    assert y['max_linear_velocity'] == pytest.approx(0.3 * 0.75, abs=1e-3)
    assert y['odom_linear_scale'] == 1.0
    # with the new values, a command maps to a duty that gives that real output
    v_cmd = 0.1
    d = forward_duty(v_cmd, y['max_linear_velocity'], y['duty_intercept_straight'])
    assert 0.3 * (d - 0.25) == pytest.approx(v_cmd, rel=0.01)
    w_cmd = 1.0
    d = forward_duty(w_cmd * y['track_width'] / 2, y['max_linear_velocity'],
                     y['duty_intercept_spin'])
    assert 4.0 * (d - 0.45) == pytest.approx(w_cmd, rel=0.01)


def test_fit_drops_stalled_steps():
    st = [(0.45, 0.0), (0.6, 0.105), (0.75, 0.15)]
    sp = [(0.6, None), (0.7, 1.0), (0.8, 1.4)]
    fit = bc.fit_params(st, sp, P)
    assert fit['points']['straight'] == [(0.6, 0.105), (0.75, 0.15)]


def test_fit_refuses_too_few_moving_steps():
    with pytest.raises(ValueError, match='straight'):
        bc.fit_params([(0.45, 0.0), (0.6, 0.0), (0.75, 0.05)],
                      [(0.6, 1.0), (0.7, 2.0)], P)


def test_load_params_reads_live_yaml():
    p = bc.load_params()
    assert set(P) <= set(p)
    assert 0.0 < p['max_duty'] <= 1.0


def test_yaml_block_lists_keys():
    st = [(d, 0.3 * (d - 0.25)) for d in bc.STRAIGHT_DUTIES]
    sp = [(d, 4.0 * (d - 0.45)) for d in bc.SPIN_DUTIES]
    block = bc.yaml_block(bc.fit_params(st, sp, P))
    assert 'odom_linear_scale: 1.0' in block
    assert block.count('\n') == 5


def test_confirm_refuses_without_tty(monkeypatch):
    monkeypatch.setattr(bc.sys.stdin, 'isatty', lambda: False)
    assert bc.confirm('x') is False


def test_verify_cmds_stay_below_top():
    p = dict(P, max_linear_velocity=0.062, duty_intercept_straight=0.046,
             max_angular_velocity=0.392)
    v, w = bc.verify_cmds(p)
    assert v == pytest.approx(0.8 * 0.062 * (0.8 - 0.046) / (1 - 0.046))
    assert w == pytest.approx(0.8 * 0.392)
