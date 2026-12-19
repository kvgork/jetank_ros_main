"""Tests for the battery OLED helpers (no I2C, no ROS spin)."""

import pytest

oled = pytest.importorskip('jetank_ros_main.battery_oled')


def test_percent_from_voltage():
    assert oled.percent_from_voltage(12.6) == 100
    assert oled.percent_from_voltage(13.0) == 100
    assert oled.percent_from_voltage(9.9) == 0
    assert oled.percent_from_voltage(11.4) == 45      # 3.80 V per cell
    assert 75 < oled.percent_from_voltage(12.15) < 87  # between 4.00 and 4.10
    assert oled.percent_from_voltage(float('nan')) is None
    assert oled.percent_from_voltage(None) is None


def test_render_frame_size_and_bar():
    full = oled.render(12.6, 100)
    empty = oled.render(9.9, 0)
    assert len(full) == len(empty) == 128 * 32 // 8
    # The bar fill lives in pages 2-3; a full pack lights far more pixels there.
    lit = [sum(bin(b).count('1') for b in f[256:]) for f in (full, empty)]
    assert lit[0] > lit[1] + 500


def test_render_unknown():
    assert len(oled.render(None, None)) == 512
