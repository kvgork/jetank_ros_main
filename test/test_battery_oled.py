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
    # The thin bar fill (rows 13-15) lives in page 1; a full pack lights more there.
    lit = [sum(bin(b).count('1') for b in f[128:256]) for f in (full, empty)]
    assert lit[0] > lit[1] + 250


def test_render_unknown():
    assert len(oled.render(None, None)) == 512


def _status(fault, servos):
    from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
    st = DiagnosticStatus(name='jetank_servo_bus')
    st.values.append(KeyValue(key='fault', value='true' if fault else 'false'))
    for sid, (age, volts) in servos.items():
        st.values += [KeyValue(key=f'servo{sid}.last_seen_age_s', value=age),
                      KeyValue(key=f'servo{sid}.voltage_v', value=volts)]
    return st


def test_servo_summary_and_line():
    st = _status(False, {1: ('0.020', '6.6'), 2: ('0.030', '6.4'), 3: ('5.000', 'n/a')})
    assert oled.servo_summary(st) == (2, 3, 6.4, False)
    assert oled.servo_line(oled.servo_summary(st)) == 'SERVOS 2/3  6.4 V'
    dead = _status(True, {1: ('1.120', 'n/a'), 2: ('1.120', 'n/a')})
    assert oled.servo_line(oled.servo_summary(dead)) == 'SERVOS 0/2  FAULT'
    assert oled.servo_line(None) == 'SERVOS  no status'
    assert len(oled.render(12.6, 100, oled.servo_summary(st))) == 512


def test_render_charging_label_differs():
    assert oled.render(12.4, 85, charging=True) != oled.render(12.4, 85)


def test_servo_read_packet_and_reply():
    pkt = oled.servo_read_packet(2)
    assert pkt == bytes([0xFF, 0xFF, 2, 4, 2, 56, 8, (~(2 + 4 + 2 + 56 + 8)) & 0xFF])
    body = bytes([2, 10, 0, 1, 215, 0, 0, 0, 0, 43, 18])  # id, len, err, pos..volt=4.3, temp
    reply = b'\xff\xff' + body + bytes([(~sum(body)) & 0xFF])
    assert oled.servo_volts_from_reply(pkt + reply, 2, pkt) == pytest.approx(4.3)
    assert oled.servo_volts_from_reply(pkt, 2, pkt) is None             # echo only
    assert oled.servo_volts_from_reply(reply[:-1] + b'\x00', 2) is None  # bad checksum
    assert oled.servo_line('busy') == 'SERVOS  port busy'
