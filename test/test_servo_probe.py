"""Hardware-free tests for tools/servo_probe.py (pure helpers and a fake serial port)."""
import importlib.util
from pathlib import Path

import pytest

_PATH = Path(__file__).resolve().parents[1] / 'tools' / 'servo_probe.py'
_spec = importlib.util.spec_from_file_location('servo_probe', _PATH)
sp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sp)


def status(sid, err=0, params=b''):
    """Build a servo status reply."""
    body = bytes([sid, len(params) + 2, err]) + params
    return b'\xff\xff' + body + bytes([(~sum(body)) & 0xFF])


class FakePort:
    """Answers one canned reply per write, optionally preceded by the echo."""

    def __init__(self, reply, echo):
        self.reply, self.echo, self.sent, self.rx = reply, echo, [], b''

    def reset_input_buffer(self):
        self.rx = b''

    def write(self, data):
        self.sent.append(data)
        self.rx = (data if self.echo else b'') + self.reply

    def flush(self):
        pass

    def read(self, _n):
        return self.rx


def test_build_ping_packet():
    assert sp.build_packet(1, sp.PING) == bytes([0xFF, 0xFF, 1, 2, 1, 0xFB])


def test_build_read_packet_checksum():
    pkt = sp.build_packet(4, sp.READ, bytes([56, 8]))
    assert pkt[:5] == bytes([0xFF, 0xFF, 4, 4, 2])
    assert pkt[-1] == (~(4 + 4 + 2 + 56 + 8)) & 0xFF


@pytest.mark.parametrize('echo', [True, False])
def test_parse_reply_with_and_without_echo(echo):
    sent = sp.build_packet(3, sp.PING)
    rx = (sent if echo else b'') + status(3, err=0x20)
    assert sp.parse_reply(rx, 3, sent) == sp.Reply(0x20, b'')


def test_parse_reply_with_params():
    sent = sp.build_packet(2, sp.READ, bytes([56, 2]))
    r = sp.parse_reply(sent + status(2, 0, bytes([0x01, 0xF4])), 2, sent)
    assert r.params == b'\x01\xf4' and sp.be16(*r.params) == 500


def test_parse_reply_rejects_bad_checksum_wrong_id_and_garbage():
    good = status(2, 0, b'\x01')
    bad = good[:-1] + bytes([good[-1] ^ 0xFF])
    assert sp.parse_reply(bad, 2) is None
    assert sp.parse_reply(good, 3) is None
    assert sp.parse_reply(b'', 2) is None
    assert sp.parse_reply(good[:4], 2) is None
    assert sp.parse_reply(b'\x00\x01\x02', 2) is None


def test_decode_load_sign_magnitude():
    assert sp.decode_load(0) == 0
    assert sp.decode_load(123) == 123
    assert sp.decode_load(0x400 | 123) == -123
    assert sp.decode_load(0x400) == 0


def test_parse_block():
    blk = bytes([0x01, 0xF4, 0, 5, 0x04, 0x0A, 65, 31])
    assert sp.parse_block(blk) == {'pos': 500, 'speed': 5, 'load': -10, 'volt': 6.5, 'temp': 31}
    assert sp.parse_block(b'\x00' * 7) is None


def test_ina219_conversions():
    assert sp.ina_bus_volts(3140 << 3) == pytest.approx(12.56)
    assert sp.ina_shunt_mv(500) == pytest.approx(5.0)
    assert sp.ina_shunt_mv(0xFFFF) == pytest.approx(-0.01)


def test_clamp_and_stall_target_bounds():
    assert sp.clamp(-5) == 0 and sp.clamp(2000) == 1023
    assert sp.stall_target(100, -1, 5) == 95
    assert sp.stall_target(100, -1, 500) == 80          # never more than 20 beyond the stop
    assert sp.stall_target(100, 1, 500) == 120
    assert sp.stall_target(3, -1, 20) == 0               # never outside 0..1023
    assert sp.stall_target(1020, 1, 20) == 1023


def test_creep_goal_rate_and_lead():
    assert sp.creep_goal(500, 500, 0.1, -1) == 495       # 5 ticks in 100 ms
    assert sp.creep_goal(500, 500, 5.0, -1) == 500 - sp.CREEP_LEAD
    assert sp.creep_goal(500, 500, 5.0, 1) == 500 + sp.CREEP_LEAD
    assert sp.creep_goal(2, 2, 5.0, -1) == 0


def test_find_stop_after_motion():
    samples = [(0.0, 500), (0.1, 495), (0.2, 490), (0.3, 486), (0.4, 486),
               (0.5, 486), (0.6, 486), (0.7, 486)]
    assert sp.find_stop(samples) == 486


def test_find_stop_not_declared_while_moving_or_too_short():
    assert sp.find_stop([(i * 0.1, 500 - i) for i in range(20)]) is None
    assert sp.find_stop([(0.0, 486), (0.1, 486), (0.2, 486)]) is None   # 0.2 s < 0.3 s
    assert sp.find_stop([(0.0, 486), (0.3, 486)]) == 486


def test_find_stop_jitter_resets_timer():
    s = [(0.0, 10), (0.2, 10), (0.25, 11), (0.5, 11), (0.6, 11)]
    assert sp.find_stop(s) == 11 and sp.find_stop(s[:4]) is None


def test_check_limits():
    ok = {'id': 4, 'volt': 6.5, 'temp': 40}
    assert sp.check_limits(ok) is None
    assert 'voltage' in sp.check_limits(dict(ok, volt=5.4))
    assert 'temperature' in sp.check_limits(dict(ok, temp=61))
    assert sp.check_limits(dict(ok, volt=5.5, temp=60)) is None


def test_stats_min_max():
    st = sp.Stats()
    st.add(1, volt=6.5, temp=30)
    st.add(1, volt=6.1, temp=33, load=None)
    assert st.d[1] == {'volt': (6.1, 6.5), 'temp': (30, 33)}


@pytest.mark.parametrize('echo', [True, False])
def test_bus_sample_over_fake_port(echo):
    blk = bytes([0x02, 0x00, 0, 0, 0, 0, 64, 28])
    bus = sp.Bus(FakePort(status(4, 0x01, blk), echo))
    s = bus.sample(4)
    assert s['pos'] == 512 and s['volt'] == 6.4 and s['err'] == 1 and s['id'] == 4
    assert bus.port.sent[0] == sp.build_packet(4, sp.READ, bytes([56, 8]))


def test_bus_silent_returns_none():
    bus = sp.Bus(FakePort(b'', echo=True))
    assert bus.ping(1) is None and bus.sample(1) is None


def test_activate_aborts_before_any_torque_when_read_fails():
    port = FakePort(b'', echo=False)
    bus = sp.Bus(port)
    with pytest.raises(sp.Abort):
        bus.activate([1, 2])
    assert all(p[4] == sp.READ for p in port.sent)       # only reads were sent
    assert not bus.touched


def test_stack_blocker_detects_ros2_control(monkeypatch):
    monkeypatch.setattr(sp, 'running_programs', lambda: {'ros2_control_node'})
    assert 'ttyTHS1' in sp.stack_blocker()
    monkeypatch.setattr(sp, 'running_programs', lambda: {'bash'})
    assert sp.stack_blocker() is None


def test_main_refuses_while_ros2_control_runs(monkeypatch, capsys):
    monkeypatch.setattr(sp, 'running_programs', lambda: {'ros2_control_node'})
    assert sp.main(['--watch']) == 3
    assert 'REFUSING' in capsys.readouterr().out


def test_torque_mode_refuses_without_tty(monkeypatch, capsys):
    monkeypatch.setattr(sp, 'running_programs', lambda: set())
    monkeypatch.setattr(sp.sys.stdin, 'isatty', lambda: False, raising=False)
    assert sp.main(['--hold', '5']) == 2
    assert 'TTY' in capsys.readouterr().out


def test_confirm_requires_exact_yes(monkeypatch):
    monkeypatch.setattr(sp.sys.stdin, 'isatty', lambda: True, raising=False)
    monkeypatch.setattr('builtins.input', lambda _p: 'Yes')
    assert not sp.confirm_torque('x')
    monkeypatch.setattr('builtins.input', lambda _p: 'yes')
    assert sp.confirm_torque('x')


def test_argparse_modes_exclusive():
    with pytest.raises(SystemExit):
        sp.parse_args(['--watch', '--hold', '5'])
    with pytest.raises(SystemExit):
        sp.parse_args([])
    assert sp.parse_args(['--stall-test', '4', '--hold-others']).hold_others
