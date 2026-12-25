#!/usr/bin/env python3
"""
Stand-alone Feetech SCS15 (SCSCL protocol) probe for the JeTank arm bus (plan item F1.5).

Talks to the servos directly on /dev/ttyTHS1 (1 000 000 baud, IDs 1-5) with the SYSTEM python
(pyserial + smbus2, like robot_check.py).  Used by F0.7-F0.10 and F3.0/F3.1 of
plans/sim2real-test-plan.md.  It is a measuring tool, not a judge: it prints numbers.

Read-only modes (never write a servo register):
  --watch [--interval S]  per servo: ping, voltage, temperature, position, status ERR byte;
                          plus INA219 pack voltage and shunt mV.  Default 1 Hz, Ctrl-C stops.
                          The pack line is printed even when every servo is silent.
  --dump ID               read registers 0-70 of one servo, print addr / hex / dec,
                          save ~/jetank_checks/servo-dump-<id>-<stamp>.json.

Torque modes (each asks for a typed "yes"; needs a TTY on stdin):
  --hold SECONDS          torque all servos at their present positions, 1 Hz telemetry (F0.9).
  --stall-test ID         gripper-stall reproduction (F0.8): creep to the closed stop, release,
                          sweep 2,3,5,10,20 ticks beyond it for 2 s each, then 20 ticks for
                          2/5/10 s; 10 Hz log of voltage, temperature, load, shunt.
                          --hold-others also holds servos 1-3 at their present positions.
                          --close-dir -1|+1 is the tick direction in which the jaw closes
                          (default -1: closing lowers the tick; verify with --watch first).
  --soak SECONDS          duty soak (F0.10): gripper toggles every 30 s, +-10 tick nudges of
                          S1-S3, 1 Hz telemetry.  Start with the gripper mid-travel: it
                          alternates between present -+ --gripper-delta ticks (default 30).
  --goal-speed N          with a torque mode: after torque on, write goal time 0 and goal speed N
                          (regs 44-47, RAM only, verified by read-back; 0 / unset = full speed).
Results of torque modes: ~/jetank_checks/servo-{hold,stall,soak}-<stamp>.json, min/max per servo
printed at the end.

Safety:
  * refuses to run while a ros2_control_node process exists (it owns the port; checked in /proc);
  * torque modes refuse without a TTY and without the exact answer "yes";
  * activation order per servo: read present -> write goal = present -> torque on; any failed
    initial read aborts before ANY torque is enabled;
  * every target is clamped to 0..1023; stall targets are never more than 20 ticks beyond the
    found stop; the closing creep is bounded (--max-close-ticks) and goes 1 tick per 20 ms with
    the goal never more than a few ticks ahead of the measured position;
  * torque is switched off on every exit path (finally + SIGINT/SIGTERM handler);
  * aborts (with torque off) on servo voltage < 5.5 V, temperature > 60 C, or a lost reply.

Protocol facts: header FF FF, id, len, instr, params, checksum = ~sum(id..params) & 0xFF.
Registers are BIG-ENDIAN: 40 torque enable, 42-43 goal, 56-57 position, 58-59 speed,
60-61 load (sign-magnitude, bit 10 = direction, 0.1 % PWM), 62 voltage (0.1 V), 63 temperature.

Helpers below (packet/reply/INA219/process check) are copied from robot_check.py, whose
versions are nested inside check_servos() and cannot be imported.

    python3 src/jetank_ros_main/tools/servo_probe.py --watch
"""
import argparse
import json
import os
import signal
import sys
import time
from collections import namedtuple
from pathlib import Path

try:
    import serial
except ImportError:          # pure functions stay importable without pyserial
    serial = None
try:
    from smbus2 import SMBus
except ImportError:
    SMBus = None

SERVO_PORT = '/dev/ttyTHS1'
SERVO_BAUD = 1000000
SERVO_IDS = [1, 2, 3, 4, 5]
SERVO_NAMES = {1: 'S1 base', 2: 'S2 shoulder', 3: 'S3 elbow', 4: 'gripper', 5: 'camera tilt'}
PING, READ, WRITE = 0x01, 0x02, 0x03
REG_TORQUE, REG_GOAL, REG_GOAL_TIME, REG_BLOCK = 40, 42, 44, 56  # 44-45 time, 46-47 speed
MAX_POS = 1023
MIN_VOLT, MAX_TEMP = 5.5, 60
MAX_BEYOND = 20            # stall targets never exceed this many ticks beyond the stop
CREEP_PERIOD, CREEP_LEAD, SETTLE_S = 0.02, 6, 0.3
SWEEP = [(2, 2), (3, 2), (5, 2), (10, 2), (20, 2), (20, 2), (20, 5), (20, 10)]  # (ticks, seconds)
OUT_DIR = Path.home() / 'jetank_checks'

Reply = namedtuple('Reply', 'err params')


class Abort(Exception):
    """A safety limit or a communication failure stopped the run (torque goes off)."""


# ------------------------------------------------------------------ pure protocol helpers
def build_packet(sid, ins, params=b''):
    """Return the full instruction packet for servo ``sid``."""
    body = bytes([sid, len(params) + 2, ins]) + bytes(params)
    return b'\xff\xff' + body + bytes([(~sum(body)) & 0xFF])


def parse_reply(rx, sid, sent=b''):
    """
    Return Reply(err, params) from raw bytes read after sending ``sent``, or None.

    The half-duplex echo of our own packet is skipped when present (it is not always).
    Header, length and checksum are validated.
    """
    skip = len(sent) if sent and rx.startswith(sent) else 0
    start = rx.find(b'\xff\xff' + bytes([sid]), skip)
    if start < 0 or len(rx) < start + 4:
        return None
    length = rx[start + 3]
    pkt = rx[start + 2:start + 4 + length]              # id, len, err, params..., checksum
    if length < 2 or len(pkt) != length + 2 or (~sum(pkt[:-1])) & 0xFF != pkt[-1]:
        return None
    return Reply(pkt[2], bytes(pkt[3:-1]))


def be16(hi, lo):
    """Big-endian 16-bit value."""
    return (hi << 8) | lo


def decode_load(raw):
    """Sign-magnitude load (bit 10 = direction) -> signed value in 0.1 % PWM units."""
    mag = raw & 0x3FF
    return -mag if raw & 0x400 else mag


def parse_block(params):
    """Decode the 8-byte block from reg 56: pos, speed, load, voltage (V), temperature (C)."""
    if len(params) != 8:
        return None
    return {'pos': be16(params[0], params[1]), 'speed': be16(params[2], params[3]),
            'load': decode_load(be16(params[4], params[5])), 'volt': params[6] / 10,
            'temp': params[7]}


def clamp(v, lo=0, hi=MAX_POS):
    """Bound a tick value to the 10-bit range."""
    return max(lo, min(hi, int(v)))


def ina_bus_volts(raw16):
    """INA219 bus-voltage register (0x02) -> volts."""
    return (raw16 >> 3) * 0.004


def ina_shunt_mv(raw16):
    """INA219 shunt-voltage register (0x01, signed, 10 uV/LSB) -> millivolts."""
    if raw16 & 0x8000:
        raw16 -= 0x10000
    return raw16 * 0.01


def check_limits(sample):
    """Return a reason string when a telemetry sample breaks a safety limit, else None."""
    if sample['volt'] < MIN_VOLT:
        return f"servo {sample['id']} voltage {sample['volt']:.1f} V < {MIN_VOLT} V"
    if sample['temp'] > MAX_TEMP:
        return f"servo {sample['id']} temperature {sample['temp']} C > {MAX_TEMP} C"
    return None


def stall_target(stop, close_dir, ticks):
    """Goal ``ticks`` beyond the closed stop (capped at MAX_BEYOND, clamped to 0..1023)."""
    return clamp(stop + close_dir * min(ticks, MAX_BEYOND))


def creep_goal(pos, start, elapsed, close_dir, lead=CREEP_LEAD):
    """Return the slow-closing goal: 1 tick per 20 ms, at most ``lead`` ahead of pos."""
    timed = start + close_dir * int(elapsed / CREEP_PERIOD)
    limit = pos + close_dir * lead
    goal = max(timed, limit) if close_dir < 0 else min(timed, limit)
    return clamp(goal)


class StopDetector:
    """Declares a stop when the position has not changed for ``settle_s`` seconds."""

    def __init__(self, settle_s=SETTLE_S):
        self.settle_s, self.pos, self.since = settle_s, None, None

    def update(self, pos, now):
        """Feed one sample; True once the position has been unchanged long enough."""
        if pos != self.pos:
            self.pos, self.since = pos, now
            return False
        return now - self.since >= self.settle_s


def find_stop(samples, settle_s=SETTLE_S):
    """Return the stop position from (time, position) samples, or None if it never settles."""
    det = StopDetector(settle_s)
    for t, pos in samples:
        if det.update(pos, t):
            return pos
    return None


class Stats:
    """Min/max of every metric per servo."""

    def __init__(self):
        self.d = {}

    def add(self, sid, **vals):
        """Fold values (None ignored) into the per-servo min/max."""
        for key, v in vals.items():
            if v is not None:
                lo, hi = self.d.setdefault(sid, {}).get(key, (v, v))
                self.d[sid][key] = (min(lo, v), max(hi, v))

    def print(self):
        """Print one line per servo."""
        for sid in sorted(self.d):
            cells = '  '.join(f'{k} {lo}..{hi}' for k, (lo, hi) in self.d[sid].items())
            print(f'  servo {sid} ({SERVO_NAMES.get(sid, "?")}): {cells}')


# ------------------------------------------------------------------ hardware access
def running_programs():
    """Return executable names of running processes from /proc (not ``ros2 node list``)."""
    names = set()
    for cmdline in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            argv = cmdline.read_bytes().split(b'\0')
        except OSError:
            continue
        for arg in argv[:2]:
            if arg:
                names.add(os.path.basename(arg.decode(errors='replace')))
    return names


class Bus:
    """Half-duplex SCS bus over a pyserial-like port; tracks which servos we torqued."""

    def __init__(self, port, goal_speed=None):
        self.port, self.touched, self.goal_speed = port, set(), goal_speed

    def tx(self, sid, ins, params=b'', tries=1):
        """Send one instruction; return a validated Reply or None."""
        pkt = build_packet(sid, ins, params)
        for _ in range(tries):
            self.port.reset_input_buffer()
            self.port.write(pkt)
            self.port.flush()
            reply = parse_reply(self.port.read(64), sid, pkt)
            if reply:
                return reply
        return None

    def ping(self, sid):
        """Ping once; Reply or None."""
        return self.tx(sid, PING)

    def read(self, sid, addr, n, tries=1):
        """Read ``n`` registers from ``addr``; Reply (with n params) or None."""
        r = self.tx(sid, READ, bytes([addr, n]), tries)
        return r if r and len(r.params) == n else None

    def write(self, sid, addr, data):
        """Write bytes at ``addr``; Reply or None (a missing reply is not proof of failure)."""
        return self.tx(sid, WRITE, bytes([addr]) + bytes(data))

    def sample(self, sid, tries=3):
        """Telemetry block of one servo with its ERR byte, or None when it does not answer."""
        r = self.read(sid, REG_BLOCK, 8, tries)
        blk = parse_block(r.params) if r else None
        return dict(blk, id=sid, err=r.err) if blk else None

    def torque(self, sid):
        """Torque-enable register (0/1) or None."""
        r = self.read(sid, REG_TORQUE, 1, 2)
        return r.params[0] if r else None

    def set_goal(self, sid, pos):
        """Write a bounded goal position."""
        pos = clamp(pos)
        return self.write(sid, REG_GOAL, bytes([pos >> 8, pos & 0xFF]))

    def activate(self, ids):
        """Read present, write goal = present, torque on; a failed read aborts first."""
        present = {}
        for sid in ids:
            r = self.read(sid, REG_BLOCK, 2, 3)
            if r is None:
                raise Abort(f'initial position read failed on servo {sid}; no torque enabled')
            present[sid] = be16(*r.params)
        for sid in ids:
            self.touched.add(sid)
            self.set_goal(sid, present[sid])
            self.write(sid, REG_TORQUE, b'\x01')
            if self.torque(sid) != 1:
                raise Abort(f'servo {sid} did not confirm torque on')
            if self.goal_speed is not None:
                self.set_goal_speed(sid, self.goal_speed)
        return present

    def set_goal_speed(self, sid, speed):
        """Write goal time 0 + goal speed (regs 44-47, big-endian, RAM) and verify by read-back."""
        want = bytes([0, 0, speed >> 8, speed & 0xFF])
        self.write(sid, REG_GOAL_TIME, want)
        r = self.read(sid, REG_GOAL_TIME, 4, 3)
        if r is None or bytes(r.params) != want:
            raise Abort(f'servo {sid}: goal time/speed read-back '
                        f'{list(r.params) if r else None} != {list(want)}')

    def release(self, ids):
        """Torque off (best effort, 3 tries, verified by reading reg 40)."""
        self.port.reset_input_buffer()
        for sid in ids:
            for _ in range(3):
                self.write(sid, REG_TORQUE, b'\x00')
                if self.torque(sid) == 0:
                    break
            else:
                print(f'WARNING: could not confirm torque off on servo {sid}', file=sys.stderr)


class Pack:
    """INA219 on I2C bus 7 address 0x41: pack voltage and shunt mV."""

    def __init__(self, bus_no=7, addr=0x41):
        self.addr, self.bus, self.err = addr, None, None
        if SMBus is None:
            self.err = 'smbus2 not installed'
            return
        try:
            self.bus = SMBus(bus_no)
        except OSError as e:
            self.err = str(e)

    def read(self):
        """(pack volts, shunt mV) or (None, None)."""
        if self.bus is None:
            return None, None
        try:
            v = self.bus.read_i2c_block_data(self.addr, 0x02, 2)
            s = self.bus.read_i2c_block_data(self.addr, 0x01, 2)
        except OSError as e:
            self.err = str(e)
            return None, None
        return ina_bus_volts(be16(*v)), ina_shunt_mv(be16(*s))

    def close(self):
        """Close the I2C handle."""
        if self.bus is not None:
            self.bus.close()


def open_port(path, baud):
    """Open the servo port exclusively; raise Abort with a reason on failure."""
    if serial is None:
        raise Abort('pyserial is not installed for this python (use the system python3)')
    try:
        return serial.Serial(path, baud, timeout=0.015, exclusive=True)
    except (serial.SerialException, OSError, ValueError) as e:
        raise Abort(f'cannot open {path}: {e}')


def stack_blocker():
    """Reason string when ros2_control_node owns the servo port, else None."""
    if 'ros2_control_node' in running_programs():
        return (f'a ros2_control_node process is running; it owns {SERVO_PORT}. '
                'Stop the robot stack (Ctrl-C its launch) and run this tool again.')
    return None


def stamp():
    """Timestamp for file names."""
    return time.strftime('%Y%m%d-%H%M%S')


def save_json(name, data):
    """Write data to ~/jetank_checks/<name>; return the path."""
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    path = OUT_DIR / name
    path.write_text(json.dumps(data, indent=1, default=str))
    return path


# ------------------------------------------------------------------ read-only modes
def fmt_pack(pack):
    """One pack line, also when the monitor is unavailable."""
    v, mv = pack.read()
    if v is None:
        return f'pack n/a ({pack.err})'
    return f'pack {v:.2f} V  shunt {mv:.2f} mV'


def watch_once(bus, pack, ids):
    """Print one watch tick (pack line first, so it appears even with a silent bus)."""
    print(f'{time.strftime("%H:%M:%S")}  {fmt_pack(pack)}')
    for sid in ids:
        name = f'S{sid} {SERVO_NAMES.get(sid, "")}'
        if bus is None:
            print(f'  {name:<18} NO PORT')
            continue
        ping = bus.ping(sid)
        s = bus.sample(sid, tries=1) if ping else None
        if ping is None:
            print(f'  {name:<18} MISSING')
        elif s is None:
            print(f'  {name:<18} ping ok (err 0x{ping.err:02x}) but status read failed')
        else:
            print(f'  {name:<18} ok  {s["volt"]:.1f} V  {s["temp"]} C  pos {s["pos"]}  '
                  f'err 0x{s["err"]:02x}')


def run_watch(args):
    """--watch: read-only monitor until Ctrl-C."""
    pack = Pack()
    try:
        bus = Bus(open_port(args.port, args.baud))
    except Abort as e:
        print(f'WARNING: {e}; showing the pack line only')
        bus = None
    try:
        while True:
            t0 = time.monotonic()
            watch_once(bus, pack, args.ids)
            time.sleep(max(0.0, args.interval - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        print()
    finally:
        pack.close()
        if bus:
            bus.port.close()
    return 0


def read_regs(bus, sid, first=0, last=70, chunk=16):
    """Read registers first..last in chunks; {addr: value or None}."""
    regs = {}
    for a in range(first, last + 1, chunk):
        n = min(chunk, last - a + 1)
        r = bus.read(sid, a, n, tries=3)
        for i in range(n):
            regs[a + i] = r.params[i] if r else None
    return regs


def run_dump(args):
    """--dump ID: print and save registers 0-70."""
    bus = Bus(open_port(args.port, args.baud))
    try:
        ping = bus.ping(args.dump)
        regs = read_regs(bus, args.dump)
    finally:
        bus.port.close()
    print(f'servo {args.dump}: ping {"ok, err 0x%02x" % ping.err if ping else "NO REPLY"}')
    print('addr  hex  dec')
    for a, v in regs.items():
        print(f'{a:4d}  ' + ('--   --' if v is None else f'0x{v:02x} {v:3d}'))
    path = save_json(f'servo-dump-{args.dump}-{stamp()}.json',
                     {'id': args.dump, 'port': args.port, 'ping_err': ping.err if ping else None,
                      'regs': {str(a): v for a, v in regs.items()}})
    print(f'saved {path}')
    return 0 if ping else 1


# ------------------------------------------------------------------ torque-mode plumbing
class Session:
    """Bus + pack + stats + sample log shared by the torque modes."""

    def __init__(self, bus, pack, ids):
        self.bus, self.pack, self.ids = bus, pack, ids
        self.stats, self.log, self.t0 = Stats(), [], time.monotonic()

    def record(self, sid, label):
        """Sample one servo (+ pack), log it, enforce limits; Abort on loss or limit."""
        s = self.bus.sample(sid)
        if s is None:
            raise Abort(f'lost reply from servo {sid} during {label}')
        v, mv = self.pack.read()
        self.log.append(dict(s, t=round(time.monotonic() - self.t0, 3), step=label,
                             pack_v=v, shunt_mv=mv))
        self.stats.add(sid, volt=s['volt'], temp=s['temp'], load=s['load'], pos=s['pos'])
        if mv is not None:
            self.stats.add(0, shunt_mv=round(mv, 2))
        if v is not None:
            self.stats.add(0, pack_v=round(v, 2))
        reason = check_limits(s)
        if reason:
            raise Abort(reason)
        return s

    def monitor(self, seconds, label, fast, period, on_tick=None):
        """Sample ``fast`` servos every ``period`` s and all servos every 1 s for ``seconds``."""
        t_start = time.monotonic()
        next_slow = 0.0
        while True:
            t0 = time.monotonic()
            el = t0 - t_start
            slow = el >= next_slow
            for sid in (self.ids if slow else fast):
                self.record(sid, label)
            if slow:
                next_slow += 1.0
                if on_tick:
                    on_tick(el)
            if time.monotonic() - t_start >= seconds:
                return
            time.sleep(max(0.0, period - (time.monotonic() - t0)))


def confirm_torque(what):
    """Typed-'yes' gate; False when stdin is not a TTY or the answer differs."""
    if not sys.stdin.isatty():
        print('refusing: torque modes need an interactive terminal (stdin is not a TTY)')
        return False
    print(f'\nThis will ENERGISE servos: {what}')
    print('Arm supported, nothing between the jaws, power switch within reach.')
    return input('Type exactly "yes" to continue: ') == 'yes'


def _on_signal(signum, _frame):
    raise SystemExit(128 + signum)


def run_torque_mode(args, name, what, body):
    """Guard, confirm, open, run ``body``, always release torque and save JSON."""
    if not confirm_torque(what):
        print('not confirmed; nothing was done')
        return 2
    session = None
    results = {'mode': name, 'port': args.port, 'started': stamp(), 'aborted': None,
               'goal_speed': args.goal_speed}
    code = 0
    pack = Pack()
    try:
        bus = Bus(open_port(args.port, args.baud), args.goal_speed)
    except Abort as e:
        print(f'ABORT: {e}')
        pack.close()
        return 2
    session = Session(bus, pack, args.ids)
    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)
    try:
        body(session, results)
    except Abort as e:
        results['aborted'] = str(e)
        print(f'ABORT: {e}')
        code = 2
    except SystemExit:
        results['aborted'] = 'interrupted by signal'
        code = 130
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        bus.release(sorted(bus.touched))
        results['stats'] = {str(k): v for k, v in session.stats.d.items()}
        results['samples'] = session.log
        path = save_json(f'servo-{name}-{stamp()}.json', results)
        print('\nmin..max per servo (servo 0 = pack/shunt):')
        session.stats.print()
        print(f'saved {path}')
        pack.close()
        bus.port.close()
    return code


# ------------------------------------------------------------------ torque modes
def hold_body(args):
    """Body of --hold."""
    def body(s, results):
        results['start_pos'] = s.bus.activate(args.ids)
        s.monitor(args.hold, 'hold', args.ids, 1.0)
    return body


def find_closed_stop(s, tid, close_dir, max_ticks):
    """Creep closed 1 tick / 20 ms until the position is unchanged for 0.3 s; return the stop."""
    start = s.bus.activate([tid])[tid]
    det, t0 = StopDetector(), time.monotonic()
    while True:
        now = time.monotonic()
        pos = s.record(tid, 'creep')['pos']
        if det.update(pos, now):
            return pos
        if abs(pos - start) > max_ticks:
            raise Abort(f'no closed stop within {max_ticks} ticks of the start ({start})')
        goal = creep_goal(pos, start, now - t0, close_dir)
        if goal in (0, MAX_POS):
            raise Abort('creep reached the end of the 0..1023 range without a stop')
        s.bus.set_goal(tid, goal)
        time.sleep(max(0.0, CREEP_PERIOD - (time.monotonic() - now)))


def after_step(s, results, tid, label):
    """Torque off on the tested servo, then read reg 40 and the ERR byte on all servos."""
    s.bus.release([tid])
    row = {}
    for sid in s.ids:
        r = s.bus.read(sid, REG_TORQUE, 1, 3)
        if r is None:
            raise Abort(f'lost reply from servo {sid} after {label}')
        row[str(sid)] = {'torque': r.params[0], 'err': r.err}
    results['after_steps'].append({'step': label, 'servos': row})
    print(f'  {label}: ' + ', '.join(f'S{k} torque {v["torque"]} err 0x{v["err"]:02x}'
                                     for k, v in row.items()))


def stall_body(args):
    """Body of --stall-test."""
    tid = args.stall_test

    def body(s, results):
        results['after_steps'] = []
        results['steps'] = []
        if args.hold_others:
            held = [i for i in (1, 2, 3) if i in args.ids and i != tid]
            results['held_others'] = s.bus.activate(held) if held else {}
        stop = find_closed_stop(s, tid, args.close_dir, args.max_close_ticks)
        results['closed_stop'] = stop
        print(f'closed stop found at tick {stop}; releasing')
        s.bus.release([tid])
        time.sleep(0.5)
        for ticks, secs in SWEEP:
            label = f'{ticks}ticks_{secs}s'
            target = stall_target(stop, args.close_dir, ticks)
            results['steps'].append({'step': label, 'target': target})
            print(f'step {label}: goal {target} ({ticks} beyond stop {stop})')
            s.bus.activate([tid])
            s.bus.set_goal(tid, target)
            s.monitor(secs, label, [tid], 0.1)
            after_step(s, results, tid, label)
            s.monitor(3, f'rest_after_{label}', args.ids, 1.0)
        s.monitor(12, 'final_rest', args.ids, 1.0)
    return body


def soak_body(args):
    """Body of --soak: gripper toggle every 30 s, +-10 tick nudges of S1-S3 every 10 s."""
    def body(s, results):
        base = s.bus.activate(args.ids)
        arm = [i for i in (1, 2, 3) if i in base]
        state = {'grip': 0, 'nudge': 0, 'next_grip': 30.0, 'next_nudge': 10.0}
        results['start_pos'] = base
        results['events'] = []

        def tick(el):
            if 4 in base and el >= state['next_grip']:
                state['next_grip'] += 30.0
                state["grip"] ^= 1
                d = args.gripper_delta if state["grip"] else -args.gripper_delta
                goal = clamp(base[4] + d)
                s.bus.set_goal(4, goal)
                results['events'].append({'t': round(el, 1), 'gripper_goal': goal})
            if arm and el >= state['next_nudge']:
                state['next_nudge'] += 10.0
                k = state['nudge']
                sid = arm[k % len(arm)]
                goal = clamp(base[sid] + (10 if (k // len(arm)) % 2 == 0 else -10))
                state['nudge'] += 1
                s.bus.set_goal(sid, goal)
                results['events'].append({'t': round(el, 1), 'servo': sid, 'goal': goal})
        s.monitor(args.soak, 'soak', args.ids, 1.0, on_tick=tick)
    return body


# ------------------------------------------------------------------ CLI
def parse_args(argv=None):
    """Command-line arguments."""
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument('--watch', action='store_true', help='read-only monitor (Ctrl-C stops)')
    g.add_argument('--dump', type=int, metavar='ID', help='read-only register dump 0-70')
    g.add_argument('--hold', type=float, metavar='SECONDS', help='torque all, telemetry (F0.9)')
    g.add_argument('--stall-test', type=int, metavar='ID', help='gripper stall test (F0.8)')
    g.add_argument('--soak', type=float, metavar='SECONDS', help='duty soak (F0.10)')
    p.add_argument('--hold-others', action='store_true', help='stall-test: also hold servos 1-3')
    p.add_argument('--close-dir', type=int, choices=(-1, 1), default=-1,
                   help='tick direction in which the jaw closes (default -1)')
    p.add_argument('--max-close-ticks', type=int, default=300,
                   help='abort the closing creep after this many ticks (default 300)')
    p.add_argument('--gripper-delta', type=int, default=30, help='soak: gripper +-ticks (30)')
    p.add_argument('--goal-speed', type=int, choices=range(1, 1001), metavar='1-1000',
                   help='torque modes: write goal speed (regs 46-47, RAM) after torque on')
    p.add_argument('--interval', type=float, default=1.0, help='watch period in seconds')
    p.add_argument('--port', default=SERVO_PORT)
    p.add_argument('--baud', type=int, default=SERVO_BAUD)
    p.add_argument('--ids', type=lambda s: [int(x) for x in s.split(',')], default=SERVO_IDS,
                   help='comma-separated servo IDs (default 1,2,3,4,5)')
    args = p.parse_args(argv)
    if args.stall_test is not None and args.stall_test not in args.ids:
        p.error('--stall-test ID must be in --ids')
    for opt in ('hold', 'soak'):
        if getattr(args, opt) is not None and getattr(args, opt) <= 0:
            p.error(f'--{opt} needs a positive number of seconds')
    return args


def main(argv=None):
    """Entry point."""
    args = parse_args(argv)
    why = stack_blocker()
    if why:
        print(f'REFUSING: {why}')
        return 3
    try:
        if args.watch:
            return run_watch(args)
        if args.dump is not None:
            return run_dump(args)
        if args.hold is not None:
            return run_torque_mode(args, 'hold', f'all of {args.ids} hold present position '
                                   f'for {args.hold:g} s', hold_body(args))
        if args.stall_test is not None:
            return run_torque_mode(args, 'stall', f'servo {args.stall_test} stall test'
                                   + (' + servos 1-3 holding' if args.hold_others else ''),
                                   stall_body(args))
        return run_torque_mode(args, 'soak', f'duty soak of {args.ids} for {args.soak:g} s',
                               soak_body(args))
    except Abort as e:
        print(f'ABORT: {e}')
        return 2


if __name__ == '__main__':
    sys.exit(main())
