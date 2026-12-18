#!/usr/bin/env python3
"""
MVP base calibration for the JeTank tracks (F4, hobby version).

Drives a few short straight runs and spins at fixed motor duties, measures the
real speed with the lidar (distance to a wall behind the robot) and the real
turn rate with the IMU gyro, and prints the motor_params.yaml values that make
/cmd_vel mean real m/s and rad/s.

Sub-commands:
  run     straight runs (forward + back) and spins, then the fit. Saves JSON
          to ~/jetank_checks/base-calib-<stamp>.json
  fit     re-fit a saved JSON file (no ROS, no motion)
  verify  with the NEW values loaded: drive 0.20 m and spin 90 deg each way at
          80 % of top speed; prints measured vs expected

Setup:
  * Normal bring-up running (pixi run bringup, ROS_DOMAIN_ID=42).
  * Robot on the floor, rear 0.3-1.0 m from a flat wall, facing away from it,
    at least 1 m clear in front and 0.5 m to the sides. Arm folded.
  * For `run`, max_angular_velocity in motor_params.yaml must be high enough
    for the spin duties (the tool prints the value it needs), and the
    bring-up restarted after editing it.

Safety:
  * Motion starts only after you type "yes" in an interactive terminal.
  * Every step has a time cap; a zero Twist is sent between steps.
  * Ctrl-C, SIGTERM or a closed SSH session (SIGHUP) stop the run and send
    five zero Twists before exit. rclpy signal handling is switched off so the
    zeros really go out.
  * Aborts on: stale lidar or IMU, obstacle 0.15-0.30 m in front, wall closer
    than 0.20 m behind, battery below 11.4 V.
  * If the tool dies hard, robot_controller's 1 s watchdog stops the motors.
  * Do not touch the web joystick during a run (it would fight the tool).
"""
import argparse
import json
import math
import signal
import sys
import time
from pathlib import Path

OUT_DIR = Path.home() / 'jetank_checks'
PARAMS = (Path(__file__).resolve().parents[2] / 'jetank_motor_control' / 'config'
          / 'motor_params.yaml')

STRAIGHT_DUTIES = (0.45, 0.6, 0.75)
SPIN_DUTIES = (0.6, 0.7, 0.8)
STEP_S = 3.0
REST_S = 1.0
RATE_HZ = 20.0
MOVING_V = 0.01     # m/s: below this a straight step counts as stalled
MOVING_W = 0.1      # rad/s: below this a spin step counts as stalled
MIN_BATTERY_V = 11.4
FRONT_STOP_M = 0.30  # obstacle in front (ignore < 0.15 m: the arm base)
REAR_STOP_M = 0.20
BACK_DEG = 0.0      # laser angle that points backward (lidar is mounted 180 deg)
SECTOR_DEG = 10.0
CORRIDOR_M = 0.15   # half width of the strip in front that must be clear


# ---------------------------------------------------------------- pure helpers

def load_params(path=PARAMS):
    """Read the robot_controller keys the duty map needs (flat key: value)."""
    keys = {'max_linear_velocity': 1.0, 'max_angular_velocity': 2.0,
            'track_width': 0.11, 'duty_intercept_straight': 0.0,
            'duty_intercept_spin': 0.0, 'max_duty': 1.0}
    out = dict(keys)
    for line in Path(path).read_text().splitlines():
        k, _, v = line.split('#')[0].partition(':')
        k = k.strip()
        if k in keys and v.strip():
            out[k] = float(v)
    return out


def wheel_speed_for_duty(duty, intercept, max_lin):
    """Invert the duty map: wheel speed [m/s] that robot_controller maps to duty."""
    return max_lin * (duty - intercept) / (1.0 - intercept)


def straight_cmd(duty, p):
    """linear.x that gives `duty` on both tracks."""
    return wheel_speed_for_duty(duty, p['duty_intercept_straight'], p['max_linear_velocity'])


def spin_cmd(duty, p):
    """angular.z that gives `duty` (opposite signs) on the tracks in spin mode."""
    v = wheel_speed_for_duty(duty, p['duty_intercept_spin'], p['max_linear_velocity'])
    return 2.0 * v / p['track_width']


def fit_line(xs, ys):
    """Least squares y = a*x + b; returns (a, b)."""
    n = len(xs)
    if n < 2:
        raise ValueError('need at least 2 points')
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx == 0.0:
        raise ValueError('all x equal')
    a = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    return a, my - a * mx


def tail(samples, frac):
    """Last `frac` of a list of (t, value) samples."""
    if not samples:
        return []
    t0, t1 = samples[0][0], samples[-1][0]
    cut = t1 - frac * (t1 - t0)
    return [s for s in samples if s[0] >= cut]


def step_speed(samples):
    """Steady speed [m/s] from (t, rear_range) samples: slope of the last 70 %."""
    s = tail(samples, 0.7)
    if len(s) < 4:
        return None
    a, _ = fit_line([t for t, _ in s], [r for _, r in s])
    return a


def step_rate(samples):
    """Steady yaw rate [rad/s] from (t, rate) samples: mean of the last 60 %."""
    s = tail(samples, 0.6)
    if len(s) < 4:
        return None
    return sum(r for _, r in s) / len(s)


def rear_range(ranges, angle_min, angle_inc, back_deg=BACK_DEG, sector_deg=SECTOR_DEG):
    """Median range of the beams within +-sector of straight back, or None."""
    back = math.radians(back_deg)
    half = math.radians(sector_deg)
    vals = []
    for i, r in enumerate(ranges):
        a = angle_min + i * angle_inc
        d = math.atan2(math.sin(a - back), math.cos(a - back))
        if abs(d) <= half and math.isfinite(r) and 0.15 <= r <= 6.0:
            vals.append(r)
    if len(vals) < 3:
        return None
    vals.sort()
    return vals[len(vals) // 2]


def front_min(ranges, angle_min, angle_inc, back_deg=BACK_DEG, half_width=CORRIDOR_M):
    """Closest forward distance >= 0.15 m inside the driving strip (+-half_width), or inf."""
    front = math.radians(back_deg + 180.0)
    best = math.inf
    for i, r in enumerate(ranges):
        if not (math.isfinite(r) and r >= 0.15):
            continue
        a = angle_min + i * angle_inc
        d = math.atan2(math.sin(a - front), math.cos(a - front))
        x, y = r * math.cos(d), r * math.sin(d)
        if x > 0.0 and abs(y) <= half_width:
            best = min(best, x)
    return best


def yaw_rate(gyro, bias, up):
    """Yaw rate about the up vector; positive = counter-clockwise from above."""
    return sum((g - b) * u for g, b, u in zip(gyro, bias, up))


def fit_params(straight, spin, p):
    """
    Fit new duty-map values from measured steps.

    straight: list of (duty, |speed| m/s); spin: list of (duty, |rate| rad/s).
    Stalled steps are left out. Returns a dict of yaml values plus notes.
    """
    st = [(d, v) for d, v in straight if v is not None and v >= MOVING_V]
    sp = [(d, w) for d, w in spin if w is not None and w >= MOVING_W]
    if len(st) < 2:
        raise ValueError(f'straight: only {len(st)} moving steps, need 2')
    if len(sp) < 2:
        raise ValueError(f'spin: only {len(sp)} moving steps, need 2')
    k, b = fit_line([d for d, _ in st], [v for _, v in st])
    if k <= 0:
        raise ValueError('straight: speed does not rise with duty')
    i_st = min(max(-b / k, 0.0), 0.95)
    max_lin = k * (1.0 - i_st)
    ks, bs = fit_line([d for d, _ in sp], [w for _, w in sp])
    if ks <= 0:
        raise ValueError('spin: rate does not rise with duty')
    i_sp = min(max(-bs / ks, 0.0), 0.95)
    # spin wheel duty = i_sp + (1 - i_sp) * (w * tw / 2) / max_lin must give w = ks * (d - i_sp)
    track = 2.0 * max_lin / (ks * (1.0 - i_sp))
    max_duty = p['max_duty']
    return {
        'yaml': {
            'track_width': round(track, 3),
            'max_linear_velocity': round(max_lin, 3),  # map scale: speed at 100 % duty
            'max_angular_velocity': round(ks * (max_duty - i_sp), 3),
            'duty_intercept_straight': round(i_st, 3),
            'duty_intercept_spin': round(i_sp, 3),
            'odom_linear_scale': 1.0,
        },
        'top_speed': round(k * (max_duty - i_st), 3),
        'top_spin': round(ks * (max_duty - i_sp), 3),
        'points': {'straight': st, 'spin': sp},
    }


def yaml_block(fit):
    """motor_params.yaml lines for a fit result."""
    return '\n'.join(f'    {k}: {v}' for k, v in fit['yaml'].items())


def stamp():
    """Local time stamp for file names."""
    return time.strftime('%Y%m%d-%H%M%S')


def confirm(what):
    """Typed yes from a real terminal."""
    if not sys.stdin.isatty():
        print('refusing: needs an interactive terminal (stdin is not a TTY)')
        return False
    print(f'\nThe tracks WILL MOVE: {what}')
    print('Robot on the floor, wall behind, 1 m clear in front, you within reach.')
    return input('Type exactly "yes" to continue: ') == 'yes'


# ----------------------------------------------------------------- ROS runner

class Abort(Exception):
    """A safety rule stopped the run."""


class Runner:
    """rclpy node: publishes /cmd_vel, reads /scan_raw, /imu/data_raw, /battery_state."""

    def __init__(self):
        import rclpy
        from geometry_msgs.msg import Twist
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import BatteryState, Imu, LaserScan
        self.rclpy = rclpy
        self.Twist = Twist
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('base_calib')
        self.pub = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.scan = None
        self.scan_t = 0.0
        self.imu = None
        self.imu_t = 0.0
        self.battery = math.nan
        self.node.create_subscription(LaserScan, '/scan_raw', self._on_scan,
                                      qos_profile_sensor_data)
        self.node.create_subscription(Imu, '/imu/data_raw', self._on_imu,
                                      qos_profile_sensor_data)
        self.node.create_subscription(BatteryState, '/battery_state', self._on_bat, 10)
        self.stop = False

    def _on_scan(self, m):
        self.scan = m
        self.scan_t = time.monotonic()

    def _on_imu(self, m):
        g, a = m.angular_velocity, m.linear_acceleration
        self.imu = ((g.x, g.y, g.z), (a.x, a.y, a.z))
        self.imu_t = time.monotonic()

    def _on_bat(self, m):
        self.battery = m.voltage

    def poll(self, dt):
        """Spin callbacks for about dt seconds."""
        end = time.monotonic() + dt
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return
            self.rclpy.spin_once(self.node, timeout_sec=min(left, 0.01))

    def send(self, lin, ang):
        t = self.Twist()
        t.linear.x = float(lin)
        t.angular.z = float(ang)
        self.pub.publish(t)

    def zeros(self, n=5):
        for _ in range(n):
            self.send(0.0, 0.0)
            time.sleep(0.05)

    def ranges(self):
        s = self.scan
        if s is None or time.monotonic() - self.scan_t > 0.5:
            raise Abort('lidar /scan_raw stale (> 0.5 s)')
        return (rear_range(s.ranges, s.angle_min, s.angle_increment),
                front_min(s.ranges, s.angle_min, s.angle_increment))

    def check_imu(self):
        if self.imu is None or time.monotonic() - self.imu_t > 0.3:
            raise Abort('IMU /imu/data_raw stale (> 0.3 s)')

    def rest_cal(self):
        """1 s still: gyro bias and up vector from the accelerometer."""
        self.zeros(2)
        gs, accs = [], []
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            self.send(0.0, 0.0)
            self.poll(0.05)
            self.check_imu()
            gs.append(self.imu[0])
            accs.append(self.imu[1])
        bias = [sum(g[i] for g in gs) / len(gs) for i in range(3)]
        acc = [sum(a[i] for a in accs) / len(accs) for i in range(3)]
        norm = math.sqrt(sum(x * x for x in acc))
        if not 8.5 <= norm <= 11.0:
            raise Abort(f'accel norm {norm:.2f} m/s^2: robot not still?')
        spread = max(max(g[i] for g in gs) - min(g[i] for g in gs) for i in range(3))
        if spread > 0.1:
            raise Abort(f'gyro moved during rest ({spread:.3f} rad/s): keep it still')
        return bias, [x / norm for x in acc]

    def drive(self, lin, ang, seconds, mode, until=None, coast=False):
        """
        Hold a Twist; return [(t, value)] where value is rear range or yaw rate.

        coast=True keeps recording the yaw rate for 0.7 s after the stop.
        """
        out = []
        cal = self.rest_cal() if mode == 'spin' else None
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:
            if self.stop:
                raise Abort('stopped by signal')
            self.send(lin, ang)
            self.poll(1.0 / RATE_HZ)
            rear, front = self.ranges()
            if lin > 0 and front < FRONT_STOP_M:
                raise Abort(f'obstacle {front:.2f} m in front')
            if lin < 0 and rear is not None and rear < REAR_STOP_M:
                raise Abort(f'wall {rear:.2f} m behind')
            t = time.monotonic() - t0
            if mode == 'spin':
                self.check_imu()
                out.append((t, yaw_rate(self.imu[0], cal[0], cal[1])))
            elif rear is not None:
                out.append((t, rear))
                if until is not None and rear <= until:
                    break
        self.zeros(2)
        if coast and mode == 'spin':
            t1 = time.monotonic()
            while time.monotonic() - t1 < 0.7:
                self.send(0.0, 0.0)
                self.poll(1.0 / RATE_HZ)
                self.check_imu()
                out.append((time.monotonic() - t0, yaw_rate(self.imu[0], cal[0], cal[1])))
        self.poll(REST_S)
        return out

    def close(self):
        try:
            self.zeros()
        finally:
            self.node.destroy_node()
            self.rclpy.try_shutdown()


def preflight(r):
    """Wait for sensors, check battery, wall and free space."""
    r.poll(1.5)
    rear, front = r.ranges()
    r.check_imu()
    print(f'battery {r.battery:.2f} V, wall behind {rear} m, nearest in front {front:.2f} m')
    if math.isfinite(r.battery) and r.battery < MIN_BATTERY_V:
        raise Abort(f'battery {r.battery:.2f} V < {MIN_BATTERY_V} V: charge first')
    if rear is None or not 0.25 <= rear <= 1.5:
        raise Abort('need a flat wall 0.25-1.5 m straight behind the robot')
    if front < 1.0:
        raise Abort(f'need 1 m free in front (nearest {front:.2f} m)')
    return rear


def run_straight(r, p, results):
    for d in STRAIGHT_DUTIES:
        v = straight_cmd(d, p)
        start = r.ranges()[0]
        fwd = r.drive(v, 0.0, STEP_S, 'straight')
        sf = step_speed(fwd)
        back = r.drive(-v, 0.0, STEP_S * 1.5, 'straight', until=start)
        sb = step_speed(back)
        print(f'  straight duty {d:.2f}: forward {sf} m/s, back {sb} m/s')
        results['straight'].append({'duty': d, 'cmd': v, 'fwd': sf, 'back': sb,
                                    'fwd_samples': fwd, 'back_samples': back})


def run_spin(r, p, results):
    sign = 1.0
    for d in SPIN_DUTIES:
        w = spin_cmd(d, p) * sign
        s = r.drive(0.0, w, STEP_S, 'spin')
        rate = step_rate(s)
        print(f'  spin duty {d:.2f} ({"CCW" if sign > 0 else "CW"}): {rate} rad/s')
        results['spin'].append({'duty': d, 'cmd': w, 'rate': rate, 'samples': s})
        sign = -sign


def points(results):
    """(duty, |speed|) and (duty, |rate|) lists from a results dict."""
    st = []
    for s in results['straight']:
        vals = [abs(x) for x in (s['fwd'], s['back']) if x is not None]
        st.append((s['duty'], sum(vals) / len(vals) if vals else None))
    sp = [(s['duty'], abs(s['rate']) if s['rate'] is not None else None)
          for s in results['spin']]
    return st, sp


def report(results, p):
    st, sp = points(results)
    try:
        fit = fit_params(st, sp, p)
    except ValueError as e:
        print(f'FIT FAILED: {e}')
        return 1
    results['fit'] = fit
    print(f"\nreal top speed at max_duty {p['max_duty']}: {fit['top_speed']} m/s,"
          f" top spin {fit['top_spin']} rad/s")
    print('\nPut these in src/jetank_motor_control/config/motor_params.yaml,'
          ' then restart the bring-up:\n')
    print(yaml_block(fit))
    return 0


def cmd_run(args):
    p = load_params(args.params)
    need = max(spin_cmd(d, p) for d in SPIN_DUTIES)
    if not args.skip_spin and need > p['max_angular_velocity']:
        print(f"max_angular_velocity is {p['max_angular_velocity']}, the spin steps need "
              f'{need:.1f}. Set max_angular_velocity: {math.ceil(need)}.0 in {args.params},'
              ' restart the bring-up, then run again (or use --skip-spin).')
        return 2
    if not confirm('3 straight runs (forward ~0.3 m and back) and 3 spins of 3 s'):
        print('not confirmed; nothing was done')
        return 2
    results = {'started': stamp(), 'params': p, 'straight': [], 'spin': [], 'aborted': None}
    r = Runner()
    code = 0

    def on_signal(_s, _f):
        r.stop = True
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, on_signal)
    try:
        preflight(r)
        run_straight(r, p, results)
        if not args.skip_spin:
            run_spin(r, p, results)
    except Abort as e:
        results['aborted'] = str(e)
        print(f'ABORT: {e}')
        code = 2
    finally:
        r.close()
    OUT_DIR.mkdir(exist_ok=True)
    path = OUT_DIR / f'base-calib-{stamp()}.json'
    if code == 0 and not args.skip_spin:
        code = report(results, p)
    path.write_text(json.dumps(results, indent=1))
    print(f'\nsaved {path}')
    return code


def cmd_fit(args):
    results = json.loads(Path(args.file).read_text())
    return report(results, results['params'])


def verify_cmds(p, frac=0.8):
    """Straight speed and spin rate for verify: frac of what the robot can reach."""
    i = p['duty_intercept_straight']
    top_v = p['max_linear_velocity'] * max(0.0, (p['max_duty'] - i) / (1.0 - i))
    return frac * top_v, frac * p['max_angular_velocity']


def cmd_verify(args):
    p = load_params(args.params)
    v, w = verify_cmds(p)
    dist = 0.20
    t_lin, t_ang = dist / v, (math.pi / 2) / w
    if not confirm(f'{v:.3f} m/s for {t_lin:.1f} s (expect {dist:.2f} m), back, and'
                   f' {w:.2f} rad/s for {t_ang:.1f} s each way (expect 90 deg)'):
        print('not confirmed; nothing was done')
        return 2
    r = Runner()
    code = 0

    def on_signal(_s, _f):
        r.stop = True
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, on_signal)
    try:
        start = preflight(r)
        r.drive(v, 0.0, t_lin, 'straight')
        r.poll(0.5)
        end = r.ranges()[0]
        if end is None:
            raise Abort('lost the wall behind the robot')
        moved = end - start
        print(f'  straight: {moved:.3f} m (expect {dist:.2f}, pass +-20 %)')
        r.drive(-v, 0.0, t_lin * 1.5, 'straight', until=start)
        ok = abs(moved - dist) <= 0.2 * dist
        for sign in (1.0, -1.0):
            s = r.drive(0.0, sign * w, t_ang, 'spin', coast=True)
            ang = 0.0
            for (t0, a), (t1, b) in zip(s, s[1:]):
                ang += 0.5 * (a + b) * (t1 - t0)
            deg = math.degrees(ang)
            print(f'  spin {sign * w:+.2f} rad/s: {deg:+.1f} deg'
                  f' (expect {90 * sign:+.0f}, pass +-18)')
            ok = ok and abs(deg - 90 * sign) <= 18
        print('PASS' if ok else 'FAIL')
        code = 0 if ok else 1
    except Abort as e:
        print(f'ABORT: {e}')
        code = 2
    finally:
        r.close()
    return code


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    run = sub.add_parser('run', help='measure and fit (moves the robot)')
    run.add_argument('--params', default=str(PARAMS))
    run.add_argument('--skip-spin', action='store_true', help='straight runs only')
    run.set_defaults(func=cmd_run)
    fit = sub.add_parser('fit', help='re-fit a saved JSON (no motion)')
    fit.add_argument('file')
    fit.set_defaults(func=cmd_fit)
    ver = sub.add_parser('verify', help='check the new values (moves the robot)')
    ver.add_argument('--params', default=str(PARAMS))
    ver.set_defaults(func=cmd_verify)
    return ap


def main(argv=None):
    args = build_parser().parse_args(argv)
    return args.func(args)


if __name__ == '__main__':
    sys.exit(main())
