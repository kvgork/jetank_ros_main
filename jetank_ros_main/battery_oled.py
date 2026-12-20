#!/usr/bin/env python3
"""
Show battery level and servo status on the 128x32 SSD1306 OLED on the back.

Listens to /battery_state (pack voltage from the INA219, published by
robot_controller; read from the INA219 directly while that is silent, so the
battery shows from boot) and /diagnostics (the servo driver's 1 Hz
``jetank_servo_bus`` status; while no arm driver runs it pings the servos
itself, read-only) and redraws every few seconds: voltage, an
estimated percentage (label CHARGE instead of BATTERY while
``power_supply_status`` says charging), a thin fill bar, and how many servos answer plus their
lowest voltage. The percentage is a rough estimate from a typical 3S Li-ion
resting-voltage curve; it reads low while the motors draw current.

The OLED sits on I2C bus 7 at 0x3C (vault: jetank-hardware-peripherals),
written through /dev/i2c-7 directly so no extra Python package is needed.
"""

import ctypes
import fcntl
import math
import os
import select
import termios
import time
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from PIL import Image, ImageDraw, ImageFont

WIDTH, HEIGHT = 128, 32
I2C_SLAVE = 0x0703
I2C_RDWR = 0x0707
I2C_M_RD = 0x0001
INA219_ADDR = 0x41
SERVO_PORT = '/dev/ttyTHS1'
SERVO_IDS = (1, 2, 3, 4, 5)
SERVO_READ_TIMEOUT = 0.02
STALE_SEC = 15.0
SERVO_SEEN_SEC = 1.0  # a servo counts as answering if heard from this recently

# Per-cell resting voltage -> percent (typical Li-ion curve), 3 cells.
_CELL_CURVE = [(3.30, 0), (3.50, 8), (3.60, 18), (3.70, 30), (3.80, 45),
               (3.90, 60), (4.00, 75), (4.10, 87), (4.20, 100)]


def percent_from_voltage(volts, cells=3):
    """Estimated charge 0-100 for a pack voltage; None when unknown."""
    if volts is None or not math.isfinite(volts):
        return None
    v = volts / cells
    if v <= _CELL_CURVE[0][0]:
        return 0
    for (v0, p0), (v1, p1) in zip(_CELL_CURVE, _CELL_CURVE[1:]):
        if v <= v1:
            return round(p0 + (p1 - p0) * (v - v0) / (v1 - v0))
    return 100


def servo_summary(status):
    """(answering, total, min volts or None, fault) from a jetank_servo_bus status."""
    kv = {v.key: v.value for v in status.values}
    ids = sorted({k.split('.')[0] for k in kv if k.startswith('servo') and '.' in k})
    alive, volts = 0, []
    for sid in ids:
        try:
            if float(kv.get(f'{sid}.last_seen_age_s', 'inf')) < SERVO_SEEN_SEC:
                alive += 1
                volts.append(float(kv[f'{sid}.voltage_v']))
        except (KeyError, ValueError):
            pass
    return alive, len(ids), (min(volts) if volts else None), kv.get('fault') == 'true'


def servo_line(summary):
    """Bottom text line for a servo_summary() result, None (no status) or 'busy'."""
    if summary is None:
        return 'SERVOS  no status'
    if summary == 'busy':
        return 'SERVOS  port busy'
    alive, total, vmin, fault = summary
    text = f'SERVOS {alive}/{total}'
    if fault:
        return text + '  FAULT'
    return text + (f'  {vmin:.1f} V' if vmin is not None else '')


def render(volts, pct, servos=None, charging=False):
    """Draw the screen and return it in SSD1306 page order (512 bytes)."""
    img = Image.new('1', (WIDTH, HEIGHT))
    d = ImageDraw.Draw(img)
    font = ImageFont.load_default()
    if pct is None:
        d.text((2, 0), 'BATTERY  --.- V', font=font, fill=1)
    else:
        label = 'CHARGE ' if charging else 'BATTERY'
        d.text((2, 0), f'{label} {volts:5.2f} V  {pct:3d}%', font=font, fill=1)
        d.rectangle((2, 12, 125, 16), outline=1)
        d.rectangle((3, 13, 3 + round(121 * pct / 100), 15), fill=1)
    d.text((2, 20), servo_line(servos), font=font, fill=1)
    px = img.load()
    out = bytearray()
    for page in range(HEIGHT // 8):
        for x in range(WIDTH):
            out.append(sum((px[x, page * 8 + b] & 1) << b for b in range(8)))
    return bytes(out)


class _I2cMsg(ctypes.Structure):
    _fields_ = [('addr', ctypes.c_uint16), ('flags', ctypes.c_uint16),
                ('len', ctypes.c_uint16), ('buf', ctypes.POINTER(ctypes.c_uint8))]


class _I2cRdwr(ctypes.Structure):
    _fields_ = [('msgs', ctypes.POINTER(_I2cMsg)), ('nmsgs', ctypes.c_uint32)]


def ina219_volts(fd, addr=INA219_ADDR):
    """
    Pack voltage from the INA219 bus-voltage register (0x02, 4 mV/LSB).

    One combined write+read transaction, so it cannot interleave with
    robot_controller reading the same chip.
    """
    reg = (ctypes.c_uint8 * 1)(0x02)
    data = (ctypes.c_uint8 * 2)()
    msgs = (_I2cMsg * 2)(_I2cMsg(addr, 0, 1, reg), _I2cMsg(addr, I2C_M_RD, 2, data))
    fcntl.ioctl(fd, I2C_RDWR, _I2cRdwr(msgs, 2))
    return ((data[0] << 8 | data[1]) >> 3) * 0.004


def servo_read_packet(sid, addr=56, n=8):
    """SCS READ instruction for ``n`` registers from ``addr`` (56 = pos..temperature)."""
    body = bytes([sid, 4, 0x02, addr, n])
    return b'\xff\xff' + body + bytes([(~sum(body)) & 0xFF])


def servo_volts_from_reply(rx, sid, sent=b''):
    """Voltage (V) from a reply to servo_read_packet(sid), or None when invalid."""
    skip = len(sent) if sent and rx.startswith(sent) else 0  # half-duplex echo
    start = rx.find(b'\xff\xff' + bytes([sid]), skip)
    if start < 0 or len(rx) < start + 4:
        return None
    pkt = rx[start + 2:start + 4 + rx[start + 3]]  # id, len, err, 8 params, checksum
    if len(pkt) != 12 or (~sum(pkt[:-1])) & 0xFF != pkt[-1]:
        return None
    return pkt[9] / 10.0


def driver_owns_servo_port():
    """Tell whether a ros2_control_node (the arm driver, owner of the servo port) runs."""
    for cmdline in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            if b'ros2_control_node' in cmdline.read_bytes():
                return True
        except OSError:
            continue
    return False


def poll_servos(port=SERVO_PORT, ids=SERVO_IDS):
    """
    Read-only: ping each servo for its voltage; servo_summary-style tuple.

    Raises OSError when the port cannot be opened (e.g. held exclusively).
    """
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attr = termios.tcgetattr(fd)
        attr[0] = attr[1] = attr[3] = 0                       # raw: no i/o/local flags
        attr[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attr[4] = attr[5] = termios.B1000000
        termios.tcsetattr(fd, termios.TCSANOW, attr)
        volts = []
        for sid in ids:
            pkt = servo_read_packet(sid)
            termios.tcflush(fd, termios.TCIOFLUSH)
            os.write(fd, pkt)
            rx, end = b'', time.monotonic() + SERVO_READ_TIMEOUT
            while (v := servo_volts_from_reply(rx, sid, pkt)) is None:
                left = end - time.monotonic()
                if left <= 0 or not select.select([fd], [], [], left)[0]:
                    break
                rx += os.read(fd, 64)
            if v is not None:
                volts.append(v)
        return len(volts), len(ids), (min(volts) if volts else None), False
    finally:
        os.close(fd)


class Ssd1306:
    """Minimal write-only SSD1306 128x32 driver over /dev/i2c-N."""

    def __init__(self, bus=7, addr=0x3C):
        self._fd = os.open(f'/dev/i2c-{bus}', os.O_RDWR)
        fcntl.ioctl(self._fd, I2C_SLAVE, addr)
        self._cmd(0xAE, 0xD5, 0x80, 0xA8, HEIGHT - 1, 0xD3, 0x00, 0x40,
                  0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x02, 0x81, 0x8F,
                  0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF)

    def _cmd(self, *c):
        os.write(self._fd, bytes([0x00, *c]))

    def show(self, frame):
        self._cmd(0x21, 0, WIDTH - 1, 0x22, 0, HEIGHT // 8 - 1)
        for i in range(0, len(frame), 32):
            os.write(self._fd, b'\x40' + frame[i:i + 32])

    def close(self):
        try:
            self.show(bytes(WIDTH * HEIGHT // 8))
            self._cmd(0xAE)  # display off
        finally:
            os.close(self._fd)


class BatteryOled(Node):
    """Redraw battery level and servo status on the OLED every ``period_sec``."""

    def __init__(self):
        super().__init__('battery_oled')
        self.declare_parameter('i2c_bus', 7)
        self.declare_parameter('period_sec', 5.0)
        bus = self.get_parameter('i2c_bus').value
        self._oled = Ssd1306(bus)
        # Fallback when robot_controller (bring-up) is not publishing /battery_state.
        self._ina_fd = os.open(f'/dev/i2c-{bus}', os.O_RDWR)
        self._volts = None
        self._charging = False
        self._stamp = 0.0
        self._servos = None
        self._servo_stamp = 0.0
        self.create_subscription(BatteryState, '/battery_state', self._on_battery, 10)
        self.create_subscription(DiagnosticArray, '/diagnostics', self._on_diag, 10)
        self._status_pub = self.create_publisher(String, '~/servo_status', 10)
        self.create_timer(self.get_parameter('period_sec').value, self._draw)
        self._draw()

    def _on_battery(self, msg):
        self._volts = msg.voltage if msg.present else None
        self._charging = msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING
        self._stamp = time.monotonic()

    def _on_diag(self, msg):
        for status in msg.status:
            if status.name == 'jetank_servo_bus':
                self._servos = servo_summary(status)
                self._servo_stamp = time.monotonic()

    def _draw(self):
        now = time.monotonic()
        charging = self._charging
        volts = self._volts if now - self._stamp < STALE_SEC else None
        if volts is None:
            charging = False
            try:
                volts = ina219_volts(self._ina_fd)
            except OSError:
                volts = None
        # A fault is latched by the driver and it stops publishing: keep showing it.
        servos = self._servos
        if servos and not servos[3] and now - self._servo_stamp >= STALE_SEC:
            servos = None
        if servos is None and not driver_owns_servo_port():
            try:
                servos = poll_servos()
            except OSError:
                servos = 'busy'
        self._status_pub.publish(String(data=servo_line(servos)))
        try:
            self._oled.show(render(volts, percent_from_voltage(volts), servos,
                                   charging and volts is not None))
        except OSError as e:
            self.get_logger().warn(f'OLED write failed: {e}', throttle_duration_sec=60.0)

    def destroy_node(self):
        self._oled.close()
        os.close(self._ina_fd)
        super().destroy_node()


def main():
    rclpy.init()
    node = BatteryOled()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
