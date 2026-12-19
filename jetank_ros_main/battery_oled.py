#!/usr/bin/env python3
"""
Show the battery level on the 128x32 SSD1306 OLED on the JeTank's back.

Listens to /battery_state (pack voltage from the INA219, published by
robot_controller) and redraws every few seconds: voltage, an estimated
percentage and a fill bar. The percentage is a rough estimate from a typical
3S Li-ion resting-voltage curve; it reads low while the motors draw current.

The OLED sits on I2C bus 7 at 0x3C (vault: jetank-hardware-peripherals),
written through /dev/i2c-7 directly so no extra Python package is needed.
"""

import fcntl
import math
import os
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

from PIL import Image, ImageDraw, ImageFont

WIDTH, HEIGHT = 128, 32
I2C_SLAVE = 0x0703
STALE_SEC = 15.0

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


def render(volts, pct):
    """Draw the screen and return it in SSD1306 page order (512 bytes)."""
    img = Image.new('1', (WIDTH, HEIGHT))
    d = ImageDraw.Draw(img)
    font = ImageFont.load_default()
    if pct is None:
        d.text((2, 2), 'BATTERY  --.- V', font=font, fill=1)
        d.text((2, 18), 'no reading', font=font, fill=1)
    else:
        d.text((2, 2), f'BATTERY {volts:5.2f} V  {pct:3d}%', font=font, fill=1)
        d.rectangle((2, 18, 125, 29), outline=1)
        d.rectangle((4, 20, 4 + round(119 * pct / 100), 27), fill=1)
    px = img.load()
    out = bytearray()
    for page in range(HEIGHT // 8):
        for x in range(WIDTH):
            out.append(sum((px[x, page * 8 + b] & 1) << b for b in range(8)))
    return bytes(out)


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
    """Redraw the battery level on the OLED every ``period_sec``."""

    def __init__(self):
        super().__init__('battery_oled')
        self.declare_parameter('i2c_bus', 7)
        self.declare_parameter('period_sec', 5.0)
        self._oled = Ssd1306(self.get_parameter('i2c_bus').value)
        self._volts = None
        self._stamp = 0.0
        self.create_subscription(BatteryState, '/battery_state', self._on_battery, 10)
        self.create_timer(self.get_parameter('period_sec').value, self._draw)
        self._draw()

    def _on_battery(self, msg):
        self._volts = msg.voltage if msg.present else None
        self._stamp = time.monotonic()

    def _draw(self):
        volts = self._volts if time.monotonic() - self._stamp < STALE_SEC else None
        try:
            self._oled.show(render(volts, percent_from_voltage(volts)))
        except OSError as e:
            self.get_logger().warn(f'OLED write failed: {e}', throttle_duration_sec=60.0)

    def destroy_node(self):
        self._oled.close()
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
