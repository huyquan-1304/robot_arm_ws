#!/usr/bin/env python3
"""Kiem tra HUONG lidar: in khoang cach gan nhat o 4 phia cua xe (theo khung lidar_link).

Cach thu: dat 1 vat (hop, chan ghe) cach mui xe ~0.5 m, phia truoc, cac phia khac de trong.
  Dung   : cot "truoc" ~0.3-0.5 m (tru phan lidar nho ra truoc), cac cot khac xa hon
  Nguoc  : vat hien o cot "sau" → lidar quay nguoc 180°, can xoay lidar_link 180° trong URDF
  Lech 90: vat hien o cot "trai" hoac "phai"

Chay (Pi, khi driver lidar dang chay):
  ros2 run amm_base_description scan_check.py
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

SECTORS = (('truoc', 0.0), ('trai', math.pi / 2), ('sau', math.pi), ('phai', -math.pi / 2))
HALF_WIDTH = math.radians(15.0)


class ScanCheck(Node):

    def __init__(self):
        super().__init__('scan_check')
        self.n = 0
        self.create_subscription(LaserScan, '/scan', self._cb, qos_profile_sensor_data)

    def _cb(self, m):
        self.n += 1
        if self.n % 5:            # ~1 lan/giay
            return
        best = {k: float('inf') for k, _ in SECTORS}
        valid = 0
        for i, r in enumerate(m.ranges):
            if not (math.isfinite(r) and m.range_min < r < m.range_max):
                continue
            valid += 1
            a = m.angle_min + i * m.angle_increment
            for k, c in SECTORS:
                if abs(math.atan2(math.sin(a - c), math.cos(a - c))) < HALF_WIDTH:
                    best[k] = min(best[k], r)
        cols = '  '.join(f'{k} {best[k]:5.2f} m' for k, _ in SECTORS)
        print(f'{cols}  | {valid}/{len(m.ranges)} tia hop le | frame {m.header.frame_id}', flush=True)


def main():
    rclpy.init()
    node = ScanCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
