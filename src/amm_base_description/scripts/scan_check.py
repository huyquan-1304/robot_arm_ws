#!/usr/bin/env python3
"""Kiem tra HUONG lidar: in khoang cach gan nhat o 4 phia cua xe (theo khung lidar_link).

Cach thu: dat 1 vat (hop, chan ghe) cach mui xe ~0.5 m, phia truoc, cac phia khac de trong.
  Dung   : cot "truoc" ~0.3-0.5 m (tru phan lidar nho ra truoc), cac cot khac xa hon
  Nguoc  : vat hien o cot "sau" → lidar quay nguoc 180°, can xoay lidar_link 180° trong URDF
  Lech 90: vat hien o cot "trai" hoac "phai"

Chay (Pi, khi driver lidar dang chay):
  ros2 run amm_base_description scan_check.py

DO GOC MU (vd canh tay che phia sau), them --mu:
  ros2 run amm_base_description scan_check.py --mu
  In cac dai goc lien tiep KHONG co diem hop le hoac co diem gan hon 0.20 m (vat sat lidar).
  Goc theo khung lidar_link: 0° = truoc, 90° = trai, ±180° = sau.
  Dat xe giua phong, xung quanh co tuong/vat trong tam 0.3 den 6 m de cac huong khac deu co diem.
  Moi dong ~1 giay. Dai mu cua canh tay phai giu nguyen giua cac dong.
"""

import sys

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

SECTORS = (('truoc', 0.0), ('trai', math.pi / 2), ('sau', math.pi), ('phai', -math.pi / 2))
HALF_WIDTH = math.radians(15.0)
NEAR = 0.20          # m, diem gan hon muc nay coi nhu bi vat sat lidar che (--mu)
MIN_RUN_DEG = 3.0    # bo qua dai mu hep hon (nhieu le)


class ScanCheck(Node):

    def __init__(self, blind=False):
        super().__init__('scan_check')
        self.n = 0
        self.blind = blind
        self.create_subscription(LaserScan, '/scan', self._cb, qos_profile_sensor_data)

    def _cb(self, m):
        self.n += 1
        if self.n % 5:            # ~1 lan/giay
            return
        if self.blind:
            self._blind(m)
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


    def _blind(self, m):
        """In cac dai goc bi che: khong co diem hop le hoac diem gan hon NEAR."""
        n = len(m.ranges)
        bad = [not (math.isfinite(r) and m.range_min < r < m.range_max) or r < NEAR for r in m.ranges]
        if all(bad) or not any(bad):
            print('Khong co dai mu' if not any(bad) else 'Toan bo tia khong hop le', flush=True)
            return
        # Bat dau tu 1 tia tot de dai vat qua ±180° khong bi cat doi
        start = bad.index(False)
        runs, i = [], 0
        while i < n:
            k = (start + i) % n
            if bad[k]:
                j = i
                while j < n and bad[(start + j) % n]:
                    j += 1
                runs.append(((start + i) % n, j - i))
                i = j
            else:
                i += 1
        deg = math.degrees(m.angle_increment)
        out = []
        for k, length in runs:
            if length * deg < MIN_RUN_DEG:
                continue
            a0 = math.degrees(m.angle_min + k * m.angle_increment)
            a1 = a0 + (length - 1) * deg
            wrap = lambda a: (a + 180.0) % 360.0 - 180.0
            out.append(f'[{wrap(a0):7.1f}°, {wrap(a1):7.1f}°] rong {length * deg:5.1f}°')
        print(' | '.join(out) if out else f'Khong co dai mu rong hon {MIN_RUN_DEG}°', flush=True)


def main():
    rclpy.init()
    node = ScanCheck(blind='--mu' in sys.argv)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
