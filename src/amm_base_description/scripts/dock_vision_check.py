#!/usr/bin/env python3
"""KIEM TRA dock_vision bang thuoc: bat node, lay trung binh N khung, in bang, tat node.

  ros2 run amm_base_description dock_vision_check.py [--frames 30] [--keep]

Can chay truoc: camera (ros2 launch amm_vision vision.launch.py ...) va dock_vision.py.
Xe DUNG YEN trong luc do.

So sanh voi thuoc:
  khe   = tam mat be cach MEP TAM LIDAR theo truc x xe (do tu mep tam lidar toi mat be, tai tam marker)
  ngang = tam mat be lech TRAI (+) / PHAI (-) so voi duong giua xe
  yaw   = xe can xoay bao nhieu do de vuong goc be (+ = trai). Be dat vuong thi gan 0
  2 marker = (chi kieu 2 marker) khoang cach 2 tam marker do duoc, so voi thuoc
Hop: tam hop trong he tay may (x thang ra truoc tu truc J1, y trai +). Vung gap: x 340..360, y -60..+75 mm.
"""

import argparse
import json
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool

REGION_X = (0.340, 0.360)
REGION_Y = (-0.060, 0.075)


class Check(Node):
    def __init__(self):
        super().__init__('dock_vision_check')
        self.frames = []
        self.create_subscription(String, '/dock_vision/ket_qua', lambda m: self.frames.append(json.loads(m.data)), 50)
        self.cli = self.create_client(SetBool, '/dock_vision/enable')

    def enable(self, on, timeout=5.0):
        if not self.cli.wait_for_service(timeout_sec=timeout):
            return False
        fut = self.cli.call_async(SetBool.Request(data=on))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.done()


def stats(v):
    a = np.asarray(v, float)
    return a.mean(), a.std(), a.min(), a.max()


def cluster_boxes(frames, tol=0.03):
    """Gom hop qua cac khung theo (ID, vi tri). Hai hop cung ID o hai cho khac nhau la hai cum."""
    clusters = []   # [id, [x], [y], [xoay], so nhap nhang]
    for fr in frames:
        for b in fr['hop']:
            for c in clusters:
                if c[0] == b['id'] and math.hypot(np.mean(c[1]) - b['x_j1'], np.mean(c[2]) - b['y_j1']) < tol:
                    break
            else:
                c = [b['id'], [], [], [], 0]
                clusters.append(c)
            c[1].append(b['x_j1'])
            c[2].append(b['y_j1'])
            c[3].append(b['xoay_deg'])
            c[4] += int(b['nhap_nhang'])
    return clusters


def main():
    ap = argparse.ArgumentParser(description='Kiem tra dock_vision bang thuoc')
    ap.add_argument('--frames', type=int, default=30)
    ap.add_argument('--timeout', type=float, default=20.0)
    ap.add_argument('--keep', action='store_true', help='khong tat dock_vision khi xong')
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = Check()
    try:
        if not node.enable(True):
            print('Khong goi duoc /dock_vision/enable. dock_vision.py da chay chua?')
            return
        t0 = time.monotonic()
        while len(node.frames) < a.frames and time.monotonic() - t0 < a.timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
        fr = node.frames[:a.frames]
        if not fr:
            print('Khong nhan duoc khung nao. Camera (vision.launch.py) co dang chay?')
            return
        dt = time.monotonic() - t0
        print(f'\n{len(fr)} khung trong {dt:.1f} s | ngoai tham {fr[-1]["ngoai_tham"]} | '
              f'do trung binh {np.mean([f["t_ms"] for f in fr]):.1f} ms/khung')

        print('\n=== TRAM (he xe, tam mat be) ===')
        names = sorted({s['ten'] for f in fr for s in f['tram']})
        if not names:
            print('Khong thay marker tram nao (ID 10 hoac 12).')
        for n in names:
            ss = [s for f in fr for s in f['tram'] if s['ten'] == n]
            both = [s for s in ss if s['du_2']]
            single = any(s.get('mot_marker') for s in ss) and not both
            use = both if both else ss
            if single and all(len(s['ids']) == 1 for s in ss):
                print(f'Tram {n}: 1 marker, thay trong {len(ss)}/{len(fr)} khung')
            else:
                print(f'Tram {n}: thay trong {len(ss)}/{len(fr)} khung, du 2 marker {len(both)} khung'
                      + ('' if both else '  (CHI THAY 1 TRONG 2 MARKER: goc kem tin cay)'))
            for key, label, k, unit in (('khe_lidar_m', 'khe tu mep lidar', 1000, 'mm'),
                                        ('y', 'ngang (trai +)', 1000, 'mm'),
                                        ('yaw_deg', 'yaw can xoay', 1, 'do'),
                                        ('cach_2_marker_m', '2 marker cach', 1000, 'mm')):
                vals = [s[key] for s in use if s.get(key) is not None]
                if vals:
                    m, sd, lo, hi = stats(vals)
                    print(f'   {label:18s} {m * k:8.1f} {unit}   (lech chuan {sd * k:.1f}, {lo * k:.1f} .. {hi * k:.1f})')

        print('\n=== HOP (he tay may, tam hop) ===')
        cl = cluster_boxes(fr)
        if not cl:
            print('Khong thay marker hop nao.')
        for mid, xs, ys, yaws, amb in sorted(cl, key=lambda c: abs(np.mean(c[2]))):
            x, y = np.mean(xs), np.mean(ys)
            inside = REGION_X[0] <= x <= REGION_X[1] and REGION_Y[0] <= y <= REGION_Y[1]
            print(f'ID {mid}: x {x * 1000:6.1f} y {y * 1000:+6.1f} mm (lech chuan {np.std(xs) * 1000:.1f}, '
                  f'{np.std(ys) * 1000:.1f}) xoay {np.mean(yaws):+5.1f} do | {len(xs)}/{len(fr)} khung'
                  + (f' | nhap nhang {amb}' if amb else '') + (' | TRONG vung gap' if inside else ''))
        # 18/12/2026: do cao tam marker hop (he tay may) de phan biet tang 1 / tang 2 khi xep chong (cach 40 mm)
        zs = {}
        for f in fr:
            for m in f.get('marker', []):
                if m.get('loai') == 'hop':
                    zs.setdefault(m['id'], []).append(m['z'])
        for mid, z in sorted(zs.items()):
            print(f'   ID {mid}: z tam marker {np.mean(z) * 1000:6.1f} mm (lech chuan {np.std(z) * 1000:.1f}, '
                  f'{min(z) * 1000:.1f} .. {max(z) * 1000:.1f}, {len(z)} lan)')
        if cl:
            pick = min(cl, key=lambda c: abs(np.mean(c[2])))
            print(f'Luat A (|y| nho nhat): chon ID {pick[0]} o y {np.mean(pick[2]) * 1000:+.1f} mm. '
                  f'Xe can dich ngang {np.mean(pick[2]) * 1000 - 7.5:+.1f} mm, tien {(np.mean(pick[1]) - 0.350) * 1000:+.1f} mm')
    finally:
        if not a.keep:
            node.enable(False)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
