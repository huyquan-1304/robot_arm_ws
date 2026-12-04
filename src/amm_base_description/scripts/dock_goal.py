#!/usr/bin/env python3
"""Toi dich CHINH XAC bang 2 buoc: Nav2 toi DIEM CHO, roi tiep can ngan bang goto_test (vong kin theo AMCL).

  Buoc 1  Nav2 (chay thang doan dai) → diem cho, cach dich `--pre` (0.4 m), CUNG HUONG voi dich.
          Moi lan xoay lon xay ra o diem cho (cho thoang). Dung sai Nav2 rong (nav2.yaml: 5 cm, 0.05 rad).
  Buoc 2  Kiem tra: AMCL so voi diem cho phai trong ±--win_mm (100 mm) va ±--win_deg (5°).
          Ngoai vung: gui lai Nav2 (toi da --retry lan), van ngoai thi DUNG va bao loi.
  Buoc 3  goto_test.py goto (--pose map) di <= 0.5 m vao dich, gan nhu khong xoay,
          dung sai --tol_mm (5 mm) va --tol_deg (0.5°). goto_test co vmin de thang vung chet dong co.

Ly do (xe that 04/12/2026, map amm_lab3): Nav2 MPPI can chinh sat dich rat cham (lenh nho duoi vung chet
dong co, xoay xong dung doi), ve home mat 210 s, 12 lan phuc hoi. goto_test --pose map bai square_holo
0.5 m lech 1-2 mm (do thuoc). 0.5 m = quang di ngang da kiem chung (bai hinh vuong 50 cm).

  ros2 run amm_base_description dock_goal.py X Y YAW [tuy chon]
    X Y (m), YAW (do) cua DICH tren ban do (frame map)
  Tuy chon (dat TRUOC --ros-args):
    --approach thang | trai | phai   cach xe vao dich tu diem cho (mac dinh thang)
         thang: diem cho sau dich, xe TIEN vao   (can cho trong sau dich)
         trai : diem cho ben PHAI dich, xe di ngang sang TRAI vao
         phai : diem cho ben TRAI dich, xe di ngang sang PHAI vao
    --pre 0.4        khoang cach diem cho → dich (m), toi da 0.5
    --tol_mm 5  --tol_deg 0.5  --vmax 0.05    dung sai va toc do buoc 3 (goto_test)
    --win_mm 100  --win_deg 5  --retry 2      vung chap nhan diem cho

  VI DU (map amm_lab3: trong ben trai home 1.09 m, sau home chi 0.57 m):
    ros2 run amm_base_description dock_goal.py 0 0 0 --approach phai           # ve home
    ros2 run amm_base_description dock_goal.py 1.5 0 0                         # tien vao (1.5, 0)
  MO PHONG: them --ros-args -p use_sim_time:=true vao CUOI lenh (duoc chuyen tiep cho goto_test)

Can: navigation.launch.py dang chay. TAT teleop.
LOG: ~/dock_log_<thoi gian>.csv
"""

import argparse
import csv
import math
import os
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def pre_pose(x, y, yaw, approach, d):
    """Diem cho, cung huong voi dich."""
    c, s = math.cos(yaw), math.sin(yaw)
    if approach == 'thang':        # xe tien d de toi dich: diem cho o phia sau
        return x - d * c, y - d * s, yaw
    if approach == 'trai':         # xe di ngang sang trai: diem cho o ben phai dich
        return x + d * s, y - d * c, yaw
    return x - d * s, y + d * c, yaw   # 'phai': diem cho o ben trai dich


def in_frame(pose, ref):
    """pose (map) trong khung xe tai ref: (doc, ngang, dyaw)."""
    dx, dy = pose[0] - ref[0], pose[1] - ref[1]
    c, s = math.cos(ref[2]), math.sin(ref[2])
    return c * dx + s * dy, -s * dx + c * dy, wrap(pose[2] - ref[2])


class Dock(Node):
    def __init__(self):
        super().__init__('dock_goal')
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return None
        tr = t.transform
        return (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))

    def wait(self, sec):
        end = time.monotonic() + sec
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def spin_until(self, fut):
        while rclpy.ok() and not fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result()

    def nav(self, x, y, yaw):
        g = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = x, y
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        g.pose = ps
        h = self.spin_until(self.client.send_goal_async(g))
        if h is None or not h.accepted:
            return False
        res = h.get_result_async()
        try:
            self.spin_until(res)
        except KeyboardInterrupt:
            self.spin_until(h.cancel_goal_async())
            raise
        return res.result().status == GoalStatus.STATUS_SUCCEEDED


def fmt(e):
    return f'doc {e[0] * 1000:+6.1f} mm, ngang {e[1] * 1000:+6.1f} mm, goc {math.degrees(e[2]):+5.2f}°'


def main():
    ros_args = sys.argv[sys.argv.index('--ros-args'):] if '--ros-args' in sys.argv else []
    ap = argparse.ArgumentParser(description='Nav2 toi diem cho, roi tiep can chinh xac bang goto_test')
    ap.add_argument('x', type=float)
    ap.add_argument('y', type=float)
    ap.add_argument('yaw', type=float, help='do')
    ap.add_argument('--approach', choices=['thang', 'trai', 'phai'], default='thang')
    ap.add_argument('--pre', type=float, default=0.4)
    ap.add_argument('--tol_mm', type=float, default=5.0)
    ap.add_argument('--tol_deg', type=float, default=0.5)
    ap.add_argument('--vmax', type=float, default=0.05)
    ap.add_argument('--win_mm', type=float, default=100.0)
    ap.add_argument('--win_deg', type=float, default=5.0)
    ap.add_argument('--retry', type=int, default=2)
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if not 0.05 <= a.pre <= 0.5:
        ap.error('--pre phai trong 0.05 .. 0.5 m (quang di ngang da kiem chung 0.5 m)')

    target = (a.x, a.y, math.radians(a.yaw))
    pre = pre_pose(*target, a.approach, a.pre)
    rclpy.init(args=sys.argv)
    node = Dock()
    t_start = time.monotonic()
    row = {'x': a.x, 'y': a.y, 'yaw_deg': a.yaw, 'approach': a.approach, 'pre_m': a.pre}
    ok = False
    try:
        print(f'Dich ({a.x:.3f}, {a.y:.3f}, {a.yaw:.1f}°) | vao {a.approach} | diem cho '
              f'({pre[0]:.3f}, {pre[1]:.3f}, {math.degrees(pre[2]):.1f}°)')
        if not node.client.wait_for_server(timeout_sec=30.0):
            print('Khong thay navigate_to_pose. navigation.launch.py da chay chua?')
            return
        node.wait(1.0)

        # Buoc 1 + 2: Nav2 toi diem cho, kiem tra vung chap nhan
        e = None
        t1 = time.monotonic()
        for k in range(1 + a.retry):
            print(f'[1] Nav2 → diem cho (lan {k + 1})')
            nav_ok = node.nav(*pre)
            node.wait(1.0)
            p = node.pose()
            if p is None:
                print('    Khong doc duoc TF map → base_footprint')
                continue
            e = in_frame(p, pre)
            inside = math.hypot(e[0], e[1]) * 1000 <= a.win_mm and abs(math.degrees(e[2])) <= a.win_deg
            print(f'    Nav2 {"DAT" if nav_ok else "LOI"} | AMCL so voi diem cho: {fmt(e)} | '
                  f'{"trong" if inside else "NGOAI"} vung ±{a.win_mm:.0f} mm ±{a.win_deg:.0f}°')
            if inside:
                break
        else:
            print(f'DUNG: sau {1 + a.retry} lan xe van ngoai vung chap nhan quanh diem cho. Khong tiep can.')
            row.update(ket_qua='LOI_DIEM_CHO')
            return
        row.update(t_nav_s=round(time.monotonic() - t1, 1), cho_doc=e[0], cho_ngang=e[1],
                   cho_dyaw_deg=math.degrees(e[2]))

        # Buoc 3: tiep can bang goto_test, dich tinh trong khung xe hien tai
        rel = in_frame(target, p)
        print(f'[3] Tiep can: goto_test goto {rel[0]:+.3f} {rel[1]:+.3f} {math.degrees(rel[2]):+.2f}° (--pose map)')
        if math.hypot(rel[0], rel[1]) > a.pre + a.win_mm / 1000.0 + 0.01:
            print('DUNG: quang tiep can vuot gioi han. Khong chay.')
            row.update(ket_qua='LOI_QUANG')
            return
        cmd = ['ros2', 'run', 'amm_base_description', 'goto_test.py', 'goto',
               f'{rel[0]:.4f}', f'{rel[1]:.4f}', f'{math.degrees(rel[2]):.3f}',
               '--pose', 'map', '--tol_mm', str(a.tol_mm), '--tol_deg', str(a.tol_deg),
               '--vmax', str(a.vmax), '--timeout', '30', '--pause', '0.5'] + ros_args
        t3 = time.monotonic()
        rc = subprocess.call(cmd)
        row['t_tiep_can_s'] = round(time.monotonic() - t3, 1)

        node.wait(1.5)
        p = node.pose()
        if p is None:
            print('Khong doc duoc vi tri cuoi')
            row.update(ket_qua='LOI_TF')
            return
        ef = in_frame(p, target)
        ok = rc == 0
        print('\n================ KET QUA DOCK ================')
        print(f'AMCL so voi dich: {fmt(ef)}   (doc + = vuot qua dich, ngang + = lech trai)')
        print(f'Thoi gian: Nav2 {row["t_nav_s"]} s | tiep can {row["t_tiep_can_s"]} s | '
              f'tong {time.monotonic() - t_start:.1f} s (dong ho that)')
        print('Do bang thuoc 2 goc xe so voi dau bang keo cua dich.')
        print('==============================================')
        row.update(ket_qua='DAT' if ok else 'LOI_GOTO', cuoi_doc=ef[0], cuoi_ngang=ef[1],
                   cuoi_dyaw_deg=math.degrees(ef[2]))
    except KeyboardInterrupt:
        print('\nCtrl+C: dung')
        row.setdefault('ket_qua', 'HUY')
    finally:
        row['t_tong_s'] = round(time.monotonic() - t_start, 1)
        path = os.path.expanduser(f'~/dock_log_{time.strftime("%Y%m%d_%H%M%S")}.csv')
        cols = ['x', 'y', 'yaw_deg', 'approach', 'pre_m', 'ket_qua', 't_nav_s', 'cho_doc', 'cho_ngang',
                'cho_dyaw_deg', 't_tiep_can_s', 'cuoi_doc', 'cuoi_ngang', 'cuoi_dyaw_deg', 't_tong_s']
        with open(path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(cols)
            w.writerow([round(row[c], 4) if isinstance(row.get(c), float) else row.get(c, '') for c in cols])
        print(f'Log: {path}')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
