#!/usr/bin/env python3
"""Toi dich CHINH XAC bang 2 buoc: Nav2 toi DIEM CHO, roi tiep can ngan vong kin theo AMCL.

  Buoc 1  Nav2 (chay thang doan dai) → diem cho, cach dich `--pre` (0.4 m), CUNG HUONG voi dich.
          Moi lan xoay lon xay ra o diem cho (cho thoang). Dung sai Nav2 rong (nav2.yaml: 5 cm, 0.05 rad).
  Buoc 2  Kiem tra: AMCL so voi diem cho phai trong ±--win_mm (100 mm) va ±--win_deg (5°).
          Ngoai vung: gui lai Nav2 (toi da --retry lan), van ngoai thi DUNG va bao loi.
  Buoc 3  Tiep can <= 0.5 m vao dich, gan nhu khong xoay, dung sai --tol_mm (5 mm) va --tol_deg (0.5°).
          Cung luat dieu khien voi goto_test.py (bien dang toc do sqrt(2·a·d), vmin thang vung chet),
          phan hoi TF map → base_footprint (AMCL), chay NGAY trong node nay (04/12: ban dau goi
          goto_test bang tien trinh rieng, mat 3-4 s khoi dong giua 2 buoc).
  Buoc 4  Toi dich: goi AMCL cap nhat tai cho (/request_nomotion_update) toi khi vi tri on dinh,
          con lech qua dung sai thi tiep can lai (toi da --refine lan).
          Ly do (xe that 04/12, 3 vong 2 m va ve home, vao ngang 0.38 m): AMCL chi cap nhat moi 5 cm,
          luc xe dung chua sua het phan truot ngang. Xe that lech trai 3 cm, AMCL bao 3-9 mm. Cap nhat
          tai cho 12 lan, AMCL tu dich trai 0.003 → 0.014 → 0.019 m, goc -0.02 → -0.79°.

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
    --tol_mm 5  --tol_deg 0.5  --vmax 0.08    dung sai va toc do buoc 3
    --win_mm 100  --win_deg 5  --retry 2      vung chap nhan diem cho
    --check_mm 10  --check_deg 1              nguong bao loi cuoi (sau --refine lan tiep can lai)

  VI DU (map amm_lab3: trong ben trai home 1.09 m, sau home chi 0.57 m):
    ros2 run amm_base_description dock_goal.py 0 0 0 --approach phai           # ve home
    ros2 run amm_base_description dock_goal.py 1.5 0 0                         # tien vao (1.5, 0)
  MO PHONG: them --ros-args -p use_sim_time:=true vao CUOI lenh

Can: navigation.launch.py dang chay. TAT teleop.
LOG: ~/dock_log_<thoi gian>.csv
"""

import argparse
import csv
import math
import os
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_srvs.srv import Empty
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
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.nomo = self.create_client(Empty, '/request_nomotion_update')
        self.cmd = [0.0, 0.0, 0.0]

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

    def send(self, vx, vy, wz, acc, alpha, dt):
        """Gioi han gia toc (nhu goto_test) roi phat /cmd_vel (TwistStamped, qua collision_monitor)."""
        lim = (acc * dt, acc * dt, alpha * dt)
        self.cmd = [c + max(-l, min(l, g - c)) for c, g, l in zip(self.cmd, (vx, vy, wz), lim)]
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x, m.twist.linear.y, m.twist.angular.z = self.cmd
        self.pub.publish(m)

    def stop(self):
        self.cmd = [0.0, 0.0, 0.0]
        for _ in range(5):
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'base_footprint'
            self.pub.publish(m)
            rclpy.spin_once(self, timeout_sec=0.02)

    def approach(self, target, o):
        """Vong kin theo AMCL toi target (map). Cung luat voi goto_test._tick. Tra ve (dat, thoi gian)."""
        dt = 0.02
        tol, tol_yaw = o.tol_mm / 1000.0, math.radians(o.tol_deg)
        t0 = time.monotonic()
        t_in = None
        nxt = t0
        while rclpy.ok():
            nxt += dt
            rclpy.spin_once(self, timeout_sec=max(0.0, nxt - time.monotonic()))
            while time.monotonic() < nxt:
                rclpy.spin_once(self, timeout_sec=max(0.0, nxt - time.monotonic()))
            p = self.pose()
            if p is None:
                continue
            bx, by, _ = in_frame((target[0], target[1], 0.0), p)   # dich trong khung xe
            d = math.hypot(bx, by)
            eyaw = wrap(target[2] - p[2])
            v = min(o.vmax, math.sqrt(2.0 * o.acc * 0.8 * d), 1.5 * d)
            v = max(v, o.vmin) if d > tol * o.stop_frac else 0.0
            w = min(o.wmax, math.sqrt(2.0 * o.alpha * 0.8 * abs(eyaw)), 2.0 * abs(eyaw))
            if abs(eyaw) > tol_yaw / 3.0 and d <= tol:
                w = max(w, 0.02)
            vx, vy = (v * bx / d, v * by / d) if d > 1e-6 else (0.0, 0.0)
            self.send(vx, vy, math.copysign(w, eyaw), o.acc, o.alpha, dt)
            now = time.monotonic()
            if d <= tol and abs(eyaw) <= tol_yaw:
                if t_in is None:
                    t_in = now
                elif now - t_in > 0.3:
                    self.stop()
                    return True, now - t0
            else:
                t_in = None
            if now - t0 > o.timeout:
                self.stop()
                print(f'    Qua {o.timeout:.0f} s chua toi (con {d * 1000:.0f} mm, {math.degrees(eyaw):.1f}°)')
                return False, now - t0
        self.stop()
        return False, time.monotonic() - t0

    def settle_amcl(self, max_n, period=0.3, eps_mm=2.0, eps_deg=0.1):
        """Goi AMCL cap nhat tai cho toi khi vi tri doi < eps 2 lan lien tiep. Tra ve (so lan, do doi tong).

        Khong cho phan hoi cua service (AMCL doi khi khong tra loi kip, client cho mai): gui roi doi period.
        """
        if not self.nomo.service_is_ready():
            self.nomo.wait_for_service(timeout_sec=1.0)
        if not self.nomo.service_is_ready():
            print('    Khong thay /request_nomotion_update (AMCL chua chay?)')
            return 0, (0.0, 0.0, 0.0)
        p0 = prev = self.pose()
        calm = 0
        n = 0
        for n in range(1, max_n + 1):
            self.nomo.call_async(Empty.Request())
            self.wait(period)
            p = self.pose()
            if p is None or prev is None:
                prev = p
                continue
            dd = math.hypot(p[0] - prev[0], p[1] - prev[1]) * 1000
            da = abs(math.degrees(wrap(p[2] - prev[2])))
            prev = p
            calm = calm + 1 if dd < eps_mm and da < eps_deg else 0
            if calm >= 2:
                break
        if p0 is None or prev is None:
            return n, (0.0, 0.0, 0.0)
        return n, (prev[0] - p0[0], prev[1] - p0[1], wrap(prev[2] - p0[2]))

    def nav(self, x, y, yaw, on_dist=None):
        """on_dist(m): goi moi lan Nav2 bao quang duong con lai (feedback). Khong duoc spin trong ham nay."""
        g = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = x, y
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        g.pose = ps
        cb = (lambda fb: on_dist(fb.feedback.distance_remaining)) if on_dist else None
        tk = getattr(self, 'thoat', None)
        go_max = getattr(getattr(tk, 'a', None), 'go_ket_max', 2) if tk is not None else 0
        for lan in range(go_max + 1):
            if tk is not None:
                tk.reset_rung()
            g.pose.header.stamp = self.get_clock().now().to_msg()
            h = self.spin_until(self.client.send_goal_async(g, feedback_callback=cb))
            if h is None or not h.accepted:
                return False
            if tk is not None:
                tk.bat_dau_chang()
            res = h.get_result_async()
            go_lai = False
            try:
                while rclpy.ok() and not res.done():
                    rclpy.spin_once(self, timeout_sec=0.05)
                    # 21/12/2026: xe xoay qua lai tai cho gan dich (dich sau lung, RPP ±180 do) → huy Nav2, tu ve dich
                    # (thoat_ket.ThoatKet.rung_dich / ve_dich)
                    if tk is not None and tk.rung_dich((x, y, yaw)):
                        self.spin_until(h.cancel_goal_async())
                        return tk.ve_dich((x, y, yaw))
                    # 22/12/2026 GD4: Safety chan lenh xoay tai cho giua chang → huy, di ngang / cheo, gui lai
                    if tk is not None and lan < go_max and tk.ket_giua((x, y, yaw)):
                        self.spin_until(h.cancel_goal_async())
                        tk.go_ket((x, y, yaw))
                        go_lai = True
                        break
            except KeyboardInterrupt:
                self.spin_until(h.cancel_goal_async())
                raise
            if not go_lai:
                return res.result().status == GoalStatus.STATUS_SUCCEEDED
        return False


def fmt(e):
    return f'doc {e[0] * 1000:+6.1f} mm, ngang {e[1] * 1000:+6.1f} mm, goc {math.degrees(e[2]):+5.2f}°'


COLS = ['ten', 'x', 'y', 'yaw_deg', 'approach', 'pre_m', 'ket_qua', 't_nav_s', 'cho_doc', 'cho_ngang',
        'cho_dyaw_deg', 't_tiep_can_s', 't_tinh_chinh_s', 'lan_tiep_can_lai', 'amcl_sua_mm',
        'cuoi_doc', 'cuoi_ngang', 'cuoi_dyaw_deg', 't_tong_s']


def add_dock_args(ap):
    """Tham so cua quy trinh dock (dung chung cho dock_goal.py va mission.py)."""
    ap.add_argument('--approach', choices=['thang', 'trai', 'phai'], default='thang')
    ap.add_argument('--pre', type=float, default=0.4)
    ap.add_argument('--tol_mm', type=float, default=5.0)
    ap.add_argument('--tol_deg', type=float, default=0.5)
    ap.add_argument('--vmax', type=float, default=0.08)
    # Cung gia tri mac dinh voi goto_test.py (da kiem chung tren xe that)
    ap.add_argument('--wmax', type=float, default=0.30)
    ap.add_argument('--acc', type=float, default=0.08)
    ap.add_argument('--alpha', type=float, default=0.30)
    ap.add_argument('--vmin', type=float, default=0.006)
    ap.add_argument('--stop_frac', type=float, default=0.333)
    ap.add_argument('--timeout', type=float, default=30.0)
    ap.add_argument('--refine', type=int, default=2, help='so lan tiep can lai sau khi AMCL cap nhat tai cho')
    ap.add_argument('--nomo', type=int, default=15, help='so lan AMCL cap nhat tai cho toi da moi lan')
    # Kiem tra cuoi rong hon muc tieu tiep can: AMCL dung yen van dao dong vai mm (o ban do 5 cm, nhieu
    # lidar, loc hat lay mau lai). 04/12: AMCL bao 6.9 mm, thuoc do khong dang ke → bao loi gia voi 5 mm
    ap.add_argument('--check_mm', type=float, default=10.0, help='nguong bao loi cuoi (mm)')
    ap.add_argument('--check_deg', type=float, default=1.0, help='nguong bao loi cuoi (do)')
    ap.add_argument('--win_mm', type=float, default=100.0)
    ap.add_argument('--win_deg', type=float, default=5.0)
    ap.add_argument('--retry', type=int, default=2)


def check_dock_args(ap, a):
    if not 0.05 <= a.pre <= 0.5:
        ap.error('--pre phai trong 0.05 .. 0.5 m (quang di ngang da kiem chung 0.5 m)')


def write_csv(path, rows):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(COLS)
        for row in rows:
            w.writerow([round(row[c], 4) if isinstance(row.get(c), float) else row.get(c, '') for c in COLS])


def run_dock(node, target, approach, a, name=''):
    """Buoc 1-4 toi 1 dich (x, y, yaw rad trong map). Tra ve dict ket qua, row['ket_qua'] == 'DAT' la dat.

    Ctrl+C (KeyboardInterrupt): xe dung, nem lai cho ham goi.
    """
    pre = pre_pose(*target, approach, a.pre)
    t_start = time.monotonic()
    row = {'ten': name, 'x': target[0], 'y': target[1], 'yaw_deg': math.degrees(target[2]),
           'approach': approach, 'pre_m': a.pre}
    ok = False
    try:
        print(f'Dich {name}({target[0]:.3f}, {target[1]:.3f}, {math.degrees(target[2]):.1f}°) | vao {approach} | diem cho '
              f'({pre[0]:.3f}, {pre[1]:.3f}, {math.degrees(pre[2]):.1f}°)')
        # Buoc 1 + 2: Nav2 toi diem cho, kiem tra vung chap nhan
        e = None
        t1 = time.monotonic()
        for k in range(1 + a.retry):
            print(f'[1] Nav2 → diem cho (lan {k + 1})')
            if getattr(node, 'thoat', None) is not None:
                node.thoat(pre)     # 16/12: xe khong xoay tai cho duoc thi di ngang / cheo ra truoc
            nav_ok = node.nav(*pre)
            node.wait(0.5)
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
            if k < a.retry:
                node.wait(3.0)          # Pi qua tai mot luc (Nav2 tu choi ngay): cho roi moi gui lai
        else:
            print(f'DUNG: sau {1 + a.retry} lan xe van ngoai vung chap nhan quanh diem cho. Khong tiep can.')
            row.update(ket_qua='LOI_DIEM_CHO')
            return row
        row.update(t_nav_s=round(time.monotonic() - t1, 1), cho_doc=e[0], cho_ngang=e[1],
                   cho_dyaw_deg=math.degrees(e[2]))

        # Buoc 3: tiep can vong kin theo AMCL
        rel = in_frame(target, p)
        print(f'[3] Tiep can: doc {rel[0]:+.3f} m, ngang {rel[1]:+.3f} m, xoay {math.degrees(rel[2]):+.2f}° (theo AMCL)')
        if math.hypot(rel[0], rel[1]) > a.pre + a.win_mm / 1000.0 + 0.01:
            print('DUNG: quang tiep can vuot gioi han. Khong chay.')
            row.update(ket_qua='LOI_QUANG')
            return row
        reached, t_app = node.approach(target, a)
        row['t_tiep_can_s'] = round(t_app, 1)

        # Buoc 4: AMCL cap nhat tai cho, con lech thi tiep can lai
        t4 = time.monotonic()
        tol, tol_yaw = a.tol_mm / 1000.0, math.radians(a.tol_deg)
        n_refine = 0
        sua_tong = 0.0
        ef = None
        while True:
            n, dp = node.settle_amcl(a.nomo)
            sua = math.hypot(dp[0], dp[1]) * 1000
            sua_tong += sua
            p = node.pose()
            if p is None:
                print('Khong doc duoc vi tri cuoi')
                row.update(ket_qua='LOI_TF')
                return row
            ef = in_frame(p, target)
            print(f'[4] AMCL cap nhat tai cho {n} lan: vi tri doi {sua:.1f} mm, {math.degrees(dp[2]):+.2f}° '
                  f'→ so voi dich: {fmt(ef)}')
            if math.hypot(ef[0], ef[1]) <= tol and abs(ef[2]) <= tol_yaw:
                break
            if n_refine >= a.refine:
                in_check = (math.hypot(ef[0], ef[1]) * 1000 <= a.check_mm
                            and abs(math.degrees(ef[2])) <= a.check_deg)
                reached = in_check
                print(f'    Da tiep can lai {n_refine} lan, AMCL con ngoai {a.tol_mm:.0f} mm / {a.tol_deg}°. '
                      + (f'Trong nguong kiem tra {a.check_mm:.0f} mm / {a.check_deg}°: DAT (muc nhieu AMCL)'
                         if in_check else f'Ngoai nguong kiem tra {a.check_mm:.0f} mm / {a.check_deg}°: LOI'))
                break
            n_refine += 1
            print(f'    Tiep can lai lan {n_refine}')
            reached, _ = node.approach(target, a)
        row.update(t_tinh_chinh_s=round(time.monotonic() - t4, 1), lan_tiep_can_lai=n_refine,
                   amcl_sua_mm=round(sua_tong, 1))
        ok = reached
        print('\n================ KET QUA DOCK ================')
        print(f'AMCL so voi dich: {fmt(ef)}   (doc + = vuot qua dich, ngang + = lech trai)')
        print(f'Thoi gian: Nav2 {row["t_nav_s"]} s | tiep can {row["t_tiep_can_s"]} s | '
              f'tinh chinh {row["t_tinh_chinh_s"]} s ({row["lan_tiep_can_lai"]} lan tiep can lai, '
              f'AMCL sua {row["amcl_sua_mm"]} mm) | '
              f'tong {time.monotonic() - t_start:.1f} s (dong ho that)')
        print('Do bang thuoc 2 goc xe so voi dau bang keo cua dich.')
        print('==============================================')
        row.update(ket_qua='DAT' if ok else 'LOI_TIEP_CAN', cuoi_doc=ef[0], cuoi_ngang=ef[1],
                   cuoi_dyaw_deg=math.degrees(ef[2]))
        row['t_tong_s'] = round(time.monotonic() - t_start, 1)
        return row
    except KeyboardInterrupt:
        node.stop()
        row['ket_qua'] = 'HUY'
        row['t_tong_s'] = round(time.monotonic() - t_start, 1)
        raise
    finally:
        row.setdefault('t_tong_s', round(time.monotonic() - t_start, 1))


def main():
    ap = argparse.ArgumentParser(description='Nav2 toi diem cho, roi tiep can chinh xac theo AMCL')
    ap.add_argument('x', type=float)
    ap.add_argument('y', type=float)
    ap.add_argument('yaw', type=float, help='do')
    add_dock_args(ap)
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    check_dock_args(ap, a)

    rclpy.init(args=sys.argv)
    node = Dock()
    rows = []
    try:
        if not node.client.wait_for_server(timeout_sec=30.0):
            print('Khong thay navigate_to_pose. navigation.launch.py da chay chua?')
            return
        node.wait(1.0)
        rows.append(run_dock(node, (a.x, a.y, math.radians(a.yaw)), a.approach, a))
    except KeyboardInterrupt:
        print('\nCtrl+C: dung')
    finally:
        if rows:
            path = os.path.expanduser(f'~/dock_log_{time.strftime("%Y%m%d_%H%M%S")}.csv')
            write_csv(path, rows)
            print(f'Log: {path}')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
