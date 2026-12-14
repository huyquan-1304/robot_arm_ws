#!/usr/bin/env python3
"""TAY MAY CHAY NHANH: buoc lon do DRIVER TU CHAY (12/12/2026).

Van de: ROS gui tung diem 50 lan/s qua bridge, mux, USB, STM32, CAN. Ca chuoi tre ~0.1..0.2 s, nen
arm_controller (so quy dao moi 20 ms voi so do da cu) thay tay "lech" ca vai do du OLED driver chi lech
0.1..0.2 do. Muon tang toc la bi huy chuoi oan, nen J2 phai de 8 do/s, moi buoc lon mat 9.2 s.

Cach moi: node nay dung THAY TEN action /arm_controller/follow_joint_trajectory ma m6_track goi.
JointTrajectoryController that duoc doi ten thanh arm_stream_controller (amm_full_controllers.yaml).
Voi moi quy dao m6_track gui:
  - BUOC LON (dau kep di ngang, vd HOME <-> PRE, PRE <-> CARRY_F):
      1. Tinh lai thoi gian T theo bang toc do moi (giong het joint_plan_time trong firmware joint.c):
         J2 35 do/s, J3 43 do/s ... -> HOME <-> PRE khoang 2.3 s thay cho 9.2 s.
      2. Gui CMD_MOVE (0x08) xuong STM32 qua /tmp/stm32_arm_fast: 4 driver tu chay hinh thang, cung
         bat dau, cung toi noi. Driver khong can Pi trong luc chay, Pi khung 300 ms cung khong sao.
      3. Cho STM32 bao MOVING, roi dua arm_stream_controller CUNG quy dao (cung hinh thang, cung T) de ROS
         biet tay dang o dau va toi noi thi giu dung diem dich. STM32 bo qua lenh tung diem trong luc chay.
      4. Xong khi ca hai xong: STM32 het MOVING (4 khop lech dich <= 0.5 do) va controller bao toi dich.
  - DOAN HA / NHAC THANG DUNG o hop (dau kep di ngang < vertical_xy_mm): giu nguyen cach cu, chuyen
    nguyen quy dao cho arm_stream_controller (gui tung diem, co giam sat), vi doan nay can duong thang.
  - STM32 tu choi CMD_MOVE (chua bat, vuot goc / toc do): tu dong lui ve cach cu, khong dung chuoi.

An toan khi driver tu chay: bao ve ket truc cua driver (STM32 dung tay), qua T + 0.8 s chua toi thi STM32
dung tay va bao LIMIT, kiem tra goc that luc toi noi. m6_track huy (Ctrl+C) thi gui ESTOP.

m6_track, stm32_bridge cua nhom KHONG sua. Bat / tat bang real_base.launch.py fast_arm:=true|false.

Tham so:
  vmax_dps, amax_dps2   PHAI giong bang trong firmware joint.c (J1..J4)
  mode                  fast (launch mac dinh tu 12/12, ca doan ha / nhac) | auto (doan thang dung gui tung
                        diem) | stream (nhu cu, chi chuyen tiep)
  vertical_xy_mm        dau kep di ngang it hon muc nay va doc nhieu hon vertical_z_mm -> doan ha / nhac
"""

import math
import os
import struct
import sys
import threading
import time
import xml.etree.ElementTree as ET

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from stm32_mux import Parser, crc16_ccitt  # noqa: E402

T_CMD_ESTOP = 0x03
T_CMD_MOVE = 0x08
T_CMD_PATH = 0x09                        # quy dao luon nhieu doan (14/12/2026)
PATH_MARK = 'noi_doan'                   # header.frame_id cua goal la danh sach diem can noi luon
PATH_MAX = 4
T_STATE = 0x81
ST_ENABLED = 1 << 0
ST_LIMIT = 1 << 8
ST_ESTOP = 1 << 9
ST_MOVING = 1 << 11
ST_MOVE_REJECT = 1 << 12
ERROR_MASK = 0b011_0111_1110             # giong stm32_bridge: moi bit loi tru ENABLED, NOT_HOMED, HOMING


# ----------------------------------------------------------------- ham thuan (thu duoc khong can ROS)
def make_frame(t, payload=b''):
    body = bytes([t, len(payload)]) + payload
    return b'\xAA\x55' + body + struct.pack('<H', crc16_ccitt(body))


def plan_time(d_deg, vmax, amax):
    """Giong joint_plan_time (firmware joint.c): thoi gian ngan nhat T (ms) va ta (ms), lam tron len 10 ms.
    Ti le tang toc f = ta / T: T >= d / (vmax (1 - f)) va T >= sqrt(d / (f (1 - f) amax)), thu f 0.10..0.50."""
    if max(d_deg) <= 0.0:
        return 0, 0
    best_T, best_f = 1e9, 0.3
    for k in range(10, 51):
        f = k / 100.0
        T = 0.0
        for d, v, a in zip(d_deg, vmax, amax):
            if d <= 0.0:
                continue
            T = max(T, d / (v * (1.0 - f)), math.sqrt(d / (f * (1.0 - f) * a)))
        if T < best_T:
            best_T, best_f = T, f
    best_T = max(best_T, 0.3)
    T_ms = (int(best_T * 1000.0) + 9) // 10 * 10
    ta = (int(best_f * T_ms) + 9) // 10 * 10
    ta = min(max(ta, 20), T_ms // 2)
    return T_ms, ta


def _up10(sec):
    ms = int(sec * 1000.0 + 0.999)
    return (ms + 9) // 10 * 10


def path_plan(qs, vmax, amax):
    """Giong joint_path_plan (firmware): qs = cac diem (do), qs[0] la diem dau. Tra ve T_ms (n doan),
    b_ms (n+1 moc). Doan thang khong gian khop noi bang parabol, moi moc doi van toc trong b giay."""
    n = len(qs) - 1
    d = [[qs[k + 1][i] - qs[k][i] for i in range(4)] for k in range(n)]
    T = []
    for k in range(n):
        Tt, ta = plan_time([abs(x) for x in d[k]], vmax, amax)
        t = Tt - ta if Tt > ta else 20
        T.append(20 if t < 20 else (t + 9) // 10 * 10)
    b = [20] * (n + 1)
    for _ in range(100):
        vv = [[0.0] * 4] + [[d[k][i] * 1000.0 / T[k] for i in range(4)] for k in range(n)] + [[0.0] * 4]
        b = [_up10(max(0.02, max(abs(vv[j + 1][i] - vv[j][i]) / amax[i] for i in range(4)))) for j in range(n + 1)]
        bad = False
        for k in range(n):
            need = (b[k] + b[k + 1] + 1) // 2
            need = (need + 9) // 10 * 10
            if T[k] < need:
                T[k], bad = need, True
        if not bad:
            break
    return T, b


def path_make(qs, T_ms, b_ms):
    """Ham p(t) (t giay tu luc bat dau) -> 4 goc (cung don vi qs) va tong thoi gian (giay). Giong joint_path_eval."""
    n = len(T_ms)
    tk = [0.0]
    for t in T_ms:
        tk.append(tk[-1] + t / 1000.0)
    b = [x / 1000.0 for x in b_ms]
    v = [[0.0] * 4] + [[(qs[k + 1][i] - qs[k][i]) * 1000.0 / T_ms[k] for i in range(4)] for k in range(n)] + [[0.0] * 4]
    t0 = -0.5 * b[0]
    tot = tk[n] + 0.5 * b[n] - t0

    def p(t):
        t = min(max(t, 0.0), tot) + t0
        out = []
        for i in range(4):
            x, s = qs[0][i], t0
            for j in range(n + 1):
                rs, re = tk[j] - 0.5 * b[j], tk[j] + 0.5 * b[j]
                e = min(t, rs)
                if e > s:
                    x += v[j][i] * (e - s)
                    s = e
                if t <= rs:
                    break
                e = min(t, re)
                if e > s:
                    a = (v[j + 1][i] - v[j][i]) / b[j]
                    u0, u1 = s - rs, e - rs
                    x += v[j][i] * (u1 - u0) + 0.5 * a * (u1 * u1 - u0 * u0)
                    s = e
                if t <= re:
                    break
            out.append(x)
        return out
    return p, tot


def trap(t, T, ta):
    """Hinh thang chuan hoa: (vi tri 0..1, van toc 1/s) tai thoi diem t."""
    v = 1.0 / (T - ta)
    a = v / ta
    if t <= 0.0:
        return 0.0, 0.0
    if t >= T:
        return 1.0, 0.0
    if t < ta:
        return 0.5 * a * t * t, a * t
    if t <= T - ta:
        return 0.5 * a * ta * ta + v * (t - ta), v
    r = T - t
    return 1.0 - 0.5 * a * r * r, a * r


def _rot(axis, q):
    x, y, z = axis
    c, s, C = math.cos(q), math.sin(q), 1 - math.cos(q)
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def _mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _mv(A, v):
    return [sum(A[i][k] * v[k] for k in range(3)) for i in range(3)]


class Fk:
    """Dong hoc thuan toi thieu tu URDF: vi tri dau kep (tip) trong he goc cua URDF."""

    def __init__(self, urdf_xml, tip='GRIPPER_TCP'):
        root = ET.fromstring(urdf_xml)
        by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
        chain, link = [], tip
        while link in by_child:
            j = by_child[link]
            chain.append(j)
            link = j.find('parent').get('link')
        self.steps = []
        for j in reversed(chain):
            o = j.find('origin')
            xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
            rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
            ax = j.find('axis')
            axis = [float(v) for v in (ax.get('xyz') if ax is not None else '1 0 0').split()]
            typ = j.get('type')
            self.steps.append((j.get('name'), typ in ('revolute', 'continuous'), xyz, _rpy(*rpy), axis))
        if not self.steps:
            raise ValueError(f'Khong thay {tip} trong URDF')

    def tip(self, q):
        R = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
        p = [0.0, 0.0, 0.0]
        for name, rev, xyz, Ro, axis in self.steps:
            d = _mv(R, xyz)
            p = [p[i] + d[i] for i in range(3)]
            R = _mul(R, Ro)
            if rev:
                R = _mul(R, _rot(axis, q.get(name, 0.0)))
        return p


def classify(fk, q0, q1, xy_mm, z_mm):
    """'stream' neu dau kep di gan nhu thang dung (doan ha / nhac o hop), nguoc lai 'fast'.
    Kiem tra ca diem giua (duong thang trong khong gian khop) de khong nham buoc vong qua."""
    if fk is None:
        return 'fast', 0.0, 0.0
    a, b = fk.tip(q0), fk.tip(q1)
    mid = fk.tip({k: 0.5 * (q0.get(k, 0.0) + q1.get(k, 0.0)) for k in set(q0) | set(q1)})
    dxy = max(math.hypot(b[0] - a[0], b[1] - a[1]), math.hypot(mid[0] - a[0], mid[1] - a[1])) * 1000.0
    dz = abs(b[2] - a[2]) * 1000.0
    return ('stream' if dxy < xy_mm and dz > z_mm else 'fast'), dxy, dz


# ----------------------------------------------------------------- node ROS
def main():
    import rclpy
    from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rcl_interfaces.srv import GetParameters
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from trajectory_msgs.msg import JointTrajectoryPoint

    FJT = FollowJointTrajectory

    class Proxy(Node):
        def __init__(self):
            super().__init__('arm_fast_proxy')
            p = self.declare_parameter
            p('port', '/tmp/stm32_arm_fast')
            p('serve_action', '/arm_controller/follow_joint_trajectory')
            p('stream_action', '/arm_stream_controller/follow_joint_trajectory')
            p('joints', ['JOINT_1', 'JOINT_2', 'JOINT_3', 'JOINT_4'])
            p('wrist_joint', 'JOINT_5')
            p('vmax_dps', [80.0, 35.0, 43.0, 80.0])
            p('amax_dps2', [60.0, 40.0, 48.0, 200.0])
            p('joint_sign', [1.0, -1.0, 1.0, 1.0])
            p('joint_offset_deg', [0.0, 0.0, 0.0, 0.0])
            p('bridge_node', '/stm32_bridge')
            p('mode', 'auto')
            p('vertical_xy_mm', 15.0)
            p('vertical_z_mm', 10.0)
            p('dt', 0.02)
            p('confirm_s', 0.4)
            p('extra_wait_s', 3.0)
            g = lambda n: self.get_parameter(n).value   # noqa: E731
            self.joints = list(g('joints'))
            self.wrist = g('wrist_joint')
            self.vmax = [float(v) for v in g('vmax_dps')]
            self.amax = [float(v) for v in g('amax_dps2')]
            self.sign = [float(v) for v in g('joint_sign')]
            self.offset = [float(v) for v in g('joint_offset_deg')]
            self.mode = str(g('mode')).lower()
            self.xy_mm, self.z_mm = float(g('vertical_xy_mm')), float(g('vertical_z_mm'))
            self.dt, self.confirm_s, self.extra = float(g('dt')), float(g('confirm_s')), float(g('extra_wait_s'))

            self.cb = ReentrantCallbackGroup()
            self.q = {}
            self.fk = None
            self.lock = threading.Lock()
            self.status, self.status_t, self.fw_pos = None, 0.0, None
            self.ser = None
            self.busy = threading.Lock()

            self.create_subscription(JointState, '/joint_states', self._on_js, 20, callback_group=self.cb)
            self.create_subscription(String, '/robot_description', self._on_urdf,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                                     callback_group=self.cb)
            self.client = ActionClient(self, FJT, g('stream_action'), callback_group=self.cb)
            self.server = ActionServer(self, FJT, g('serve_action'), execute_callback=self.execute,
                                       goal_callback=lambda _g: GoalResponse.ACCEPT,
                                       cancel_callback=lambda _g: CancelResponse.ACCEPT,
                                       callback_group=self.cb)
            self._fetch_bridge_params(g('bridge_node'))
            threading.Thread(target=self._serial_loop, args=(g('port'),), daemon=True).start()
            self.get_logger().info(
                f'Che do {self.mode}. Buoc lon: driver tu chay, toc do {self.vmax} do/s, gia toc {self.amax} do/s2. '
                f'Phuc vu {g("serve_action")}, chuyen tiep {g("stream_action")}')

        # ---------- dau vao
        def _on_js(self, m):
            for n, v in zip(m.name, m.position):
                self.q[n] = v

        def _on_urdf(self, m):
            try:
                self.fk = Fk(m.data)
                self.get_logger().info(f'URDF: chuoi {len(self.fk.steps)} khop toi GRIPPER_TCP')
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'Khong doc duoc URDF ({e}): moi quy dao coi la buoc lon')

        def _fetch_bridge_params(self, bridge):
            """joint_sign / joint_offset_deg lay tu stm32_bridge, de doi goc giong het bridge."""
            cli = self.create_client(GetParameters, f'{bridge}/get_parameters', callback_group=self.cb)
            if not cli.wait_for_service(timeout_sec=5.0):
                self.get_logger().warn(f'Khong hoi duoc {bridge}: dung joint_sign {self.sign}, '
                                       f'joint_offset_deg {self.offset} cua node nay')
                return
            req = GetParameters.Request(names=['joint_sign', 'joint_offset_deg'])
            fut = cli.call_async(req)
            t0 = time.monotonic()
            while not fut.done() and time.monotonic() - t0 < 3.0:
                rclpy.spin_once(self, timeout_sec=0.05)
            if fut.done() and fut.result() is not None:
                v = fut.result().values
                if len(v) == 2 and len(v[0].double_array_value) == 4 and len(v[1].double_array_value) == 4:
                    self.sign = list(v[0].double_array_value)
                    self.offset = list(v[1].double_array_value)
            self.get_logger().info(f'Doi goc: joint_sign {self.sign}, joint_offset_deg {self.offset}')

        def _serial_loop(self, port):
            import serial
            parser = Parser()
            while rclpy.ok():
                if self.ser is None:
                    try:
                        self.ser = serial.Serial(port, 115200, timeout=0.05)
                        self.get_logger().info(f'Da mo {port}')
                    except Exception as e:  # noqa: BLE001
                        self.get_logger().warn(f'Chua mo duoc {port} ({e}), thu lai sau 1 s',
                                               throttle_duration_sec=10.0)
                        time.sleep(1.0)
                        continue
                try:
                    data = self.ser.read(256)
                except Exception:  # noqa: BLE001
                    self.ser = None
                    continue
                for f in parser.feed(data):
                    if f[2] == T_STATE and f[3] == 23:
                        pos = struct.unpack_from('<4i', f, 6)
                        st = struct.unpack_from('<H', f, 4 + 20)[0]
                        with self.lock:
                            self.status, self.status_t, self.fw_pos = st, time.monotonic(), list(pos)

        def _send(self, t, payload=b''):
            if self.ser is None:
                return False
            try:
                self.ser.write(make_frame(t, payload))
                return True
            except Exception:  # noqa: BLE001
                return False

        # ---------- doi goc
        def ros_to_fw(self, q):
            return [int(round((s * math.degrees(v) + o) * 10.0)) for v, s, o in zip(q, self.sign, self.offset)]

        def state_after(self, t):
            with self.lock:
                return (self.status, self.fw_pos) if self.status_t > t else (None, None)

        # ---------- thuc thi
        def _wait(self, fut, timeout, goal_handle=None):
            t0 = time.monotonic()
            while not fut.done():
                if goal_handle is not None and goal_handle.is_cancel_requested:
                    return 'cancel'
                if time.monotonic() - t0 > timeout:
                    return 'timeout'
                time.sleep(0.005)
            return 'done'

        def _forward(self, goal_handle, goal, why):
            """Chuyen nguyen quy dao cho arm_stream_controller (cach cu)."""
            res = FJT.Result()
            if not self.client.wait_for_server(timeout_sec=5.0):
                res.error_code, res.error_string = FJT.Result.INVALID_GOAL, 'Khong thay arm_stream_controller'
                goal_handle.abort()
                return res
            fut = self.client.send_goal_async(goal)
            self._wait(fut, 5.0)
            h = fut.result() if fut.done() else None
            if h is None or not h.accepted:
                res.error_code, res.error_string = FJT.Result.INVALID_GOAL, 'arm_stream_controller tu choi'
                goal_handle.abort()
                return res
            rf = h.get_result_async()
            r = self._wait(rf, 3600.0, goal_handle)
            if r == 'cancel':
                h.cancel_goal_async()
                goal_handle.canceled()
                return res
            out = rf.result().result
            self.get_logger().info(f'Cach cu ({why}): ket qua {out.error_code}')
            (goal_handle.succeed if out.error_code == 0 else goal_handle.abort)()
            return out

        def execute(self, goal_handle):
            with self.busy:
                return self._execute(goal_handle)

        def _execute(self, goal_handle):
            goal = goal_handle.request
            tr = goal.trajectory
            if not tr.points:
                return self._forward(goal_handle, goal, 'quy dao rong')
            q0 = {n: self.q.get(n, 0.0) for n in self.joints + [self.wrist]}
            if any(n not in self.q for n in self.joints):
                return self._forward(goal_handle, goal, 'chua co /joint_states')
            q1 = dict(q0)
            for n, v in zip(tr.joint_names, tr.points[-1].positions):
                if n in q1:
                    q1[n] = v
            t_req = tr.points[-1].time_from_start.sec + tr.points[-1].time_from_start.nanosec * 1e-9

            if tr.header.frame_id == PATH_MARK and len(tr.points) >= 1 and self.mode != 'stream':
                return self._execute_path(goal_handle, goal, q0, t_req)

            kind, dxy, dz = classify(self.fk, q0, q1, self.xy_mm, self.z_mm)
            if self.mode == 'stream' or (self.mode == 'auto' and kind == 'stream'):
                return self._forward(goal_handle, goal, f'doan thang dung, ngang {dxy:.0f} mm, doc {dz:.0f} mm')

            # ---- buoc lon: driver tu chay
            target_fw = self.ros_to_fw([q1[n] for n in self.joints])
            st, fw = self.state_after(time.monotonic() - 0.2)
            start_fw = fw if fw is not None else self.ros_to_fw([q0[n] for n in self.joints])
            d = [abs(a - b) / 10.0 for a, b in zip(target_fw, start_fw)]
            T_ms, ta_ms = plan_time(d, self.vmax, self.amax)
            # Buoc rat nho (vd m6 dua tay ve HOME khi da o HOME): STM32 toi noi trong 1 chu ky, Pi co the khong
            # kip thay bit MOVING -> tuong bi tu choi (12/12/2026: 'khong nhan CMD_MOVE (status 1)'). Chuyen tiep luon
            if max(d) < 0.5 or st is None or not st & ST_ENABLED:
                why = 'da o dich' if max(d) < 0.5 else ('chua co STATE tu STM32' if st is None else 'STM32 chua bat')
                return self._forward(goal_handle, goal, why)

            T, ta = T_ms / 1000.0, ta_ms / 1000.0
            qa = [q0[n] for n in self.joints]
            qb = [q1[n] for n in self.joints]

            def sample(t):
                u, du = trap(t, T, ta)
                return [a + (b - a) * u for a, b in zip(qa, qb)], [(b - a) * du for a, b in zip(qa, qb)]
            return self._drive(goal_handle, goal, T_CMD_MOVE, struct.pack('<HH4i', T_ms, ta_ms, *target_fw),
                               T, sample, target_fw, 'Buoc lon', f'tinh {T:.2f} s, m6 xin {t_req:.1f} s')

        def _execute_path(self, goal_handle, goal, q0, t_req):
            """Goal danh dau 'noi_doan': cac diem la diem can di qua (diem cuoi la dich), khong dung o giua."""
            tr = goal.trajectory
            pts = []
            for p in tr.points[:PATH_MAX]:
                q = dict(q0)
                for n, v in zip(tr.joint_names, p.positions):
                    if n in q:
                        q[n] = v
                pts.append([q[n] for n in self.joints])
            if len(tr.points) > PATH_MAX:
                return self._forward(goal_handle, goal, f'qua {PATH_MAX} diem')
            st, fw = self.state_after(time.monotonic() - 0.2)
            if st is None or not st & ST_ENABLED:
                return self._forward(goal_handle, goal, 'chua co STATE tu STM32' if st is None else 'STM32 chua bat')
            q_start = [q0[n] for n in self.joints]
            # ke hoach theo do (ROS). Dau khop khong doi do lon quang duong nen giong het ke hoach tren STM32
            qs = [[math.degrees(x) for x in q_start]] + [[math.degrees(x) for x in p] for p in pts]
            if max(abs(a - b) for a, b in zip(qs[0], qs[-1])) < 0.5 and len(qs) == 2:
                return self._forward(goal_handle, goal, 'da o dich')
            T_ms, b_ms = path_plan(qs, self.vmax, self.amax)
            p_deg, tot = path_make(qs, T_ms, b_ms)
            fw_pts = [self.ros_to_fw(p) for p in pts]
            n = len(pts)
            payload = struct.pack('<B', n) + struct.pack(f'<{n + 1}H', *b_ms) + struct.pack(f'<{n}H', *T_ms)
            for q in fw_pts:
                payload += struct.pack('<4i', *q)

            def sample(t):
                a = p_deg(t)
                b = p_deg(min(tot, t + 0.01))
                c = p_deg(max(0.0, t - 0.01))
                dt = (min(tot, t + 0.01) - max(0.0, t - 0.01)) or 1.0
                return [math.radians(x) for x in a], [math.radians(y - x) / dt for x, y in zip(c, b)]
            info = f'tinh {tot:.2f} s, {n} doan {T_ms} ms, noi {b_ms} ms'
            return self._drive(goal_handle, goal, T_CMD_PATH, payload, tot, sample, fw_pts[-1], 'Duong cong', info)

        def _drive(self, goal_handle, goal, ttype, payload, T, sample, target_fw, label, info):
            """Gui lenh cho STM32, cho bit MOVING, dua cung quy dao cho arm_stream_controller, cho ca hai xong."""
            name = 'CMD_PATH' if ttype == T_CMD_PATH else 'CMD_MOVE'
            t_send = time.monotonic()
            self._send(ttype, payload)
            accepted = False
            while time.monotonic() - t_send < self.confirm_s:
                s2, _ = self.state_after(t_send + 0.02)
                if s2 is not None and s2 & ST_MOVING:
                    accepted = True
                    break
                if s2 is not None and (s2 & ST_MOVE_REJECT or s2 & ERROR_MASK) and \
                        time.monotonic() - t_send > 0.1:
                    break
                time.sleep(0.005)
            if not accepted:
                s2, _ = self.state_after(t_send)
                return self._forward(goal_handle, goal, f'STM32 khong nhan {name} (status {s2})')

            # Cung quy dao, cung thoi gian cho arm_stream_controller: ROS biet tay o dau, toi noi giu dung dich
            g2 = FJT.Goal()
            g2.trajectory.joint_names = list(self.joints)
            n_pts = max(2, int(math.ceil(T / self.dt)))
            for k in range(1, n_pts + 1):
                t = min(T, k * self.dt)
                pos, vel = sample(t)
                pt = JointTrajectoryPoint()
                pt.positions = pos
                pt.velocities = vel if k < n_pts else [0.0] * len(pos)
                pt.time_from_start = Duration(sec=int(t), nanosec=int(round((t % 1.0) * 1e9)) % 1000000000)
                g2.trajectory.points.append(pt)
            res = FJT.Result()
            if not self.client.wait_for_server(timeout_sec=2.0):
                self._send(T_CMD_ESTOP)
                res.error_code, res.error_string = FJT.Result.INVALID_GOAL, 'Khong thay arm_stream_controller'
                goal_handle.abort()
                return res
            fut = self.client.send_goal_async(g2)
            self._wait(fut, 2.0)
            h = fut.result() if fut.done() else None
            if h is None or not h.accepted:
                self._send(T_CMD_ESTOP)
                res.error_code, res.error_string = FJT.Result.INVALID_GOAL, 'arm_stream_controller tu choi'
                goal_handle.abort()
                return res
            rf = h.get_result_async()

            # Cho ca hai xong: controller bao ket qua, STM32 het MOVING. Huy thi ESTOP ngay
            deadline = t_send + T + self.extra
            fw_err = ''
            while True:
                if goal_handle.is_cancel_requested:
                    self._send(T_CMD_ESTOP)
                    h.cancel_goal_async()
                    goal_handle.canceled()
                    self.get_logger().warn('m6_track huy: da gui ESTOP')
                    return res
                s3, _ = self.state_after(t_send + 0.05)
                if s3 is not None and (s3 & ERROR_MASK or not s3 & ST_ENABLED):
                    fw_err = f'STM32 dung tay (status {s3})'
                    h.cancel_goal_async()
                    break
                if rf.done() and s3 is not None and not s3 & ST_MOVING:
                    break
                if time.monotonic() > deadline:
                    fw_err = 'qua thoi gian'
                    self._send(T_CMD_ESTOP)
                    h.cancel_goal_async()
                    break
                time.sleep(0.01)

            _, fw_end = self.state_after(t_send)     # STATE moi nhat sau khi gui lenh (12/12: truoc lay 50 ms gan nhat, co luc rong -> nan)
            err_deg = max(abs(a - b) for a, b in zip(fw_end, target_fw)) / 10.0 if fw_end else float('nan')
            took = time.monotonic() - t_send
            if fw_err:
                res.error_code, res.error_string = FJT.Result.PATH_TOLERANCE_VIOLATED, fw_err
                self.get_logger().error(f'{label} LOI: {fw_err}')
                goal_handle.abort()
                return res
            out = rf.result().result
            self.get_logger().info(
                f'{label}: {took:.2f} s ({info}), lech cuoi {err_deg:.1f} do, ket qua {out.error_code}')
            (goal_handle.succeed if out.error_code == 0 else goal_handle.abort)()
            return out

    rclpy.init()
    node = Proxy()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
