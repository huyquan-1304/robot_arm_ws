#!/usr/bin/env python3
"""Thoat cho kho xoay truoc khi gui Nav2 (16/12/2026). Dung trong mission.py (dock_cam.nav_pre, dock_goal.run_dock).

Van de (xe that 16/12, amm_lab12): lui 20 cm khoi be A (be truoc mat, vat can ben phai), Nav2 sang B thi
RegulatedPurePursuit bao 'collision ahead' ngay: duong di bat dau bang XOAY TAI CHO khoang 90 do, xe co tay xoay
quet cham vat can. Lap duong lai (1 Hz) va phuc hoi (xoa costmap, xoay, doi) deu vo ich vi diem dau duong van la
cho do. Xe dung im, mission hong sau 3 lan.

Cach lam (khong dua vao so do tram hay ban do co dinh, doc costmap cuc bo va duong di Nav2 luc do):
  1. Hoi planner_server duong di (ComputePathToPose, cung planner Nav2 se dung). Lay 'diem ca rot' cach xe
     lookahead (0.35 m, nhu RPP). Goc toi diem do > 15 do (rotate_to_heading_min_angle cua RPP) thi xe se XOAY TAI
     CHO: mo phong footprint (doc tu costmap, co tay) quay tung 5 do theo chieu ngan, xet o LETHAL (vat can lidar va
     vung cam be). Khong cham → gui Nav2 nhu cu. Khong hoi duoc duong: xet xoay tron 1 vong (chat hon).
  2. Cham: thu cac nuoc di THANG khong doi huong (mecanum di ngang / cheo duoc), 12 huong moi 30 do, quang
     0.10 .. --thoat_max. Nuoc hop le khi:
       - ca duong di, footprint (giu huong) khong cham o LETHAL
       - o diem cuoi, xoay ve diem ca rot (tinh lai tu diem cuoi, tren cung duong) khong cham
       - thanh phan LUI (phia sau xe) <= --thoat_lui (0.10 m): sau lidar co goc mu 59.4 do, costmap phia sau
         khong dang tin. Cong voi lui 20 cm sau tram la 30 cm.
  3. Chon nuoc ngan nhat, uu tien nuoc dua xe lai gan duong di. Di theo odom, cham (--thoat_v). collision_monitor
     van chan xe nhu moi lenh /cmd_vel khac.
  4. Khong co nuoc nao: in ly do, de Nav2 tu thu nhu cu.

XOAY TRUOC MOT CHIEU (21/12/2026, mo phong amm_ghe, do_chang.py): xoay tai cho duoc nhung goc toi diem ca rot
> --xoay_goc (45 do = rotate_to_heading_min_angle cua RPP) thi script TU XOAY truoc khi gui Nav2.
  Van de: diem ca rot nam gan dung sau lung xe (quay dau 180 do sau tram). RPP tinh lai goc moi chu ky bang
  atan2, quanh ±180 do dau goc doi theo nhieu AMCL va lan lap duong 1 Hz → RPP doi chieu xoay, xe xoay qua
  xoay lai vai lan moi dut khoat.
  Cach lam: chon chieu ngan nhat MOT LAN, giu chieu do toi het (dich xoay luon dan truoc toi da 90 do theo
  chieu da chon, goc da quay cong don theo odom nen khong bao gio doi dau). Xoay toi khi con < 3 do, roi
  Nav2 nhan xe da thang huong: RPP chay luon, khong xoay tai cho nua. Tat: --khong_xoay_truoc.

GO RUNG O DICH (21/12/2026, mo phong smac_bt: 1/6 chang xe xoay qua lai tai cho o dich 14 s, 95 lan doi chieu):
  Xe toi gan dich nhung ngoai xy_goal_tolerance (5 cm), dich nam sau lung xe (vuot qua dich hoac AMCL nhay).
  RPP chua chot 'xoay ve huong dich', van bam diem cuoi duong o goc ~±180 do → dau goc doi moi chu ky → xoay
  qua lai. rung_dich(): dem doi chieu xoay (odom) trong 2.5 s dong ho that, >= --rung_n lan khi cach dich
  < 0.15 m thi coi la rung. Kich hoat SOM theo hinh hoc (21/12, truoc khi kip rung): xe cach dich trong
  (XY_TOL, 0.15 m), huong toi dich lech > 90 do (dich sau lung / ben hong), xe dung yen (|v| < 0.03 m/s) lien tuc
  0.5 s. Dem doi chieu giu lam du phong. Noi goi (dock_goal.nav, do_chang) huy goal Nav2 roi goi ve_dich(): xoay MOT chieu
  ve huong dich (nhu xoay truoc) roi tinh tien ngan toi dich theo odom. In vi tri dich so voi xe de kiem chung.
  Tat: --khong_go_rung.

GO KET GIUA CHANG (GD4, 22/12/2026): mo phong khe 0.5 m, xe vao giua khe, RPP doi xoay tai cho, collision_monitor
  chan (vong xoay xe co tay ~0.35 m cham chan ghe), RPP 'detected collision ahead' → patience exceeded → BT phuc hoi
  → lap lai cung duong → ket 60 s. ket_giua(): collision_monitor dang STOP va lenh /cmd_vel cua Nav2 la xoay tai cho
  (|v| <= 0.02 m/s, |w| >= 0.05 rad/s) lien tuc >= --go_xoay_s (1.5 s dong ho that), xe cach dich > 0.3 m.
  Noi goi (dock_goal.nav, do_chang) huy goal, goi chinh ThoatKet (xoay duoc thi khong lam gi, bi chan thi di
  ngang / cheo ra cho rong), roi gui lai goal. Toi da --go_ket_max lan moi chang. Tat: --khong_go_ket.
  Chua xu ly 'bi chan phia truoc' (nguoi dung chan): IsPathValid + BT phuc hoi (cho) da lo.
  22/12 mo rong: them dieu kien DUNG YEN: Nav2 dang chay ma xe dung yen han (|v| < 0.02 m/s, |w| < 0.05 rad/s
  theo odom) >= --go_dung_s (3 s that), cach dich > 0.3 m. Bat duoc ca khi RPP tu bao 'collision ahead' (Safety
  khong STOP). Mo phong amm_tuong: ghe tha tren duong, Smac2D lap duong vong, xe ket cheo giua ghe va tu.
  MPPI Omni da thu, cung ket (cho hep, cham) → bo MPPI, giu RPP + thoat_ket.
"""

import argparse
import math
import time

import numpy as np
from geometry_msgs.msg import PolygonStamped, PoseStamped
from nav2_msgs.action import ComputePathToPose
from geometry_msgs.msg import TwistStamped
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import TransformException

LETHAL = 100                      # OccupancyGrid cua costmap_2d: 254 → 100, 253 (inscribed) → 99, chua biet → -1
FP_MAC_DINH = [(0.31, 0.0), (0.22, 0.165), (-0.18, 0.165), (-0.18, -0.165), (0.22, -0.165)]   # xe + tay (uoc)
LOOKAHEAD = 0.35                  # nav2.yaml amm_rpp.lookahead_dist
GOC_XOAY = math.radians(15.0)     # nav2.yaml amm_rpp.rotate_to_heading_min_angle 0.26
XY_TOL = 0.08                     # nav2.yaml general_goal_checker.xy_goal_tolerance (21/12: 0.05 → 0.08)


def add_thoat_args(ap):
    ap.add_argument('--khong_thoat', action='store_true', help='tat buoc thoat cho kho xoay truoc Nav2')
    ap.add_argument('--thoat_max', type=float, default=0.50, help='quang di thoat toi da (m)')
    ap.add_argument('--thoat_lui', type=float, default=0.10, help='thanh phan lui toi da khi thoat (m)')
    ap.add_argument('--thoat_bien', type=float, default=0.02, help='bien footprint khi xet va cham (m)')
    ap.add_argument('--thoat_v', type=float, default=0.06, help='toc do khi thoat (m/s)')
    ap.add_argument('--khong_xoay_truoc', action='store_true',
                    help='tat xoay truoc mot chieu (de RPP tu xoay tai cho nhu cu)')
    ap.add_argument('--xoay_goc', type=float, default=45.0,
                    help='goc toi diem ca rot lon hon chung nay (do) thi xoay truoc. = rotate_to_heading_min_angle')
    ap.add_argument('--xoay_w', type=float, default=0.35, help='toc do xoay truoc (rad/s) = RPP')
    ap.add_argument('--xoay_alpha', type=float, default=1.0, help='gia toc goc xoay truoc (rad/s2). RPP 1.2')
    ap.add_argument('--khong_go_rung', action='store_true', help='tat go rung xoay qua lai o dich')
    ap.add_argument('--rung_n', type=int, default=5, help='so lan doi chieu tai cho trong 2.5 s (gan dich) coi la rung')
    ap.add_argument('--khong_go_ket', action='store_true', help='tat go ket giua chang (xoay bi Safety chan)')
    ap.add_argument('--go_xoay_s', type=float, default=1.5,
                    help='Safety chan lenh xoay tai cho lien tuc chung nay (s that) thi go ket')
    ap.add_argument('--go_ket_max', type=int, default=2, help='so lan go ket toi da moi chang')
    ap.add_argument('--go_dung_s', type=float, default=3.0,
                    help='Nav2 dang chay ma xe dung yen han chung nay (s that) thi go ket')


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _in_poly(px, py, poly):
    inside = np.zeros(px.shape, bool)
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        cond = (y1 > py) != (y2 > py)
        with np.errstate(divide='ignore', invalid='ignore'):
            xc = (x2 - x1) * (py - y1) / (y2 - y1) + x1
        inside ^= cond & (px < xc)
    return inside


def phong(fp, d):
    """Noi da giac (khung xe) ra d theo huong tu tam (du cho da giac loi gan tam)."""
    out = []
    for x, y in fp:
        r = math.hypot(x, y)
        out.append((x * (r + d) / r, y * (r + d) / r) if r > 1e-6 else (x, y))
    return out


def mau(fp, step=0.025):
    """Diem mau phu kin footprint (khung xe): luoi ben trong + cac canh."""
    xs = [q[0] for q in fp]
    ys = [q[1] for q in fp]
    gx, gy = np.meshgrid(np.arange(min(xs), max(xs) + 1e-6, step), np.arange(min(ys), max(ys) + 1e-6, step))
    gx, gy = gx.ravel(), gy.ravel()
    keep = _in_poly(gx, gy, fp)
    ex, ey = [], []
    for i in range(len(fp)):
        (x1, y1), (x2, y2) = fp[i], fp[(i + 1) % len(fp)]
        n = max(2, int(math.hypot(x2 - x1, y2 - y1) / step) + 1)
        for t in np.linspace(0.0, 1.0, n):
            ex.append(x1 + t * (x2 - x1))
            ey.append(y1 + t * (y2 - y1))
    return np.concatenate([gx[keep], ex]), np.concatenate([gy[keep], ey])


class Grid:
    """Ban sao costmap cuc bo (khung odom) de tra o LETHAL."""

    def __init__(self, res, w, h, ox, oy, oyaw, data):
        self.res, self.w, self.h = res, w, h
        self.ox, self.oy, self.oyaw = ox, oy, oyaw
        self.data = np.asarray(data, dtype=np.int16).reshape(h, w)

    @classmethod
    def from_msg(cls, m):
        i = m.info
        return cls(i.resolution, i.width, i.height, i.origin.position.x, i.origin.position.y,
                   _yaw(i.origin.orientation), m.data)

    def lethal(self, xs, ys):
        """Bool: diem (khung odom) roi vao o LETHAL. Ngoai luoi: coi nhu trong."""
        c, s = math.cos(self.oyaw), math.sin(self.oyaw)
        dx, dy = xs - self.ox, ys - self.oy
        gx = np.floor((c * dx + s * dy) / self.res).astype(int)
        gy = np.floor((-s * dx + c * dy) / self.res).astype(int)
        ok = (gx >= 0) & (gx < self.w) & (gy >= 0) & (gy < self.h)
        out = np.zeros(xs.shape, bool)
        out[ok] = self.data[gy[ok], gx[ok]] >= LETHAL
        return out


def dat(mx, my, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * mx - s * my, y + s * mx + c * my


def cham(g, mx, my, x, y, yaw):
    xs, ys = dat(mx, my, x, y, yaw)
    return bool(g.lethal(xs, ys).any())


def ca_rot(path, x, y):
    """Diem tren duong (sau diem gan xe nhat) cach (x, y) >= LOOKAHEAD. Het duong: diem cuoi."""
    if not path:
        return None
    d2 = [(px - x) ** 2 + (py - y) ** 2 for px, py in path]
    i0 = int(np.argmin(d2))
    for px, py in path[i0:]:
        if math.hypot(px - x, py - y) >= LOOKAHEAD:
            return px, py
    return path[-1]


def xoay_duoc(g, mx, my, x, y, yaw, dich):
    """dich: goc huong can toi (None: xoay tron 1 vong). Quet footprint tung 5 do theo chieu ngan."""
    if dich is None:
        angs = np.arange(0.0, 2 * math.pi, math.radians(5))
    else:
        da = _wrap(dich - yaw)
        if abs(da) <= GOC_XOAY:
            return True                  # RPP khong xoay tai cho, chay luon
        angs = np.linspace(0.0, da, max(2, int(abs(da) / math.radians(5)) + 1))
    return not any(cham(g, mx, my, x, y, yaw + t) for t in angs)


def huong_ca_rot(path, x, y):
    c = ca_rot(path, x, y)
    return None if c is None else math.atan2(c[1] - y, c[0] - x)


def ke_hoach(g, fp, p, path, a):
    """Nuoc thoat tot nhat (dx, dy, khung xe) hoac None. p: (x, y, yaw) odom. path: [(x, y)] odom hoac []."""
    mx, my = mau(phong(fp, a.thoat_bien))
    best = None
    for d in np.arange(0.10, a.thoat_max + 1e-6, 0.05):
        for ang in range(0, 360, 30):
            dx, dy = d * math.cos(math.radians(ang)), d * math.sin(math.radians(ang))
            if dx < -a.thoat_lui - 1e-6:
                continue
            c, s = math.cos(p[2]), math.sin(p[2])
            n = max(1, int(d / 0.025))
            if any(cham(g, mx, my, p[0] + (c * dx - s * dy) * t, p[1] + (s * dx + c * dy) * t, p[2])
                   for t in np.linspace(0.0, 1.0, n + 1)[1:]):
                continue
            ex, ey = p[0] + c * dx - s * dy, p[1] + s * dx + c * dy
            if not xoay_duoc(g, mx, my, ex, ey, p[2], huong_ca_rot(path, ex, ey) if path else None):
                continue
            lech = min(math.hypot(px - ex, py - ey) for px, py in path) if path else 0.0
            score = d + 0.5 * lech
            if best is None or score < best[0]:
                best = (score, dx, dy)
    return None if best is None else (best[1], best[2])


class ThoatKet:
    def __init__(self, node, a, odom_pose, drive):
        self.node, self.a = node, a
        self.odom_pose, self.drive = odom_pose, drive
        self.msg, self.t_msg, self.fp_msg = None, 0.0, None
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(OccupancyGrid, '/local_costmap/costmap', self._on_grid, q)
        node.create_subscription(PolygonStamped, '/local_costmap/published_footprint', self._on_fp, 10)
        self.plan = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
        self.reset_rung()
        node.create_subscription(Odometry, '/odometry/filtered', self._on_odom, 20)
        # GD4: trang thai Safety + lenh Nav2 (dau vao collision_monitor)
        self._cm_stop = False
        self._lenh = (0.0, 0.0)
        self._t_xoay_chan = None
        node.create_subscription(CollisionMonitorState, '/collision_monitor_state', self._on_cm, 10)
        node.create_subscription(TwistStamped, '/cmd_vel', self._on_cmd, 10)

    def _on_cm(self, m):
        self._cm_stop = m.action_type == CollisionMonitorState.STOP
        self._cap_nhat_ket()

    def _on_cmd(self, m):
        self._lenh = (math.hypot(m.twist.linear.x, m.twist.linear.y), abs(m.twist.angular.z))
        self._cap_nhat_ket()

    def _cap_nhat_ket(self):
        xoay = self._cm_stop and self._lenh[0] <= 0.02 and self._lenh[1] >= 0.05
        if not xoay:
            self._t_xoay_chan = None
        elif self._t_xoay_chan is None:
            self._t_xoay_chan = time.monotonic()

    def bat_dau_chang(self):
        """Goi khi vua gui goal Nav2: xoa moc dung yen (xe dung yen luc cho planner khong tinh)."""
        self._t_dung_han = None
        self._t_xoay_chan = None

    def ket_giua(self, goal):
        """True neu (a) Safety chan lenh xoay tai cho cua Nav2 >= --go_xoay_s, hoac (b) xe dung yen han
        >= --go_dung_s, va xe con cach dich > 0.3 m. Ly do: self.ly_do_ket."""
        if getattr(self.a, 'khong_go_ket', False):
            return False
        now = time.monotonic()
        xoay = self._t_xoay_chan is not None and now - self._t_xoay_chan >= getattr(self.a, 'go_xoay_s', 1.5)
        t_dh = getattr(self, '_t_dung_han', None)
        dung = t_dh is not None and now - t_dh >= getattr(self.a, 'go_dung_s', 3.0)
        if not (xoay or dung):
            return False
        T = self.tf('map', 'base_footprint')
        if T is not None and math.hypot(goal[0] - T[0], goal[1] - T[1]) <= 0.3:
            return False
        self.ly_do_ket = (f'Safety chan lenh xoay tai cho {now - self._t_xoay_chan:.1f} s' if xoay
                          else f'Nav2 dang chay ma xe dung yen {now - t_dh:.1f} s')
        return True

    def go_ket(self, goal):
        """Goi sau khi da huy goal Nav2: doi Safety nha, chay ThoatKet (di ngang / cheo neu xoay bi chan)."""
        print(f'[GO_KET] {getattr(self, "ly_do_ket", "ket")}: huy Nav2, tim nuoc di ngang / cheo')
        self._t_xoay_chan = None
        self._t_dung_han = None
        self.node.wait(0.5)
        da_di = self(goal)
        print(f'[GO_KET] {"Da thoat ra cho rong" if da_di else "Khong co nuoc thoat (hoac xoay duoc)"}: gui lai goal')
        return da_di

    def _on_odom(self, m):
        now = time.monotonic()
        wz = m.twist.twist.angular.z
        dung = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y) < 0.03
        # GD4 mo rong: dung yen han (khong tinh tien, khong xoay)
        han = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y) < 0.02 and abs(wz) < 0.05
        if not han:
            self._t_dung_han = None
        elif getattr(self, '_t_dung_han', None) is None:
            self._t_dung_han = now
        if not dung:
            self._rung['t_dung'] = None
        elif self._rung['t_dung'] is None:
            self._rung['t_dung'] = now          # bat dau dung yen tinh tien (van co the dang xoay)
        if abs(wz) > 0.05 and dung:
            c = 1 if wz > 0 else -1
            if self._rung['c'] and c != self._rung['c']:
                self._rung['dao'].append(now)
            self._rung['c'] = c

    def reset_rung(self):
        self._rung = {'c': 0, 'dao': [], 't_dung': None}
        self.ly_do_rung = ''

    def rung_dich(self, goal):
        """True neu xe ket gan dich goal (x, y, yaw map): dich sau lung / ben hong ngoai dung sai (hinh hoc),
        hoac dang xoay qua lai tai cho (dem doi chieu). Goi trong vong cho Nav2. Ly do: self.ly_do_rung."""
        if getattr(self.a, 'khong_go_rung', False):
            return False
        now = time.monotonic()
        self._rung['dao'] = [t for t in self._rung['dao'] if now - t < 2.5]
        n_dao = len(self._rung['dao'])
        t_dung = self._rung['t_dung']
        dung_lau = t_dung is not None and now - t_dung >= 0.5
        if n_dao < getattr(self.a, 'rung_n', 5) and not dung_lau:
            return False
        T = self.tf('map', 'base_footprint')
        if T is None:
            return False
        dx, dy = goal[0] - T[0], goal[1] - T[1]
        d = math.hypot(dx, dy)
        if d >= 0.15:
            return False
        if n_dao >= getattr(self.a, 'rung_n', 5):
            self.ly_do_rung = f'xoay qua lai {n_dao} lan / 2.5 s'
            return True
        huong = _wrap(math.atan2(dy, dx) - T[2])
        if d > XY_TOL and abs(huong) > math.radians(90.0):
            self.ly_do_rung = (f'dung yen {now - t_dung:.1f} s, cach dich {d * 100:.1f} cm > {XY_TOL * 100:.0f} cm, '
                               f'dich o {math.degrees(huong):+.0f} do')
            return True
        return False

    def ve_dich(self, goal):
        """Sau khi huy Nav2 vi rung: xoay MOT chieu ve huong dich roi tinh tien toi dich (odom). Tra ve True/False."""
        T = self.tf('map', 'base_footprint')
        M = self.tf('odom', 'map')
        p = self.odom_pose(self.node)
        if T is None or M is None or p is None:
            print('[DICH] Khong doc duoc TF: bo qua')
            return False
        c, s = math.cos(T[2]), math.sin(T[2])
        dx, dy = goal[0] - T[0], goal[1] - T[1]
        bx, by = c * dx + s * dy, -s * dx + c * dy
        print(f'[DICH] Ket o dich ({self.ly_do_rung}): dich so voi xe doc {bx * 100:+.1f} cm, ngang {by * 100:+.1f} cm, '
              f'huong toi dich {math.degrees(math.atan2(by, bx)):+.0f} do, lech goc dich '
              f'{math.degrees(_wrap(goal[2] - T[2])):+.1f} do')
        cm, sm = math.cos(M[2]), math.sin(M[2])
        g_odom = (M[0] + cm * goal[0] - sm * goal[1], M[1] + sm * goal[0] + cm * goal[1], _wrap(M[2] + goal[2]))
        e0 = _wrap(g_odom[2] - p[2])
        if abs(e0) > math.radians(3.0):
            self.xoay_truoc(p, e0)
        o = argparse.Namespace(**vars(self.a))
        o.vmax = min(getattr(self.a, 'thoat_v', 0.06), 0.05)
        o.wmax = getattr(self.a, 'xoay_w', 0.35)
        ok, t, why = self.drive(self.node, lambda: g_odom, o, 20.0, 3.0, 15.0)
        print(f'[DICH] {"Xong" if ok else "LOI " + why} sau {t:.1f} s')
        return ok

    def _on_grid(self, m):
        self.msg, self.t_msg = m, time.monotonic()

    def _on_fp(self, m):
        self.fp_msg = m

    def footprint(self, p):
        m = self.fp_msg
        if m is None or len(m.polygon.points) < 3:
            return FP_MAC_DINH
        c, s = math.cos(p[2]), math.sin(p[2])
        return [(c * (q.x - p[0]) + s * (q.y - p[1]), -s * (q.x - p[0]) + c * (q.y - p[1])) for q in m.polygon.points]

    def tf(self, dst, src):
        try:
            t = self.node.tf_buffer.lookup_transform(dst, src, Time()).transform
        except TransformException:
            return None
        return t.translation.x, t.translation.y, _yaw(t.rotation)

    def duong_di(self, goal):
        """Duong Nav2 tu vi tri hien tai toi goal (map) doi sang odom. Loi: []."""
        T = self.tf('odom', 'map')
        if T is None or not self.plan.wait_for_server(timeout_sec=1.0):
            return []
        g = ComputePathToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.node.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(goal[0]), float(goal[1])
        yaw = float(goal[2]) if len(goal) > 2 else 0.0
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        g.goal = ps
        g.use_start = False
        try:
            h = self.node.spin_until(self.plan.send_goal_async(g))
            if not h.accepted:
                return []
            r = self.node.spin_until(h.get_result_async()).result
        except Exception:  # noqa: BLE001
            return []
        c, s = math.cos(T[2]), math.sin(T[2])
        return [(T[0] + c * q.pose.position.x - s * q.pose.position.y,
                 T[1] + s * q.pose.position.x + c * q.pose.position.y) for q in r.path.poses]

    def xoay_truoc(self, p, e0):
        """Xoay tai cho goc e0 (rad, odom) theo MOT chieu co dinh. p: tu the odom luc bat dau."""
        s = 1.0 if e0 > 0 else -1.0
        tong = abs(e0)
        st = {'yaw': p[2], 'quay': 0.0, 'moc': 0.0, 't_moc': time.monotonic()}
        lead = math.radians(90.0)

        def dich():
            q = self.odom_pose(self.node)
            if q is None:
                return None
            st['quay'] += s * _wrap(q[2] - st['yaw'])     # goc da quay theo chieu s, cong don
            st['yaw'] = q[2]
            # Ket (collision_monitor chan, ...): 3 s dong ho that khong quay them 5 do thi bo, de Nav2 lo.
            # Khong dung timeout co dinh: mo phong tren VM chay cham hon thoi gian thuc (21/12: RTF ~0.45,
            # 146 do mat 15 s dong ho that, timeout cu 15.3 s cat ngang)
            if st['quay'] - st['moc'] > math.radians(5.0) or tong - st['quay'] < math.radians(5.0):
                st['moc'], st['t_moc'] = st['quay'], time.monotonic()
            elif time.monotonic() - st['t_moc'] > 3.0:
                return None
            if tong - st['quay'] > lead:
                return (p[0], p[1], q[2] + s * lead)        # dich dan truoc 90 do: khong bao gio doi dau
            return (p[0], p[1], p[2] + s * tong)

        o = argparse.Namespace(**vars(self.a))
        o.vmax, o.vmin = 0.0, 0.0                           # chi xoay, khong tinh tien
        o.wmax = getattr(self.a, 'xoay_w', 0.35)
        o.alpha = getattr(self.a, 'xoay_alpha', 1.0)
        print(f'[XOAY] Xoay truoc {math.degrees(s * tong):+.0f} do mot chieu roi moi gui Nav2')
        ok, t, why = self.drive(self.node, dich, o, 80.0, 3.0, 4.0 * tong / o.wmax + 15.0, lost_s=0.2)
        if not ok and why.startswith('mat dich'):
            why = 'ket: 3 s khong quay them 5 do (collision_monitor chan?)'
        print(f'[XOAY] {"Xong" if ok else "LOI " + why} sau {t:.1f} s dong ho that '
              f'(da quay {math.degrees(st["quay"]):.0f} do)')
        return ok

    def __call__(self, goal):
        """goal: (x, y, yaw) map, dich Nav2 sap gui. Tra ve True neu da di chuyen de thoat."""
        t_req = time.monotonic()
        while time.monotonic() - t_req < 1.5 and (self.msg is None or self.t_msg < t_req - 0.6):
            self.node.wait(0.1)              # costmap 2 Hz: lay ban moi
        p = self.odom_pose(self.node)
        if self.msg is None or p is None:
            print('[THOAT] Chua co costmap cuc bo / odom: bo qua kiem tra')
            return False
        g = Grid.from_msg(self.msg)
        fp = self.footprint(p)
        mx, my = mau(phong(fp, self.a.thoat_bien))
        path = self.duong_di(goal)
        dich = huong_ca_rot(path, p[0], p[1]) if path else None
        if xoay_duoc(g, mx, my, p[0], p[1], p[2], dich):
            if dich is not None and not getattr(self.a, 'khong_xoay_truoc', False):
                e0 = _wrap(dich - p[2])
                if abs(e0) > math.radians(getattr(self.a, 'xoay_goc', 45.0)):
                    self.xoay_truoc(p, e0)
            return False
        if dich is None:
            print('[THOAT] Khong lay duoc duong Nav2, xe khong xoay tron duoc tai cho')
        else:
            print(f'[THOAT] Nav2 se xoay tai cho {math.degrees(_wrap(dich - p[2])):+.0f} do nhung footprint cham vat '
                  'can / vung cam (RPP se bao collision ahead)')
        k = ke_hoach(g, fp, p, path, self.a)
        if k is None:
            print(f'[THOAT] Khong co nuoc thoat (di thang <= {self.a.thoat_max * 100:.0f} cm, lui <= '
                  f'{self.a.thoat_lui * 100:.0f} cm). De Nav2 tu thu')
            return False
        dx, dy = k
        print(f'[THOAT] Di {math.hypot(dx, dy) * 100:.0f} cm huong {math.degrees(math.atan2(dy, dx)):+.0f} do so voi '
              f'mui xe (doc {dx * 100:+.0f}, ngang {dy * 100:+.0f} cm), khong xoay')
        c, s = math.cos(p[2]), math.sin(p[2])
        tgt = (p[0] + c * dx - s * dy, p[1] + s * dx + c * dy, p[2])
        o = argparse.Namespace(**vars(self.a))
        o.vmax = self.a.thoat_v
        ok, t, why = self.drive(self.node, lambda: tgt, o, 25.0, 3.0, 20.0)
        print(f'[THOAT] {"Xong" if ok else "LOI " + why} sau {t:.1f} s')
        return ok
