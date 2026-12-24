#!/usr/bin/env python3
"""Tu hoc tram camera trong luc quet ban do SLAM (15/12/2026).

Chay cung slam_toolbox (amm_full.launch.py che_do:=quet). Lai teleop quet phong nhu binh thuong. Khi xe
DUNG YEN >= --dung_s truoc mot be, camera thay marker tram (dock_vision station_pairs, A: ID 10, B: ID 12) o
khoang cach --d_min .. --d_max, node gom --n khung, tinh mat be trong khung map (SLAM) va TU LUU vao
~/maps/<ten>_stations.yaml:
  - diem quan sat (tinh tu be: mep lidar cach mat be --khe, vuong goc, giua marker), khong can lai toi dung cho
  - 4 goc be (vung_be) cho vung cam Nav2, viec (gap / tha)
Gap lai be da hoc (vd sau khi khep vong) thi do lai va GHI DE (lay lan do sau cung). Hoc xong 1 be phai chay
it nhat 5 cm moi hoc lai.
dock_vision chi xu ly anh luc xe dung yen (~/tam_dung), luc lai khong ton CPU.
RViz: MarkerArray /hoc_tram/be (khung be, ten tram, diem quan sat).

Quet xong (ve home, da ghe lai cac be sau khi khep vong):
  ros2 service call /hoc_tram/luu_ban_do std_srvs/srv/Trigger
→ map_saver_cli -f ~/maps/<ten>, posegraph, roi vung_cam.py (mat na Nav2 cho be).
  --tach: chay tach_ban_do.py (xoa chan ban ghe → <ten>_tinh) thay vung_cam.py. Tat tu 23/12 (chan ban co dinh)

Ly do dung yen va gioi han 1.2 m: xe that 14/12, do o 2.2-2.5 m goc be sai 10-15 do (khung nhap nhang). Duoi
1 m sai khoang 1 do. Do luc dang chay thi anh nhoe va lech thoi gian voi vi tri xe.
Khep vong (loop closure) lam slam_toolbox doi map → odom, be hoc TRUOC do co the lech: sau khi khep vong ghe lai
tung be, dung 1-2 s de hoc lai (ghi de).
"""

import argparse
import functools
import math
import os
import subprocess
import sys
import time

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from geometry_msgs.msg import Point

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dock_cam import Cam, angle_median, compose, gap_of, median, obs_pose, odom_pose, station_in, station_odom  # noqa: E402,E501
from dock_goal import wrap, yaw_of  # noqa: E402

print = functools.partial(print, flush=True)     # noqa: A001  chay trong launch: in ngay, khong bi dem


class HocTram(Node):
    def __init__(self):
        super().__init__('hoc_tram')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_mk = self.create_publisher(MarkerArray, '/hoc_tram/be', q)
        self.req_luu = False
        self.create_service(Trigger, '~/luu_ban_do', self._srv_luu)

    def wait(self, sec):
        end = time.monotonic() + sec
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def spin_until(self, fut):
        while rclpy.ok() and not fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result()

    def map_odom(self):
        try:
            tr = self.tf_buffer.lookup_transform('map', 'odom', Time()).transform
        except TransformException:
            return None
        return (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))

    def _srv_luu(self, _req, res):
        self.req_luu = True             # lam o vong chinh (chay subprocess lau, khong chan executor)
        res.success, res.message = True, 'Dang luu ban do, xem log hoc_tram'
        return res


def doc_file(path):
    if os.path.exists(path):
        with open(path, encoding='utf-8') as f:
            return yaml.safe_load(f) or {}
    return {}


def ghi_file(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write('# Tram cho mission.py. x, y (m), yaw (do) la vi tri XE DUNG, frame map.\n'
                '# camera: ten tram trong dock_vision (station_pairs). Tram camera: x, y, yaw la DIEM QUAN SAT.\n'
                '# vung_be: 4 goc be (map). vung_cam.py sinh mat na vung cam Nav2 tu cac goc nay\n'
                '# Hoc tu dong luc quet SLAM (hoc_tram.py)\n')
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
    os.replace(tmp, path)


def kich_thuoc_be(a, name):
    """(rong mat truoc, sau) cua be name (m). --kich_thuoc 'A:0.39x0.24,B:0.315x0.24' (17/12: be moi, cao 16 cm),
    tram khong co trong danh sach thi dung --be_rong / --be_sau."""
    for muc in (a.kich_thuoc or '').split(','):
        if ':' in muc:
            ten, kt = muc.split(':', 1)
            if ten.strip() == name:
                r, d = kt.lower().split('x')
                return float(r), float(d)
    return a.be_rong, a.be_sau


def goc_be(st, a, name):
    fx, fy, th = st
    c, s = math.cos(th), math.sin(th)
    rong, sau = kich_thuoc_be(a, name)
    return [[round(fx + u * sau * c - v * rong / 2 * s, 3),
             round(fy + u * sau * s + v * rong / 2 * c, 3)] for u, v in ((0, 1), (1, 1), (1, -1), (0, -1))]


def markers(node, data):
    arr = MarkerArray()
    k = 0
    for name, t in (data.get('tram') or {}).items():
        if 'vung_be' not in t:
            continue
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = node.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'be', k, Marker.LINE_STRIP, Marker.ADD
        m.scale.x = 0.02
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.3, 0.0, 1.0
        pts = t['vung_be'] + [t['vung_be'][0]]
        m.points = [Point(x=float(p[0]), y=float(p[1]), z=0.05) for p in pts]
        arr.markers.append(m)
        tx = Marker()
        tx.header = m.header
        tx.ns, tx.id, tx.type, tx.action = 'ten', k, Marker.TEXT_VIEW_FACING, Marker.ADD
        cx = sum(p[0] for p in t['vung_be']) / 4
        cy = sum(p[1] for p in t['vung_be']) / 4
        tx.pose.position.x, tx.pose.position.y, tx.pose.position.z = float(cx), float(cy), 0.3
        tx.scale.z = 0.15
        tx.color.r = tx.color.g = tx.color.b = tx.color.a = 1.0
        tx.text = f'{name} ({t.get("viec", "")})'
        arr.markers.append(tx)
        ar = Marker()
        ar.header = m.header
        ar.ns, ar.id, ar.type, ar.action = 'quan_sat', k, Marker.ARROW, Marker.ADD
        ar.pose.position.x, ar.pose.position.y = float(t['x']), float(t['y'])
        yaw = math.radians(t['yaw'])
        ar.pose.orientation.z, ar.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        ar.scale.x, ar.scale.y, ar.scale.z = 0.25, 0.04, 0.04
        ar.color.g, ar.color.a = 1.0, 1.0
        arr.markers.append(ar)
        k += 1
    node.pub_mk.publish(arr)


def do_be(fr, name, p, a):
    """Tu cac khung da gom (xe dung yen o p, odom), tinh mat be. Tra ve (mat be odom, so khung, so nhap nhang,
    lech chuan goc do, khe m) hoac None neu it hon n_min khung thay be."""
    ok_, amb = [], []
    for f in fr:
        s = station_in(f, name)
        if s is None:
            continue
        (amb if s.get('nhap_nhang', False) else ok_).append(f)
    if len(ok_) + len(amb) < a.n_min:
        return None
    ref = p[2]                  # xe nhin ve phia be: khung nhap nhang lay nghiem gan huong xe
    if len(ok_) >= 3:
        ref = angle_median([station_odom(f, name)[2] for f in ok_])
    sts = [station_odom(f, name, ref) for f in ok_ + amb]
    st = (median([v[0] for v in sts]), median([v[1] for v in sts]), angle_median([v[2] for v in sts]))
    std = math.degrees(math.sqrt(sum(wrap(v[2] - st[2]) ** 2 for v in sts) / len(sts)))
    return st, len(sts), len(amb), std, gap_of(p, st)


def luu_ban_do(node, a, path_tram):
    base = os.path.expanduser(os.path.join(a.thu_muc, a.ten))
    print(f'[LUU] map_saver_cli -f {base}')
    r = subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', base,
                        '--ros-args', '-p', 'save_map_timeout:=10.0'], capture_output=True, text=True)
    if r.returncode != 0 or not os.path.exists(base + '.yaml'):
        print(f'[LUU] LOI luu ban do: {(r.stdout + r.stderr)[-400:]}')
        return
    print(f'[LUU] Da luu {base}.yaml / .pgm')
    # 22/12/2026: luu ca do thi tu the slam_toolbox (<base>.posegraph / .data) de sau nay ve tiep (phong doi do
    # dac) thay vi quet lai tu dau
    r = subprocess.run(['ros2', 'service', 'call', '/slam_toolbox/serialize_map',
                        'slam_toolbox/srv/SerializePoseGraph', f"{{filename: '{base}'}}"],
                       capture_output=True, text=True, timeout=30)
    print('[LUU] Posegraph: ' + ('da luu ' + base + '.posegraph' if os.path.exists(base + '.posegraph')
                                 else 'LOI ' + (r.stdout + r.stderr)[-200:]))
    data = doc_file(path_tram)
    co_be = [n for n, t in (data.get('tram') or {}).items() if 'vung_be' in t]
    # 21/12/2026: tach tuong / chan ban ghe → <ten>_tinh.yaml, <ten>_mem.pgm, roi tu goi vung_cam.py
    # (be + vung mem → <ten>_keepout).
    # 23/12/2026: mac dinh KHONG tach nua (--tach de bat lai): lab nhieu chan ban co dinh, tach xoa ca chung.
    # Chi goi vung_cam.py cho be (nhu truoc 21/12). navigation tinh:=false dung ban do goc
    if a.tach:
        cmd = ['ros2', 'run', 'amm_base_description', 'tach_ban_do.py', '--map', base + '.yaml']
        if co_be:
            cmd += ['--stations', path_tram]
    elif co_be:
        cmd = ['ros2', 'run', 'amm_base_description', 'vung_cam.py', '--map', base + '.yaml',
               '--stations', path_tram]
    else:
        cmd = None
        print('[LUU] Chua hoc tram nao: khong tao vung cam')
    if cmd:
        r = subprocess.run(cmd, capture_output=True, text=True)
        print((r.stdout + r.stderr).strip()[-1500:])
    print(f'[LUU] XONG. Tram {", ".join(co_be)}. Chay mission: navigation.launch.py map:={base}.yaml, '
          f'mission.py --stations {path_tram}')


def main():
    ap = argparse.ArgumentParser(description='Tu hoc tram camera luc quet SLAM')
    ap.add_argument('--ten', required=True, help='ten ban do, vd amm_lab11 → ~/maps/amm_lab11.yaml va _stations.yaml')
    ap.add_argument('--thu_muc', default='~/maps')
    ap.add_argument('--tach', action='store_true',
                    help='luu xong chay tach_ban_do.py (xoa chan ban ghe → <ten>_tinh). Mac dinh tat tu 23/12')
    ap.add_argument('--tram', default='A:gap,B:tha,C:gap',      # 24/12/2026: them C (gap)
                    help='ten tram (station_pairs cua dock_vision):viec')
    ap.add_argument('--d_min', type=float, default=0.30, help='khe mep lidar - mat be nho nhat de hoc (m)')
    ap.add_argument('--d_max', type=float, default=1.20, help='khe lon nhat de hoc (m)')
    ap.add_argument('--goc_max', type=float, default=30.0, help='xe lech huong be toi da (do)')
    ap.add_argument('--dung_s', type=float, default=1.0, help='dung yen bao lau moi do (s)')
    ap.add_argument('--n', type=int, default=15, help='so khung moi lan do')
    ap.add_argument('--n_min', type=int, default=8, help='it nhat chung nay khung thay tram')
    ap.add_argument('--std_max', type=float, default=1.5, help='lech chuan goc be toi da (do)')
    ap.add_argument('--chay_lai', type=float, default=0.05, help='hoc xong phai chay chung nay (m) moi hoc lai')
    ap.add_argument('--khe', type=float, default=0.30, help='diem quan sat: mep lidar cach mat be (m)')
    ap.add_argument('--giu_cu', action='store_true',
                    help='giu file tram da co (chi khi quet tiep CUNG ban do, vd chay lai node). Mac dinh cat sang .bak')
    ap.add_argument('--be_rong', type=float, default=0.405)
    ap.add_argument('--be_sau', type=float, default=0.32)
    ap.add_argument('--kich_thuoc', default='A:0.39x0.24,B:0.315x0.24',
                    help='tung be RONG_MAT_TRUOCxSAU (m), vd A:0.39x0.24,B:0.315x0.24. Be khac: --be_rong/--be_sau')
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    tram = dict(p.split(':') for p in a.tram.split(','))
    path_tram = os.path.expanduser(os.path.join(a.thu_muc, f'{a.ten}_stations.yaml'))

    rclpy.init(args=sys.argv)
    node = HocTram()
    cam = Cam(node)
    log = node.get_logger()
    try:
        t0 = time.monotonic()
        while (odom_pose(node) is None or node.map_odom() is None) and time.monotonic() - t0 < 30.0:
            node.wait(0.5)
        if node.map_odom() is None:
            log.error('Khong co TF map → odom sau 30 s. slam_toolbox da chay chua?')
            return
        if os.path.exists(path_tram) and not a.giu_cu:
            # Ban do moi co goc map moi: tram cu (ban do khac) khong con dung. Cat sang .bak, bat dau trong
            bak = f'{path_tram}.bak_{time.strftime("%m%d_%H%M%S")}'
            os.replace(path_tram, bak)
            log.warn(f'Da co {path_tram} (ban do cu): doi ten thanh {bak}, hoc lai tu dau')
        data = doc_file(path_tram)
        data.setdefault('map', a.ten)
        data.setdefault('tram', {})
        if 'home' not in data['tram']:
            # Quy tac 09/12: real_base chay o home → goc ban do (0, 0, 0) la home
            data['tram']['home'] = {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'approach': 'thang', 'viec': '', 'pre': 0.15,
                                    'luu': f'{time.strftime("%Y-%m-%d %H:%M")} (goc ban do SLAM)'}
            ghi_file(path_tram, data)
        markers(node, data)
        if not cam.enable(True):
            log.error('Khong bat duoc camera / dock_vision')
            return
        cam.pause_ok = cam.cli_pause.wait_for_service(timeout_sec=5.0)
        if not cam.pause_ok:
            log.warn('dock_vision khong co ~/tam_dung: xu ly anh suot buoi quet (ton CPU)')
        cam.xu_ly(False)
        log.info(f'San sang. Dung xe truoc be {a.d_min:.1f}-{a.d_max:.1f} m, {a.dung_s:.0f} s de hoc. '
                 f'Tram: {tram}. File: {path_tram}')

        hist = []                     # (t, pose odom) de xet dung yen
        da_hoc_tai = {}               # ten → pose odom luc hoc (phai chay >= chay_lai moi hoc lai)
        p_do = None                   # pose odom lan do gan nhat (None: chua do tu lan chay gan nhat)
        while rclpy.ok():
            node.wait(0.1)
            if node.req_luu:
                node.req_luu = False
                luu_ban_do(node, a, path_tram)
                continue
            p = odom_pose(node)
            if p is None:
                continue
            now = time.monotonic()
            hist = [(t, q) for t, q in hist if now - t < a.dung_s] + [(now, p)]
            if p_do is not None:
                # 16/12: chi do lai khi xe DA CHAY tu lan do truoc. Ban 15/12 xoa co sau moi lan gom anh (hist het
                # han trong 2.5 s gom) nen xe dau yen van do lai moi 3.5 s, dock_vision xu ly suot 13 phut
                if (math.hypot(p[0] - p_do[0], p[1] - p_do[1]) < 0.003
                        and abs(wrap(p[2] - p_do[2])) < math.radians(0.3)):
                    continue
                p_do, hist = None, [(now, p)]
            dung = (len(hist) > 3 and now - hist[0][0] >= a.dung_s * 0.9
                    and max(math.hypot(q[0] - p[0], q[1] - p[1]) for _, q in hist) < 0.003
                    and max(abs(wrap(q[2] - p[2])) for _, q in hist) < math.radians(0.3))
            if not dung:
                continue
            p_do = p                    # moi lan dung chi do 1 lan
            mo = node.map_odom()
            can = [n for n in tram if da_hoc_tai.get(n) is None
                   or math.hypot(p[0] - da_hoc_tai[n][0], p[1] - da_hoc_tai[n][1]) >= a.chay_lai]
            if mo is None or not can:
                continue
            fr = cam.collect(a.n, 4.0)          # 1 lan gom cho moi tram (A, B cung luc neu thay ca 2)
            for name in can:
                viec = tram[name]
                kq = do_be(fr, name, p, a)
                if kq is None:
                    continue
                st, n, n_amb, std, khe = kq
                rel_goc = math.degrees(wrap(st[2] - p[2]))
                if not (a.d_min <= khe <= a.d_max):
                    log.info(f'Thay {name} nhung khe {khe * 1000:.0f} mm ngoai {a.d_min * 1000:.0f}-'
                             f'{a.d_max * 1000:.0f} mm: lai gan hon / xa hon roi dung lai')
                    continue
                if abs(rel_goc) > a.goc_max or std > a.std_max:
                    log.info(f'Thay {name} nhung xe lech {rel_goc:+.1f} do hoac goc rung {std:.1f} do: '
                             'quay xe nhin thang vao be roi dung lai')
                    continue
                st_map = compose(mo, st)
                q = obs_pose(st_map, a.khe)
                data = doc_file(path_tram)
                data.setdefault('tram', {})
                cu = data['tram'].get(name)
                data['tram'][name] = {
                    'x': round(q[0], 4), 'y': round(q[1], 4), 'yaw': round(math.degrees(q[2]), 2),
                    'approach': 'thang', 'viec': viec, 'camera': name, 'khe': a.khe,
                    'vung_be': goc_be(st_map, a, name),
                    'luu': (f'{time.strftime("%Y-%m-%d %H:%M")} (camera + SLAM tu dong: {n} khung, '
                            f'{n_amb} nhap nhang, goc rung {std:.2f} do, do tu khe {khe * 1000:.0f} mm)')}
                ghi_file(path_tram, data)
                da_hoc_tai[name] = p
                markers(node, data)
                doi = ''
                if cu is not None and 'x' in cu:
                    doi = (f'. Lan truoc lech {math.hypot(q[0] - cu["x"], q[1] - cu["y"]) * 1000:.0f} mm, '
                           f'{math.degrees(wrap(q[2] - math.radians(cu["yaw"]))):+.1f} do (ghi de)')
                log.info(f'DA HOC TRAM {name} ({viec}): diem quan sat ({q[0]:.3f}, {q[1]:.3f}, '
                         f'{math.degrees(q[2]):.1f} do), {n} khung, goc rung {std:.2f} do, khe {khe * 1000:.0f} mm{doi}')
    except KeyboardInterrupt:
        pass
    finally:
        try:
            cam.enable(False, timeout=1.0)
            cam.power.restore()
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
