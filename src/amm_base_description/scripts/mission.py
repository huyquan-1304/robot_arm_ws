#!/usr/bin/env python3
"""Chay NHIEM VU qua nhieu tram: moi chang dung quy trinh dock_goal (Nav2 toi diem cho → tiep can
theo AMCL → AMCL cap nhat tai cho). Toi tram co viec (gap / tha) thi cho Enter (gia lap canh tay).

  ros2 run amm_base_description mission.py --stations FILE [--seq A,B,A,B,home] [tuy chon dock]

  --stations FILE   file tram (yaml, xem config/stations_amm_room.yaml). Xe that: file luu bang station_save.py
  --seq             thu tu tram, cach nhau dau phay (mac dinh A,B,A,B,home)
  --no_wait         khong cho Enter o tram (chay lien tuc)
  --backoff 0.15    sau khi gap / tha xong, xe LUI ra theo dung huong vua vao tram (m, 0 = tat)
                    roi moi xoay va chay tram tiep. Ly do (mo phong 04/12): xe dung o tram cach vat
                    0.37 m, nam trong vung thoi phong costmap (0.45 m). Nav2 xoay ra cham, bi chan va
                    phuc hoi: A → B 189.5 s, B → A 482.5 s. Lui 0.15 m: tam xe cach vat 0.52 m.
                    Lui cham (0.05 m/s), ngan, dung quang vua di vao (phia sau co goc mu lidar 59°)
  Tham so dock (--pre, --tol_mm, --vmax, --check_mm...) giong dock_goal.py. Huong vao lay theo file tram.

TRAM CAMERA (05/12/2026): muc tram co 'camera: <ten tram trong dock_vision>' (luu bang dock_cam.py luu).
  x, y, yaw cua tram camera la DIEM QUAN SAT (mep lidar cach mat be 0.30 m). Chang toi tram camera:
  Nav2 toi diem cho (lui --pre) → dock_cam: tien theo marker tram, quan sat, roi
    viec gap: chon hop, dich ngang, tien toi hop (tam hop cach J1 350 mm), phat /dock_cam/hop_chon
    viec tha: toi o tha thu k (lan toi tram thu k, xoay vong --o_tha), chay mu doan cuoi
  Sau gap / tha: lui thang --lui_cam (0.20 m) theo odom (phia sau lidar mu, khong lui xa hon).
  THOAT CHO KHO XOAY (16/12/2026, thoat_ket.py): truoc moi lan gui Nav2, xe khong xoay tron duoc tai cho (vat can /
  vung cam trong ban kinh xoay) thi tu tim nuoc di thang ngang / cheo ra cho xoay duoc (lui toi da 10 cm), roi
  moi gui Nav2. --khong_thoat: tat. Can chay them: camera, dock_vision.py.
  Tham so camera (--khe, --n_obs, --o_tha, --sau_tha, --lui_cam...) xem dock_cam.py.

  MO PHONG:
    ros2 run amm_base_description mission.py \
      --stations $(ros2 pkg prefix amm_base_description)/share/amm_base_description/config/stations_amm_room.yaml \
      --ros-args -p use_sim_time:=true
  XE THAT (vi du):
    ros2 run amm_base_description mission.py --stations ~/maps/amm_lab3_stations.yaml

MAC DINH CHOT (17/12/2026): chi can  ros2 run amm_base_description mission.py
  --stations  bo trong: file tram cua ban do T1 dang chay (amm_full ghi ~/maps/.ban_do_dang_chay)
  --seq A,B,home   --tay --m6 gap_nhanh.py (cung thu muc)   --mang --be_tha cao   --no_wait
  --o_tha 0.0  --tha_x 0.35   --pre 0.05 (Nav2 toi thang diem quan sat)  --backoff 0.05
  --vmax_cam 0.08 (tranh 0.09-0.11 cong huong)  --wmax_cam 0.30
  (23/12) --lui_cam 0.40 --thoat_lui 0.30 (tram sat goc)  --giu_camera (bat camera 1 lan, giu suot mission)
  Tu ghi dau ra vao ~/log_mission.txt (ghi de moi lan, --log '' de tat).
  Tat tung muc: --khong_tay, --khong_mang, --cho_enter. Doi so: dat lai tham so, vd --pre 0.20 --seq A,B,A,B,home

CHE DO LAP DEN HET HOP (10/12/2026): --lap A,B [--ve home] [--max_vong 10]
  Bo qua --seq. Lap: A (gap) → B (tha) → A ... Moi lan toi A, camera quan sat be. Con hop thi gap va
  mang sang B. Khong con hop (2 lan quan sat lien tiep deu 0 hop) thi lui ra va ve --ve (home).
  Hop co tren be nhung khong hop le (xoay qua 30 do, dat qua sau) → DUNG, khong ve home (nguoi xu ly).
  Moi lan toi B dung o tha ke tiep trong --o_tha. Het o thi quay lai o dau va canh bao.
  --max_vong: so vat toi da (an toan). Dat toi ma A van con hop → ve home va canh bao.
  Vi du: ros2 run amm_base_description mission.py --stations ~/maps/amm_lab10_stations.yaml --lap A,B

CANH TAY GAP THAT (11/12/2026): --tay
  Tram camera viec gap: dock_cam dua xe toi truoc hop ([C5], [C6]) → xe DUNG YEN --cho_tay giay (mac dinh 3 s,
  cho xe het rung, camera on dinh) → chay m6_track.py (--m6) mot chu ky: m6_track DOC LAI CAMERA, chon hop,
  tay quy hoach theo toa do moi do (khong dung toa do cua dock_cam), gap, dat, ve HOME → xe moi lui ra.
  --tay_args 'run'        (mac dinh) dat vao cho dat trong m6_track.yaml. Thu: --tay_args 'run --tai-cho'
  Ket qua tay khong phai OK / DA_DAT → DUNG nhiem vu (nguoi xu ly). Tram tha van cho Enter (giai doan 2).
  Can: real_base.launch.py with_arm:=true, camera arm_vision:=true, tay da home va bat (/stm32_bridge/enable).

MANG HOP SANG TRAM THA (16/12/2026): --tay --mang [--be_tha cao]
  Tram gap: tay gap xong GIU HOP o CARRY_F (khong dat tai cho). Xe lui, Nav2 sang tram tha ke tiep, dock toi
  o tha ([C4'] [C5'], cho dat cua tay --tha_x, --tha_y nam tren tam o) → tay dat hop len be, do cao theo
  --be_tha (ten be trong m6_levels.yaml, vd cao = 19 cm), mo kep, ve HOME, kiem tra cho dat → xe lui ra.
  Chang loi trong luc dang giu hop → DUNG, tay VAN GIU HOP (nguoi lay hop ra). Chay duoc voi --seq va --lap.
  Vi du: mission.py --stations ~/maps/amm_lab11_stations.yaml --seq A,B,home --tay --mang --be_tha cao --o_tha 0.0

CAMERA THEO PHA (11/12/2026, can camera.launch.py on_demand:=true, mac dinh): xe di Nav2 thi camera TAT.
  Con cach diem cho --cam_som (1 m) thi bat camera (len xong truoc khi xe toi), dock xong tat aruco / camera,
  tay gap thi bat aruco ngay luc xe dung cho --cho_tay. Xong nhiem vu tra camera ve che do luc dau.
  --cpus auto: mission va m6_track chay nhan 0-2, nhan 3 cho ros2_control, mux, cau noi (real_base rt_cpu).

Mot chang loi (khong toi duoc tram) → DUNG nhiem vu, xe dung, in tong ket. Ctrl+C: dung ngay.
LOG: ~/mission_log_<thoi gian>.csv (moi chang 1 dong)
"""

import argparse
import csv
import math
import os
import sys
import time

import rclpy
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dock_goal import COLS, Dock, add_dock_args, check_dock_args, in_frame, pre_pose, run_dock  # noqa: E402
from dock_cam import TAY_OK, ArmRunner, Cam, add_cam_args, back_off, drive, odom_pose, pin_cpus, run_arm, run_cam_leg  # noqa: E402,E501
from thoat_ket import ThoatKet, add_thoat_args  # noqa: E402

VIEC = {'gap': 'GAP VAT', 'tha': 'THA VAT'}


def load_stations(path):
    with open(os.path.expanduser(path), encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    tram = data.get('tram') or {}
    for name, s in tram.items():
        for k in ('x', 'y', 'yaw'):
            if k not in s:
                raise ValueError(f'Tram {name} thieu {k}')
        s.setdefault('approach', 'thang')
        s.setdefault('viec', '')
        if s['approach'] not in ('thang', 'trai', 'phai'):
            raise ValueError(f'Tram {name}: approach phai la thang / trai / phai')
        if 'pre' in s and not 0.05 <= float(s['pre']) <= 0.5:
            raise ValueError(f'Tram {name}: pre phai trong 0.05 .. 0.5 m')
    return data.get('map', '?'), tram


class _Tee:
    """Ghi dong thoi ra terminal va file (17/12: khoi can '| tee ~/log_mission.txt').
    18/12: moi dong trong FILE co gio dau dong [HH:MM:SS.s] (tim khoang xe dung cho). Terminal giu nguyen."""
    dau_dong = True                 # chung cho stdout va stderr (cung 1 file)

    def __init__(self, goc, f):
        self.goc, self.f = goc, f

    def write(self, s):
        self.goc.write(s)
        try:
            out = []
            for part in s.splitlines(keepends=True):
                if _Tee.dau_dong:
                    t = time.time()
                    out.append(time.strftime('[%H:%M:%S', time.localtime(t)) + f'.{int(t * 10) % 10}] ')
                out.append(part)
                _Tee.dau_dong = part.endswith('\n')
            self.f.write(''.join(out))
            self.f.flush()
        except (OSError, ValueError):
            pass
        return len(s)

    def flush(self):
        self.goc.flush()

    def __getattr__(self, k):
        return getattr(self.goc, k)


def ghi_log(path):
    try:
        f = open(os.path.expanduser(path), 'w', encoding='utf-8', buffering=1)
    except OSError as e:
        print(f'Khong mo duoc {path} ({e}), khong ghi log')
        return
    sys.stdout = _Tee(sys.stdout, f)
    sys.stderr = _Tee(sys.stderr, f)
    print(f'Ghi dau ra vao {path}')


def tram_tu_ban_do(ap):
    """<ban do T1 dang chay>_stations.yaml. amm_full.launch.py (home_xe:=true) ghi duong ban do vao file nay."""
    ghi = os.path.expanduser('~/maps/.ban_do_dang_chay')
    try:
        with open(ghi, encoding='utf-8') as fh:
            ban_do = fh.read().strip()
    except OSError:
        ap.error('Khong biet ban do dang chay (chua co ~/maps/.ban_do_dang_chay). Chay T1 voi home_xe:=true '
                 'hoac ghi ro --stations ~/maps/<ten>_stations.yaml')
    path = (ban_do[:-5] if ban_do.endswith('.yaml') else ban_do) + '_stations.yaml'
    if not os.path.exists(path):
        ap.error(f'T1 dang chay ban do {ban_do} nhung khong co {path}. Ghi ro --stations')
    print(f'File tram (theo ban do T1 dang chay): {path}')
    return path


def main():
    ap = argparse.ArgumentParser(description='Chay nhiem vu qua nhieu tram')
    ap.add_argument('--stations', default='',
                    help='file tram. Bo trong: <ban do T1 dang chay>_stations.yaml (~/maps/.ban_do_dang_chay)')
    ap.add_argument('--seq', default='A,B,home')
    ap.add_argument('--no_wait', action='store_true')
    ap.add_argument('--backoff', type=float, default=0.15, help='lui ra sau gap/tha (m), 0 = tat')
    ap.add_argument('--lap', default='', help='TRAM_GAP,TRAM_THA: lap gap → tha den khi tram gap het hop')
    ap.add_argument('--ve', default='home', help='(--lap) tram ve khi het hop')
    ap.add_argument('--max_vong', type=int, default=10, help='(--lap) so vat toi da')
    ap.add_argument('--tay_moi_chang', action='store_true',
                    help='(--tay) cach cu: mo tien trinh tay moi o moi chang gap, nap trong luc xe chay. Mac dinh '
                         '16/12: 1 tien trinh song suot mission, nap luc xe con dung o home')
    ap.add_argument('--mang', action='store_true',
                    help='(--tay) gap xong giu hop, mang sang tram tha ke tiep, tay dat len be')
    ap.add_argument('--be_tha', default='', help='(--mang) do cao be tha: ten be trong m6_levels.yaml (vd cao)')
    # 23/12/2026: 19:05 mac dinh True → False (giu camera ton ~25 % 1 nhan ca luc xe di). 19:40 tro lai True:
    # bat camera giua duong (con 2.5 m) lam Pi khung vai giay, xe giat, Nav2 huy goal (19:20). Khong ai nhan
    # /image_raw luc xe di (do 19:27), tai giu camera chi la usb_cam giai ma. Da giam tai nen (imu_bias, loc_scan_tay)
    ap.add_argument('--giu_camera', action=argparse.BooleanOptionalAction, default=True,
                    help='(23/12) bat usb_cam 1 lan luc xe dung o home, giu suot mission (aruco_detector van bat / tat '
                         'theo pha tay). --no-giu_camera: tat camera giua chang, bat lai khi gan tram')
    add_dock_args(ap)
    add_cam_args(ap)
    add_thoat_args(ap)
    # 17/12/2026: chot mac dinh cho xe that (xem dau file). Lenh cu co ghi ro tham so van chay nhu cu
    ap.add_argument('--khong_tay', dest='tay', action='store_false', help='khong chay tay (cho Enter / bo qua)')
    ap.add_argument('--khong_mang', dest='mang', action='store_false', help='gap xong khong mang sang tram tha')
    ap.add_argument('--cho_enter', dest='no_wait', action='store_false', help='cho Enter o tram (gia lap tay)')
    ap.add_argument('--log', default='~/log_mission.txt', help="ghi dau ra vao file nay (ghi de). '' = tat")
    ap.set_defaults(tay=True, mang=True, no_wait=True, be_tha='cao', o_tha='0.0', tha_x=0.35,
                    m6=os.path.join(os.path.dirname(os.path.realpath(__file__)), 'gap_nhanh.py'),
                    pre=0.05, backoff=0.05, vmax_cam=0.08, wmax_cam=0.30,
                    # 23/12/2026 (map_lab_c304, tram A sat goc): lui 0.20 m chua du cho xoay ~171 do (dau tay quet
                    # 0.35 m cham be / tuong), thoat chi cho lui 0.10 m → ket. Lui 0.40 m va thoat lui 0.30 m: chay
                    # tron 2 hop. Truoc la lui_cam 0.20, thoat_lui 0.10
                    lui_cam=0.40, thoat_lui=0.30,
                    # 23/12/2026 19:10: camera bat khi con 1 m (~7 s) nhung tren xe that luc tai cao mat 12.5 s moi
                    # len → [C1] khong thay marker. Bat som hon: con 2.5 m (~20 s o 0.13 m/s). Truoc la 1.0
                    cam_som=2.5)
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if a.log:
        ghi_log(a.log)
    if not a.stations:
        a.stations = tram_tu_ban_do(ap)
    if not a.mang:
        a.be_tha = ''
    check_dock_args(ap, a)
    if not 0.0 <= a.backoff <= a.pre:
        ap.error(f'--backoff phai trong 0 .. --pre ({a.pre} m): lui ve phia diem cho, cho da biet la trong')
    map_name, tram = load_stations(a.stations)
    lap = [s.strip() for s in a.lap.split(',') if s.strip()]
    if lap:
        if len(lap) != 2:
            ap.error('--lap can dung 2 tram: TRAM_GAP,TRAM_THA (vd A,B)')
        if a.max_vong < 1:
            ap.error('--max_vong phai >= 1')
        seq = lap + [a.ve]                                  # chi de kiem tra va in danh sach tram
    else:
        seq = [s.strip() for s in a.seq.split(',') if s.strip()]
    missing = [s for s in seq if s not in tram]
    if missing:
        ap.error(f'Khong co tram {missing} trong {a.stations} (co: {list(tram)})')
    if a.mang:
        if not ArmRunner.supported(a):
            ap.error('--mang can --tay va --m6 la gap_nhanh.py (khong dung --tay_muon)')
        cho_gap = None
        for name in (lap + lap if lap else seq):
            v = tram[name]['viec']
            if v == 'gap':
                cho_gap = name
            elif v == 'tha' and cho_gap is not None:
                break
        else:
            ap.error('--mang: thu tu tram phai co tram gap roi toi tram tha (vd A,B,home)')
    if lap:
        g, t = tram[lap[0]], tram[lap[1]]
        if not (g.get('camera') and g['viec'] == 'gap'):
            ap.error(f'--lap: tram {lap[0]} phai la tram camera, viec gap')
        if t['viec'] != 'tha':
            ap.error(f'--lap: tram {lap[1]} phai co viec tha')

    if lap:
        print(f'Ban do {map_name} | LAP {lap[0]} (gap) → {lap[1]} (tha) den khi {lap[0]} het hop, '
              f'roi ve {a.ve}. Toi da {a.max_vong} vat')
    else:
        print(f'Ban do {map_name} | {len(seq)} chang: {" → ".join(seq)}')
    for name in dict.fromkeys(seq):
        s = tram[name]
        print(f'  {name:6s} ({s["x"]:.3f}, {s["y"]:.3f}, {s["yaw"]:.1f}°) vao '
              + (f'CAMERA (tram {s["camera"]})' if s.get('camera') else s['approach'])
              + (f' | {VIEC.get(s["viec"], s["viec"])}' if s['viec'] else '')
              + (f' | diem cho lui {float(s["pre"]):.2f} m' if 'pre' in s and not s.get('camera') else ''))

    pin_cpus(a.cpus)
    rclpy.init(args=sys.argv)
    node = Dock()
    node.thoat = None if a.khong_thoat else ThoatKet(node, a, odom_pose, drive)
    cam = Cam(node) if any(tram[n].get('camera') for n in seq) else None
    visits = {}
    rows = []
    so_vat = None
    giu = {'runner': None, 'tu': ''}        # --mang: tay dang giu hop gap tu tram 'tu'
    # 16/12/2026: 1 tien trinh tay song suot mission (xem dock_cam.ArmRunner, nhieu)
    tay_chung = None
    if ArmRunner.supported(a) and not a.tay_moi_chang and any(tram[n]['viec'] == 'gap' for n in (lap or seq)):
        tay_chung = ArmRunner(a, 'tay', mang=a.mang, be_dat=a.be_tha, nhieu=True)
    t_mission = time.monotonic()
    t_wait_total = 0.0
    status = 'XONG'
    try:
        if not node.client.wait_for_server(timeout_sec=30.0):
            print('Khong thay navigate_to_pose. navigation.launch.py da chay chua?')
            status = 'LOI_NAV2'
            return
        node.wait(1.0)
        if tay_chung is not None:
            print('\n[TAY] Nap tay 1 lan cho ca mission (xe dung yen, Nav2 chua chay) ...')
            tay_chung.start()
            if not tay_chung.cho_san_sang(60.0):
                print('[TAY] LOI: tay khong san sang sau 60 s (xem dong [m6] o tren)')
                status = 'LOI_TAY'
                return
            print(f'[TAY] San sang sau {time.monotonic() - t_mission:.1f} s tu luc bat dau mission')
        if cam is not None and a.giu_camera:
            # 23/12/2026 (xe that): bat usb_cam khi xe gan tram (cach diem cho 1 m) lam ca he ROS khung ~3 s (node moi
            # vao DDS): Nav2 7 Hz, EKF 194 ms, ros2_control ghi 95 ms → STM32 WATCHDOG tay dang cho o HOME.
            # Bat 1 lan o day (xe dung yen, tay chua cho lenh), giu suot mission
            print('[CAM] --giu_camera: bat camera 1 lan, giu suot mission')
            if not cam.power.set('camera', wait=True, timeout=15.0):
                print('[CAM] CANH BAO: camera chua len, cac tram se bat lai nhu cu')

        def tat_cam():
            """Het pha camera / tay o tram: --giu_camera chi tat aruco_detector (ve 'camera'), khong thi tat het."""
            if cam is not None:
                cam.power.set('camera' if a.giu_camera else 'off', wait=False)

        def leg(name, last):
            """Mot chang: toi tram, cho Enter neu co viec, lui ra neu chua phai chang cuoi. Tra ve row."""
            nonlocal t_wait_total
            s = tram[name]
            i = len(rows) + 1
            print(f'\n######## Chang {i}{"" if lap else f"/{len(seq)}"}: → {name} ########')
            runner = None
            if s.get('camera'):
                v = visits.get(name, 0)
                if s['viec'] == 'tha':
                    # 18/12/2026: lap kin tang 1 het cac o roi moi chong tang 2 (dock_cam.place, tang)
                    n_o = len(a.o_tha.split(','))
                    if v >= n_o * a.so_tang:
                        print(f'    LOI: {name} da day {n_o} o x {a.so_tang} tang')
                        return {'ten': name, 'chang': i, 'ket_qua': 'LOI_DAY'}
                    if v >= n_o and v % n_o == 0:
                        print(f'    Tang 1 da kin {n_o} o tai {name}, bat dau chong tang {v // n_o + 1} tu o dau')
                # 14/12/2026: tay khoi dong san trong luc xe di toi tram gap (xem dock_cam.ArmRunner)
                runner = None
                if s['viec'] == 'gap' and giu['runner'] is not None:
                    print(f'    LOI: tay dang giu hop tu {giu["tu"]}, khong gap them o {name}')
                    return {'ten': name, 'chang': i, 'ket_qua': 'LOI_DANG_GIU'}
                if s['viec'] == 'gap' and tay_chung is not None:
                    runner = tay_chung
                    runner.name = name
                elif s['viec'] == 'gap' and ArmRunner.supported(a):
                    runner = ArmRunner(a, name, mang=a.mang, be_dat=a.be_tha)
                    runner.start()
                try:
                    row = run_cam_leg(node, cam, s, name, a, v)
                except BaseException:
                    if runner is not None and runner is not tay_chung:
                        runner.cancel()
                    raise
                visits[name] = v + 1
            else:
                # 'pre' rieng tung tram (file tram): vd home sat tuong, diem cho lui 0.4 m nam trong vung
                # thoi phong cua tuong, Nav2 khong lap duoc duong, xe xoay phuc hoi (xe that 05/12/2026)
                o = a
                if 'pre' in s:
                    o = argparse.Namespace(**vars(a))
                    o.pre = float(s['pre'])
                    o.backoff = min(a.backoff, o.pre)
                row = run_dock(node, (s['x'], s['y'], math.radians(s['yaw'])), s['approach'], o, name=name)
            row['chang'] = i
            hop = row.pop('_hop', None)       # toa do hop tu [C6], giao thang cho tay (khong ghi vao bang)
            dat_xy = row.pop('_dat_xy', (a.tha_x, a.tha_y))     # 18/12: tang 2 dat theo hop tang 1 do duoc
            dat_dz = row.pop('_dat_dz', 0.0)                     # 23/12: bu do cao theo z hop duoi
            cao_be = row.pop('_cao_be', None)                    # 24/12: mat be tram tha (file tram / do duoc)
            rows.append(row)
            ok = row.get('ket_qua') == 'DAT'
            arm_now = ok and a.tay and s.get('camera') and s['viec'] == 'gap'
            dat_now = ok and giu['runner'] is not None and s['viec'] == 'tha'
            if s.get('camera') and not arm_now and not dat_now:
                tat_cam()                               # dock xong, chang sau tu bat lai khi gan tram
            if not arm_now and s.get('camera') and runner is not None and runner is not tay_chung:
                runner.cancel()
            if arm_now:
                kq, t_tay = runner.go(cam.power, hop) if runner is not None else run_arm(a, name, cam.power)
                tat_cam()
                row['tay'] = kq
                row['t_tay_s'] = round(t_tay, 1)
                if kq == 'GIU' and a.mang:
                    giu['runner'], giu['tu'] = runner, name      # xe lui ra va mang hop sang tram tha
                elif kq not in TAY_OK:
                    row['ket_qua'] = f'TAY_{kq}'
                    return row                      # khong lui: tay co the dang o ngoai HOME, nguoi xu ly
            elif dat_now:
                r_dat, giu['runner'] = giu['runner'], None
                kq, t_tay = r_dat.dat(cam.power if cam is not None else None, dat_xy,
                                      a.be_tha, name, tang=row.get('tang', 1), dz=dat_dz, h_be=cao_be)
                tat_cam()
                row['tay'] = kq
                row['t_tay_s'] = round(t_tay, 1)
                if kq not in TAY_OK + ('LECH',):       # tram tha khong can chinh xac (05/12): LECH van di tiep
                    row['ket_qua'] = f'TAY_{kq}'
                    return row
            elif ok and s['viec'] and not a.no_wait:
                t0 = time.monotonic()
                input(f'>>> {VIEC.get(s["viec"], s["viec"])} tai {name}. Nhan Enter khi xong... ')
                row['t_cho_enter_s'] = round(time.monotonic() - t0, 1)
                t_wait_total += row['t_cho_enter_s']
            # Lui ra truoc khi sang tram tiep. Ca khi tram gap het hop: xe dang o diem quan sat sat be
            if last or not (ok or row.get('ket_qua') == 'HET_HOP'):
                return row
            if s.get('camera'):
                # Tram camera: xe dung sat be (11 den 13 cm), lui thang theo odom roi moi xoay
                ok_back, t_back = back_off(node, a.lui_cam, a)
                row['t_lui_s'] = round(t_back, 1)
            elif s['viec'] and a.backoff > 0:
                # Lui ve phia diem cho (nguoc huong vua vao), giu huong xe. Dung sai rong, cham
                tgt = (s['x'], s['y'], math.radians(s['yaw']))
                back = pre_pose(*tgt, s['approach'], min(a.backoff, float(s.get('pre', a.pre))))
                o = argparse.Namespace(**vars(a))
                o.tol_mm, o.tol_deg, o.vmax, o.timeout = 20.0, 2.0, 0.05, 15.0
                print(f'[5] Lui ra {a.backoff * 100:.0f} cm truoc khi sang tram tiep')
                ok_back, t_back = node.approach(back, o)
                row['t_lui_s'] = round(t_back, 1)
                p = node.pose()
                if p is not None:
                    e = in_frame(p, back)
                    print(f'    {"Xong" if ok_back else "CHUA TOI"} sau {t_back:.1f} s, lech '
                          f'{math.hypot(e[0], e[1]) * 1000:.0f} mm, {math.degrees(e[2]):+.1f}°')
            return row

        def failed(row):
            print(f'\nDUNG NHIEM VU: chang {row["chang"]} → {row["ten"]} ket qua {row.get("ket_qua")}')
            return f'LOI_CHANG_{row["chang"]}'

        if lap:
            so_vat = 0
            err = None
            cho_tha = len(a.o_tha.split(',')) * a.so_tang          # 18/12/2026: suc chua tram tha
            for _ in range(a.max_vong):
                if visits.get(lap[1], 0) >= cho_tha:
                    print(f'\n{lap[1]} DA DAY ({cho_tha} cho: {len(a.o_tha.split(","))} o x {a.so_tang} tang) '
                          f'sau {so_vat} vat, {lap[0]} co the van con hop. Ve {a.ve}')
                    break
                r = leg(lap[0], last=False)
                if r.get('ket_qua') == 'HET_HOP':
                    print(f'\n{lap[0]} HET HOP sau {so_vat} vat. Ve {a.ve}')
                    break
                if r.get('ket_qua') != 'DAT':
                    err = failed(r)
                    break
                r = leg(lap[1], last=False)
                if r.get('ket_qua') == 'DAY':
                    # 23/12/2026: camera thay be tha da kin (ke ca hop de san truoc mission). Tay VAN GIU HOP
                    print(f'\n{lap[1]} DA DAY theo camera (tinh ca hop de san). Tay van giu hop: nguoi do hop, '
                          f'mo kep (che do TAY: giu LB, RB), roi dua tay ve HOME')
                if r.get('ket_qua') != 'DAT':
                    err = failed(r)
                    break
                so_vat += 1
            else:
                print(f'\nCANH BAO: da cho du {a.max_vong} vat (--max_vong), {lap[0]} co the van con hop. Ve {a.ve}')
            if err is None:
                r = leg(a.ve, last=True)
                err = None if r.get('ket_qua') == 'DAT' else failed(r)
            status = err or 'XONG'
        else:
            for k, name in enumerate(seq):
                r = leg(name, last=(k == len(seq) - 1))
                if r.get('ket_qua') != 'DAT':
                    status = failed(r)
                    break
    except KeyboardInterrupt:
        node.stop()
        print('\nCtrl+C: dung nhiem vu')
        status = 'HUY'
    finally:
        if giu['runner'] is not None:
            print(f'\nCANH BAO: tay VAN GIU HOP gap tu {giu["tu"]} (o CARRY_F). Lay hop ra, mo kep bang console')
            giu['runner'].cancel()
        elif tay_chung is not None:
            tay_chung.cancel()                  # tay o HOME, dang cho lenh: thoat sach
        t_total = time.monotonic() - t_mission
        if rows:
            print('\n==================== TONG KET NHIEM VU ====================')
            print(f'{"chang":>5} {"tram":>6} {"ket qua":>12} {"Nav2":>6} {"tiep can":>8} {"tinh chinh":>10} '
                  f'{"lui":>5} '
                  f'{"tong":>6} {"doc mm":>7} {"ngang mm":>8} {"goc °":>6}')
            for r in rows:
                def g(k, m=1.0, f='.1f'):
                    v = r.get(k)
                    return format(v * m, f) if isinstance(v, (int, float)) else '-'
                print(f'{r.get("chang", ""):>5} {r["ten"]:>6} {r.get("ket_qua", "-"):>12} {g("t_nav_s"):>6} '
                      f'{g("t_tiep_can_s"):>8} {g("t_tinh_chinh_s"):>10} {g("t_lui_s"):>5} {g("t_tong_s"):>6} '
                      f'{g("cuoi_doc", 1000):>7} {g("cuoi_ngang", 1000):>8} {g("cuoi_dyaw_deg", 1.0, ".2f"):>6}')
            t_move = sum(r.get('t_tong_s', 0.0) + r.get('t_lui_s', 0.0) for r in rows)
            if so_vat is not None:
                print(f'So vat da cho: {so_vat}')
            print(f'Trang thai: {status} | di chuyen {t_move:.1f} s | cho Enter {t_wait_total:.1f} s | '
                  f'tong {t_total:.1f} s (dong ho that)')
            print('===========================================================')
            path = os.path.expanduser(f'~/mission_log_{time.strftime("%Y%m%d_%H%M%S")}.csv')
            cols = ['chang'] + COLS + ['t_cho_enter_s', 't_lui_s', 'tay', 't_tay_s']
            with open(path, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(cols)
                for r in rows:
                    w.writerow([round(r[c], 4) if isinstance(r.get(c), float) else r.get(c, '') for c in cols])
            print(f'Log: {path}')
        node.stop()
        if cam is not None:
            try:
                cam.power.restore()
            except Exception:  # noqa: BLE001  (Ctrl+C luc dang tat: khong de loi che tong ket)
                pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
