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
  Sau gap / tha: lui thang --lui_cam (0.20 m) theo odom. Can chay them: camera, dock_vision.py.
  Tham so camera (--khe, --n_obs, --o_tha, --sau_tha, --lui_cam...) xem dock_cam.py.

  MO PHONG:
    ros2 run amm_base_description mission.py \
      --stations $(ros2 pkg prefix amm_base_description)/share/amm_base_description/config/stations_amm_room.yaml \
      --ros-args -p use_sim_time:=true
  XE THAT (vi du):
    ros2 run amm_base_description mission.py --stations ~/maps/amm_lab3_stations.yaml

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
from dock_cam import Cam, add_cam_args, back_off, run_cam_leg  # noqa: E402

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


def main():
    ap = argparse.ArgumentParser(description='Chay nhiem vu qua nhieu tram')
    ap.add_argument('--stations', required=True)
    ap.add_argument('--seq', default='A,B,A,B,home')
    ap.add_argument('--no_wait', action='store_true')
    ap.add_argument('--backoff', type=float, default=0.15, help='lui ra sau gap/tha (m), 0 = tat')
    add_dock_args(ap)
    add_cam_args(ap)
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    check_dock_args(ap, a)
    if not 0.0 <= a.backoff <= a.pre:
        ap.error(f'--backoff phai trong 0 .. --pre ({a.pre} m): lui ve phia diem cho, cho da biet la trong')
    map_name, tram = load_stations(a.stations)
    seq = [s.strip() for s in a.seq.split(',') if s.strip()]
    missing = [s for s in seq if s not in tram]
    if missing:
        ap.error(f'Khong co tram {missing} trong {a.stations} (co: {list(tram)})')

    print(f'Ban do {map_name} | {len(seq)} chang: {" → ".join(seq)}')
    for name in dict.fromkeys(seq):
        s = tram[name]
        print(f'  {name:6s} ({s["x"]:.3f}, {s["y"]:.3f}, {s["yaw"]:.1f}°) vao '
              + (f'CAMERA (tram {s["camera"]})' if s.get('camera') else s['approach'])
              + (f' | {VIEC.get(s["viec"], s["viec"])}' if s['viec'] else '')
              + (f' | diem cho lui {float(s["pre"]):.2f} m' if 'pre' in s and not s.get('camera') else ''))

    rclpy.init(args=sys.argv)
    node = Dock()
    cam = Cam(node) if any(tram[n].get('camera') for n in seq) else None
    visits = {}
    rows = []
    t_mission = time.monotonic()
    t_wait_total = 0.0
    status = 'XONG'
    try:
        if not node.client.wait_for_server(timeout_sec=30.0):
            print('Khong thay navigate_to_pose. navigation.launch.py da chay chua?')
            status = 'LOI_NAV2'
            return
        node.wait(1.0)
        for i, name in enumerate(seq, 1):
            s = tram[name]
            print(f'\n######## Chang {i}/{len(seq)}: → {name} ########')
            if s.get('camera'):
                row = run_cam_leg(node, cam, s, name, a, visits.get(name, 0))
                visits[name] = visits.get(name, 0) + 1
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
            rows.append(row)
            if row.get('ket_qua') != 'DAT':
                print(f'\nDUNG NHIEM VU: chang {i} → {name} ket qua {row.get("ket_qua")}')
                status = f'LOI_CHANG_{i}'
                break
            if s['viec'] and not a.no_wait:
                t0 = time.monotonic()
                input(f'>>> {VIEC.get(s["viec"], s["viec"])} tai {name}. Nhan Enter khi xong... ')
                row['t_cho_enter_s'] = round(time.monotonic() - t0, 1)
                t_wait_total += row['t_cho_enter_s']
            if s.get('camera') and i < len(seq):
                # Tram camera: xe dung sat be (11 den 13 cm), lui thang theo odom roi moi xoay
                ok_back, t_back = back_off(node, a.lui_cam, a)
                row['t_lui_s'] = round(t_back, 1)
            elif s['viec'] and a.backoff > 0 and i < len(seq):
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
    except KeyboardInterrupt:
        node.stop()
        print('\nCtrl+C: dung nhiem vu')
        status = 'HUY'
    finally:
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
            print(f'Trang thai: {status} | di chuyen {t_move:.1f} s | cho Enter {t_wait_total:.1f} s | '
                  f'tong {t_total:.1f} s (dong ho that)')
            print('===========================================================')
            path = os.path.expanduser(f'~/mission_log_{time.strftime("%Y%m%d_%H%M%S")}.csv')
            cols = ['chang'] + COLS + ['t_cho_enter_s', 't_lui_s']
            with open(path, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(cols)
                for r in rows:
                    w.writerow([round(r[c], 4) if isinstance(r.get(c), float) else r.get(c, '') for c in cols])
            print(f'Log: {path}')
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
