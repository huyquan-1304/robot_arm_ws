#!/usr/bin/env python3
"""Bang tong ket buoi quet ban do DA XONG (23/12/2026), dung lai tu file, khong can ROS dang chay.

Cung bo cuc voi trang_thai_slam.py (SLAM, xe, hoc tram, luu ban do, nhat ky) nhung doc tu:
  ~/maps/<ten>.yaml / .pgm / .posegraph / _keepout.yaml / _stations.yaml   (ban do, tram, gio luu)
  ~/ket_qua_do/slam_<ten>_*.txt     (nhat ky cua trang_thai_slam.py, lay file moi nhat)
  ~/log_t1.txt                      (dong loc_scan_tay "10 s: loc ...", neu con)
Nhat ky duoc loc: bo cac lan SLAM chinh nho (< --khep_cm, < --khep_do), gom lai thanh 1 dong thong ke.

  python3 tong_ket_quet.py --ten map_lab_c304
  python3 tong_ket_quet.py --ten map_lab_c304 --thu_muc ~/minh_chung_23_12/ban_do --ket_qua ~/minh_chung_23_12/ket_qua
Ghi them ra <ket_qua>/bang_tong_ket_<ten>.txt (khong mau) de nop minh chung.
"""

import argparse
import glob
import math
import os
import re
import time

import cv2
import numpy as np
import yaml

XANH, VANG, DAM, MO, HET = '\033[32m', '\033[33m', '\033[1m', '\033[2m', '\033[0m'
NGUONG_CACH = 0.20
RE_CHINH = re.compile(r'SLAM chinh (?:lon|LON) map → odom: ([\d.]+) cm, ([\d.]+) do')


def gio(t):
    return time.strftime('%H:%M:%S %d/%m', time.localtime(t))


def doc_map(f_yaml):
    with open(f_yaml, encoding='utf-8') as f:
        m = yaml.safe_load(f)
    f_img = m['image'] if os.path.isabs(m['image']) else os.path.join(os.path.dirname(f_yaml), m['image'])
    img = cv2.imread(f_img, cv2.IMREAD_GRAYSCALE)
    p = (255 - img.astype(np.float32)) / 255.0
    if int(m.get('negate', 0)):
        p = 1.0 - p
    chiem = p > float(m.get('occupied_thresh', 0.65))
    trong = (p < float(m.get('free_thresh', 0.25))) & (img != 205)
    return m, img, chiem, trong


def main():
    ap = argparse.ArgumentParser(description='Bang tong ket buoi quet ban do da xong')
    ap.add_argument('--ten', required=True)
    ap.add_argument('--thu_muc', default='~/maps')
    ap.add_argument('--ket_qua', default='~/ket_qua_do')
    ap.add_argument('--log', default='~/log_t1.txt')
    ap.add_argument('--khep_cm', type=float, default=15.0, help='chinh map → odom >= chung nay: giu trong nhat ky')
    ap.add_argument('--khep_do', type=float, default=3.0)
    a = ap.parse_args()

    base = os.path.join(os.path.expanduser(a.thu_muc), a.ten)
    kq = os.path.expanduser(a.ket_qua)
    L = []
    ok = f'{XANH}✔{HET}'
    cho = f'{VANG}…{HET}'

    # ---------- nhat ky ----------
    ds = sorted(glob.glob(os.path.join(kq, f'slam_{a.ten}_*.txt')), key=os.path.getmtime)
    dong = []
    if ds:
        with open(ds[-1], encoding='utf-8') as f:
            for s in f:
                s = s.rstrip('\n')
                if len(s) > 10 and s[2] == ':' and s[5] == ':':
                    dong.append((s[:8], s[10:].strip()))
    chinh = [(t, float(m.group(1)), float(m.group(2))) for t, s in dong for m in [RE_CHINH.search(s)] if m]
    lon = [c for c in chinh if c[1] >= a.khep_cm or c[2] >= a.khep_do]

    def moc(tu):
        for t, s in dong:
            if s.startswith(tu):
                return t
        return ''

    L.append(f'{DAM}AMM — TONG KET BUOI QUET BAN DO {a.ten}{HET}')
    if dong:
        L.append(f'Bat dau theo doi {dong[0][0]}, ket thuc {dong[-1][0]}   ({os.path.basename(ds[-1])})')
    L.append('')

    # ---------- 1. SLAM ----------
    L.append(f'{DAM}1. SLAM{HET}')
    t = moc('SLAM: slam_toolbox')
    L.append(f'  {ok if t else cho} slam_toolbox kich hoat {t}')
    t = moc('SLAM: nhan ban do dau tien')
    L.append(f'  {ok if t else cho} Nhan ban do dau tien {t}')
    if os.path.isfile(base + '.yaml'):
        m, img, chiem, trong = doc_map(base + '.yaml')
        res = float(m['resolution'])
        h, w = img.shape
        L.append(f'  {ok} Ban do {w} x {h} o ({w * res:.1f} x {h * res:.1f} m), {res * 100:.0f} cm/o | da quet '
                 f'{np.count_nonzero(chiem | trong) * res * res:.1f} m² (trong {np.count_nonzero(trong) * res * res:.1f} m²)')
    t = moc('Loc diem lidar')
    loc = ''
    f_log = os.path.expanduser(a.log)
    if os.path.isfile(f_log):
        with open(f_log, errors='ignore') as f:
            for s in f:
                if 'loc_scan_tay' in s and '10 s: loc' in s:
                    loc = s[s.index('10 s: loc'):].strip()
    L.append(f'  {ok if t else cho} Loc diem lidar trung tay {t}' + (f'  {MO}(cuoi: {loc}){HET}' if loc else ''))
    L.append('')

    # ---------- 2. SLAM chinh map → odom ----------
    L.append(f'{DAM}2. XE / KHEP VONG{HET}')
    if chinh:
        L.append(f'  SLAM chinh map → odom {len(chinh)} lan, lon nhat {max(c[1] for c in chinh):.1f} cm / '
                 f'{max(c[2] for c in chinh):.1f} do. Nghi khep vong (>= {a.khep_cm:.0f} cm hoac {a.khep_do:.0f} do): '
                 f'{len(lon)} lan')
    else:
        L.append('  Khong co du lieu SLAM chinh trong nhat ky')
    L.append('')

    # ---------- 3. Tram ----------
    L.append(f'{DAM}3. HOC TRAM{HET}   ({base}_stations.yaml)')
    tram = {}
    if os.path.isfile(base + '_stations.yaml'):
        with open(base + '_stations.yaml', encoding='utf-8') as f:
            tram = (yaml.safe_load(f) or {}).get('tram', {}) or {}
    dt = None
    if os.path.isfile(base + '.yaml'):
        dt = cv2.distanceTransform((~chiem).astype(np.uint8), cv2.DIST_L2, 5) * res
        ox, oy = float(m['origin'][0]), float(m['origin'][1])
    for n in ('home', 'A', 'B'):
        s = tram.get(n)
        if not s or 'x' not in s:
            L.append(f'  {cho} {n:<4} chua hoc')
            continue
        cach = ''
        if dt is not None:
            c = int(round((float(s['x']) - ox) / res))
            r = int(round((h - 1) - (float(s['y']) - oy) / res))
            if 0 <= c < w and 0 <= r < h:
                d = float(dt[r, c])
                cach = f'cach vat can {d:.2f} m {"OK" if d >= NGUONG_CACH else "GAN"}'
        viec = s.get('viec') or ('goc ban do' if n == 'home' else '')
        L.append(f'  {ok} {n:<4} ({float(s["x"]):+.2f}, {float(s["y"]):+.2f}, {float(s["yaw"]):+.0f}°) {viec:<10} {cach}')
        if n != 'home' and s.get('luu'):
            L.append(f'         {MO}{s["luu"]}{HET}')
    L.append('')

    # ---------- 4. Luu ----------
    L.append(f'{DAM}4. LUU BAN DO{HET}')
    for duoi in ('.yaml', '.pgm', '.posegraph', '_keepout.yaml', '_stations.yaml'):
        f = base + duoi
        if os.path.isfile(f):
            L.append(f'  {ok} {a.ten}{duoi:<15} {gio(os.path.getmtime(f))}  {os.path.getsize(f) / 1024:.0f} KB')
        else:
            L.append(f'  {cho} {a.ten}{duoi:<15} khong co')
    L.append('')

    # ---------- 5. Nhat ky gon ----------
    L.append(f'{DAM}5. NHAT KY (da loc){HET}')
    bo = 0
    for t, s in dong:
        mm = RE_CHINH.search(s)
        if mm and float(mm.group(1)) < a.khep_cm and float(mm.group(2)) < a.khep_do:
            bo += 1
            continue
        if s.startswith('Tram ') and 'co trong file tram' in s:
            continue
        L.append(f'  {t}  {s.replace("(thuong la khep vong)", "(nghi khep vong)")[:120]}')
    if bo:
        L.append(f'  {MO}(da an {bo} lan SLAM chinh nho < {a.khep_cm:.0f} cm / {a.khep_do:.0f} do: bu truot banh, binh thuong){HET}')

    txt = '\n'.join(L)
    print(txt)
    os.makedirs(kq, exist_ok=True)
    f_out = os.path.join(kq, f'bang_tong_ket_{a.ten}.txt')
    with open(f_out, 'w', encoding='utf-8') as f:
        f.write(re.sub(r'\x1b\[[0-9;]*m', '', txt) + '\n')
    print(f'\nDa ghi {f_out}')


if __name__ == '__main__':
    main()
