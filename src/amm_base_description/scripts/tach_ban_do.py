#!/usr/bin/env python3
"""TACH BAN DO SLAM thanh TUONG (co dinh) va DO DI DONG (chan ban, chan ghe) - 21/12/2026.

Van de: luc quet SLAM co ghe trong phong, ban do luu chan ghe thanh o chiem. Ghe doi di roi, static_layer
cua global costmap van giu cac o do (raytrace cua obstacle_layer khong xoa duoc o cua static_layer), planner
van ne "bong ma" ghe. AMCL cung so khop scan voi chan ghe khong con o do.

Cach lam (khong can camera): lidar 2D chi thay CHAN ban ghe, la cac cum nho 2-5 cm tach roi nhau. Tuong, ke,
tu la thanh phan dai va lien mach. Loc theo kich thuoc thanh phan lien thong:
  1. O chiem cua ban do (pixel <= nguong chiem). Noi lien cac khuc tuong dut quang ngan (--noi) TRUOC khi
     dan nhan, de tuong xa lidar bi dut net khong bi xep nham thanh do di dong.
  2. Thanh phan dai >= --dai (m) hoac >= --so_o o: TUONG, giu. Con lai: DO DI DONG, xoa khoi ban do.
     Thanh phan chua mot diem --giu: luon giu (cot, chan ke co dinh).
  3. Vung mem: noi rong do di dong --mem_r (m). Ghi vao <map>_mem.pgm, vung_cam.py gop vao mat na keepout
     voi gia tri --mem (0-99): planner tranh bot cho ghe hay dung, nhung van di qua duoc.

  ros2 run amm_base_description tach_ban_do.py --map ~/maps/amm_lab14.yaml
    → ~/maps/amm_lab14_tinh.pgm/.yaml   ban do chi con tuong (localization.launch.py tu nap neu co, tinh:=auto)
    → ~/maps/amm_lab14_mem.pgm          vung mem (den = mem)
    → ~/maps/amm_lab14_tach_xem.png     anh xem: xam = tuong giu, do = do di dong da xoa, cam = vung mem
    → ~/maps/amm_lab14_keepout.pgm/.yaml   neu co file tram: goi vung_cam.py de gop be + vung mem

Ban do goc KHONG bi sua. Tat: localization.launch.py tinh:=false (dung ban do goc), keepout chi con be neu
xoa <map>_mem.pgm roi chay lai vung_cam.py.
"""

import argparse
import os
import subprocess
import sys

import cv2
import numpy as np
import yaml


def load_map(path):
    path = os.path.expanduser(path)
    with open(path, encoding='utf-8') as f:
        m = yaml.safe_load(f)
    img_path = m['image'] if os.path.isabs(m['image']) else os.path.join(os.path.dirname(path), m['image'])
    img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        sys.exit(f'Khong doc duoc anh map {img_path}')
    return m, img


def goc_ten(map_yaml):
    """~/maps/amm_lab14.yaml hoac amm_lab14_tinh.yaml → ~/maps/amm_lab14 (khong duoi)."""
    base = os.path.splitext(os.path.expanduser(map_yaml))[0]
    return base[:-5] if base.endswith('_tinh') else base


def dia(r_o):
    """Phan tu cau truc hinh tron ban kinh r_o o (>= 0)."""
    k = 2 * int(round(r_o)) + 1
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))


def main():
    ap = argparse.ArgumentParser(description='Tach ban do SLAM thanh tuong va do di dong (chan ban ghe)')
    ap.add_argument('--map', required=True, help='ban do goc .yaml (map_saver_cli)')
    ap.add_argument('--dai', type=float, default=0.50, help='thanh phan dai >= chung nay (m) la tuong')
    ap.add_argument('--so_o', type=int, default=40, help='thanh phan >= chung nay o la tuong')
    ap.add_argument('--noi', type=float, default=0.10,
                    help='noi lien khuc tuong dut quang toi chung nay (m) truoc khi dan nhan. Nho hon khoang '
                         'cach 2 chan ghe (~0.4 m) de khong gop chan ghe thanh tuong')
    ap.add_argument('--giu', action='append', default=[], metavar='X,Y',
                    help='luon giu thanh phan chua diem nay (m, frame map). Lap lai duoc. Vd cot nho co dinh')
    ap.add_argument('--mem', type=int, default=0,
                    help='gia tri mat na vung mem 0-99 (cost = gia tri x 2.54). 0 (mac dinh 22/12): tat. 50 → '
                         'cost 127. Nguoi dung uu tien di qua khe (21/12) nen tat: do di dong chi biet qua lidar')
    ap.add_argument('--mem_r', type=float, default=0.30, help='noi rong do di dong thanh vung mem (m)')
    ap.add_argument('--stations', default='', help='file tram de gop be vao keepout. Bo trong: <map>_stations.yaml')
    ap.add_argument('--khong_keepout', action='store_true', help='khong goi vung_cam.py')
    a = ap.parse_args()

    m, img = load_map(a.map)
    res = float(m['resolution'])
    ox, oy = float(m['origin'][0]), float(m['origin'][1])
    h, w = img.shape
    negate = int(m.get('negate', 0))
    occ_th = float(m.get('occupied_thresh', 0.65))
    # map_server: p = (255 - pixel) / 255 (negate 0). Chiem khi p > occupied_thresh
    p = (img.astype(np.float32) / 255.0) if negate else ((255.0 - img.astype(np.float32)) / 255.0)
    chiem = (p > occ_th).astype(np.uint8)
    if not chiem.any():
        sys.exit('Ban do khong co o chiem nao')

    # 1. Dan nhan tren anh da noi lien (chi de xep loai), roi gan nhan ve o chiem goc
    r_noi = a.noi / res / 2.0
    noi = cv2.morphologyEx(chiem, cv2.MORPH_CLOSE, dia(r_noi)) if r_noi >= 0.5 else chiem.copy()
    noi |= chiem
    n, nhan, stats, _ = cv2.connectedComponentsWithStats(noi, connectivity=8)

    giu_nhan = set()
    for s in a.giu:
        x, y = (float(v) for v in s.split(','))
        i, j = int((x - ox) / res), (h - 1) - int((y - oy) / res)
        r = max(1, int(round(0.15 / res)))
        vung = nhan[max(0, j - r):j + r + 1, max(0, i - r):i + r + 1]
        found = set(int(v) for v in np.unique(vung) if v > 0)
        if not found:
            print(f'  --giu {s}: khong co o chiem nao trong 15 cm')
        giu_nhan |= found

    tuong = np.zeros_like(chiem, dtype=bool)
    di_dong = np.zeros_like(chiem, dtype=bool)
    ds = []
    for k in range(1, n):
        x0, y0, cw, ch, so_o = (int(v) for v in stats[k])
        o_goc = (nhan == k) & (chiem > 0)
        so_goc = int(np.count_nonzero(o_goc))
        dai_m = max(cw, ch) * res
        if dai_m >= a.dai or so_goc >= a.so_o or k in giu_nhan:
            tuong |= o_goc
        else:
            di_dong |= o_goc
            cx = ox + (x0 + cw / 2.0) * res
            cy = oy + (h - y0 - ch / 2.0) * res
            ds.append((cx, cy, cw * res, ch * res, so_goc))

    # 2. Ban do tinh: o do di dong → trong
    tinh = img.copy()
    tinh[di_dong] = 0 if negate else 254

    # 3. Vung mem: noi rong do di dong. Khong de len tuong
    mem = cv2.dilate(di_dong.astype(np.uint8), dia(a.mem_r / res)) > 0
    mem &= ~tuong

    goc = goc_ten(a.map)
    tinh_pgm = goc + '_tinh.pgm'
    cv2.imwrite(tinh_pgm, tinh)
    y_tinh = dict(m)
    y_tinh['image'] = os.path.basename(tinh_pgm)
    with open(goc + '_tinh.yaml', 'w', encoding='utf-8') as f:
        f.write(f'# Ban do chi con tuong, sinh boi tach_ban_do.py tu {os.path.basename(a.map)} '
                f'(--dai {a.dai} --so_o {a.so_o} --noi {a.noi})\n')
        yaml.safe_dump(y_tinh, f, sort_keys=False)

    # Mat na mem: den = mem. vung_cam.py doc file nay va gia tri --mem trong file _mem.yaml
    mem_img = np.full((h, w), 255, np.uint8)
    mem_img[mem] = 0
    cv2.imwrite(goc + '_mem.pgm', mem_img)
    with open(goc + '_mem.yaml', 'w', encoding='utf-8') as f:
        yaml.safe_dump({'image': os.path.basename(goc) + '_mem.pgm', 'gia_tri': int(a.mem), 'mem_r': a.mem_r,
                        'resolution': res, 'origin': [ox, oy, 0.0]}, f, sort_keys=False)

    xem = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    xem[mem] = (0, 165, 255)
    xem[tuong] = (90, 90, 90)
    xem[di_dong] = (0, 0, 255)
    cv2.imwrite(goc + '_tach_xem.png', cv2.resize(xem, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST))

    print(f'Ban do {os.path.basename(a.map)}: {w} x {h} o, {res * 100:.1f} cm/o')
    print(f'  Tuong giu: {int(np.count_nonzero(tuong))} o. Do di dong xoa: {int(np.count_nonzero(di_dong))} o '
          f'trong {len(ds)} cum. Vung mem: {int(np.count_nonzero(mem))} o (gia tri {a.mem}, cost {round(a.mem * 2.54)})')
    for cx, cy, dx, dy, so in sorted(ds, key=lambda d: (-d[4], d[0])):
        print(f'    cum ({cx:+.2f}, {cy:+.2f}) m  {dx * 100:.0f} x {dy * 100:.0f} cm  {so} o')
    print(f'Da ghi {goc}_tinh.yaml, {goc}_mem.pgm, anh xem {goc}_tach_xem.png')
    print('  Anh xem: xam = tuong giu, do = do di dong da xoa, cam = vung mem')

    if a.khong_keepout:
        return
    st = os.path.expanduser(a.stations) if a.stations else goc + '_stations.yaml'
    args = ['--map', goc + '.yaml']
    if os.path.isfile(st):
        args += ['--stations', st]
    else:
        print(f'Khong co file tram {st}: keepout chi co vung mem')
    vc = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'vung_cam.py')
    cmd = [sys.executable, vc] if os.path.isfile(vc) else ['ros2', 'run', 'amm_base_description', 'vung_cam.py']
    r = subprocess.run(cmd + args, capture_output=True, text=True)
    print((r.stdout + r.stderr).strip()[-800:])


if __name__ == '__main__':
    main()
