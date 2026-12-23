#!/usr/bin/env python3
"""Kiem tra ban do SLAM va xuat anh PNG ro (23/12/2026). Khong can ROS, chi can python3-opencv, numpy, yaml.

  python3 xuat_anh_ban_do.py ~/maps/map_lab_c304.yaml
  python3 xuat_anh_ban_do.py ~/maps/map_lab_c304.yaml --k 6 --out ~/Desktop/ban_do.png

In ra man hinh: kich thuoc, do phan giai, dien tich da quet, tung tram (HOME, A, B) va khoang cach tu tam xe
tai tram toi vat can gan nhat (can >= 0.20 m, ban kinh noi tiep xe 0.195 m).
Anh <ten>_ro.png: o trong trang, vat can den, chua biet xam nhat, luoi 1 m, thuoc 1 m, be (vung_be) to do,
diem quan sat A, B mui ten xanh duong, HOME mui ten xanh la, cat bot vung chua biet ben ngoai.
"""

import argparse
import math
import os
import sys
import time

import cv2
import numpy as np
import yaml

NGUONG_CACH = 0.20      # m, tam xe toi vat can toi thieu


def main():
    ap = argparse.ArgumentParser(description='Kiem tra ban do va xuat PNG ro')
    ap.add_argument('map', help='file .yaml cua ban do (map_saver_cli)')
    ap.add_argument('--k', type=int, default=5, help='phong to moi o thanh k x k pixel')
    ap.add_argument('--stations', default='', help='file tram. Bo trong: <map>_stations.yaml')
    ap.add_argument('--out', default='', help='file PNG ra. Bo trong: <map>_ro.png')
    ap.add_argument('--le', type=float, default=0.5, help='giu them le quanh vung da quet (m)')
    a = ap.parse_args()

    f_yaml = os.path.expanduser(a.map)
    with open(f_yaml, encoding='utf-8') as f:
        m = yaml.safe_load(f)
    f_img = m['image'] if os.path.isabs(m['image']) else os.path.join(os.path.dirname(f_yaml), m['image'])
    img = cv2.imread(f_img, cv2.IMREAD_GRAYSCALE)
    if img is None:
        sys.exit(f'Khong doc duoc anh {f_img}')
    res = float(m['resolution'])
    ox, oy = float(m['origin'][0]), float(m['origin'][1])
    neg = int(m.get('negate', 0))
    occ_th, free_th = float(m.get('occupied_thresh', 0.65)), float(m.get('free_thresh', 0.25))
    h, w = img.shape
    p = (img.astype(np.float32) / 255.0) if neg else (255 - img.astype(np.float32)) / 255.0
    chiem = p > occ_th
    trong = (p < free_th) & (img != 205)     # map_saver ghi o chua biet = 205 (p 0.196 < free_thresh 0.25)
    biet = chiem | trong

    goc = os.path.splitext(f_yaml)[0]
    f_st = os.path.expanduser(a.stations) if a.stations else goc + '_stations.yaml'
    tram = {}
    if os.path.isfile(f_st):
        with open(f_st, encoding='utf-8') as f:
            tram = (yaml.safe_load(f) or {}).get('tram', {}) or {}

    def o_cua(x, y):        # toa do map → (cot, hang) trong anh goc
        return (x - ox) / res, (h - 1) - (y - oy) / res

    # ---------- kiem tra ----------
    print(f'Ban do  : {f_yaml}')
    print(f'Kich thuoc: {w} x {h} o = {w * res:.2f} x {h * res:.2f} m, {res * 100:.1f} cm/o')
    print(f'Da quet : {np.count_nonzero(biet) * res * res:.1f} m² (trong {np.count_nonzero(trong) * res * res:.1f} m², '
          f'vat can {np.count_nonzero(chiem) * res * res:.1f} m²)')
    dt = cv2.distanceTransform((~chiem).astype(np.uint8), cv2.DIST_L2, 5) * res
    if not tram:
        print(f'Khong co file tram {f_st}')
    loi = 0
    for ten, s in tram.items():
        if 'x' not in s:
            continue
        c, r = o_cua(float(s['x']), float(s['y']))
        ci, ri = int(round(c)), int(round(r))
        if not (0 <= ci < w and 0 <= ri < h):
            print(f'  {ten:<5} ({s["x"]:+.2f}, {s["y"]:+.2f}) NGOAI BAN DO')
            loi += 1
            continue
        d = float(dt[ri, ci])
        ok = d >= NGUONG_CACH and trong[ri, ci]
        loi += not ok
        print(f'  {ten:<5} ({float(s["x"]):+.2f}, {float(s["y"]):+.2f}, {float(s["yaw"]):+6.1f}°) '
              f'cach vat can {d:.2f} m  {"OK" if ok else "CAN KIEM TRA (gan vat can hoac o chua trong)"}')
    print('Ket qua kiem tra tram: ' + ('DAT' if loi == 0 else f'{loi} tram can kiem tra'))

    # ---------- ve ----------
    k = max(1, a.k)
    nen = np.full((h, w, 3), 175, np.uint8)
    nen[trong] = (255, 255, 255)
    nen[chiem] = (20, 20, 20)
    big = cv2.resize(nen, (w * k, h * k), interpolation=cv2.INTER_NEAREST)
    lop = big.copy()

    def px(x, y):
        c, r = o_cua(x, y)
        return int(round((c + 0.5) * k)), int(round((r + 0.5) * k))

    # luoi 1 m theo goc ban do
    x0, x1 = ox, ox + w * res
    y0, y1 = oy, oy + h * res
    for gx in np.arange(math.ceil(x0), x1, 1.0):
        cv2.line(lop, px(gx, y0), px(gx, y1), (225, 200, 160), 1)
    for gy in np.arange(math.ceil(y0), y1, 1.0):
        cv2.line(lop, px(x0, gy), px(x1, gy), (225, 200, 160), 1)
    cv2.addWeighted(lop, 0.5, big, 0.5, 0, big)
    big[np.repeat(np.repeat(chiem, k, 0), k, 1)] = (20, 20, 20)       # vat can de len luoi

    font = cv2.FONT_HERSHEY_SIMPLEX
    for ten, s in tram.items():
        if s.get('vung_be'):
            pts = np.array([px(float(q[0]), float(q[1])) for q in s['vung_be']], np.int32)
            ov = big.copy()
            cv2.fillPoly(ov, [pts], (40, 40, 230))
            cv2.addWeighted(ov, 0.55, big, 0.45, 0, big)
            cv2.polylines(big, [pts], True, (0, 0, 200), 2, cv2.LINE_AA)
        if 'x' not in s:
            continue
        x, y, yw = float(s['x']), float(s['y']), math.radians(float(s['yaw']))
        mau = (40, 160, 40) if ten == 'home' else (200, 110, 20)
        p0 = px(x, y)
        p1 = px(x + 0.35 * math.cos(yw), y + 0.35 * math.sin(yw))
        cv2.circle(big, p0, max(4, k + 2), mau, -1, cv2.LINE_AA)
        cv2.arrowedLine(big, p0, p1, mau, 3, cv2.LINE_AA, tipLength=0.3)
        nhan = 'HOME' if ten == 'home' else f'{ten} ({s.get("viec", "")})'
        cv2.putText(big, nhan, (p0[0] + 10, p0[1] - 10), font, 0.6, (255, 255, 255), 4, cv2.LINE_AA)
        cv2.putText(big, nhan, (p0[0] + 10, p0[1] - 10), font, 0.6, mau, 2, cv2.LINE_AA)

    # cat vung chua biet ben ngoai
    ys, xs = np.nonzero(biet)
    le = int(a.le / res)
    if len(xs):
        c0, c1 = max(0, xs.min() - le) * k, min(w, xs.max() + le + 1) * k
        r0, r1 = max(0, ys.min() - le) * k, min(h, ys.max() + le + 1) * k
        big = big[r0:r1, c0:c1]

    # thanh tieu de + thuoc 1 m
    H, W = big.shape[:2]
    dau = np.full((60, W, 3), 255, np.uint8)
    tieu_de = f'{os.path.basename(goc)}  |  {w * res:.1f} x {h * res:.1f} m, {res * 100:.0f} cm/o  |  {time.strftime("%d/%m/%Y")}'
    cv2.putText(dau, tieu_de, (10, 25), font, 0.6, (0, 0, 0), 1, cv2.LINE_AA)
    l1m = int(round(k / res))
    cv2.line(dau, (10, 45), (10 + l1m, 45), (0, 0, 0), 3)
    cv2.putText(dau, '1 m', (16 + l1m, 50), font, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(dau, 'trang: trong  den: vat can  xam: chua quet  do: be  luoi: 1 m',
                (40 + l1m + 30, 50), font, 0.45, (80, 80, 80), 1, cv2.LINE_AA)
    out = np.vstack([dau, big])
    f_out = os.path.expanduser(a.out) if a.out else goc + '_ro.png'
    cv2.imwrite(f_out, out)
    print(f'Da ghi {f_out} ({out.shape[1]} x {out.shape[0]} px)')


if __name__ == '__main__':
    main()
