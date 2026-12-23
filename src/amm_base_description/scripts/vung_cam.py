#!/usr/bin/env python3
"""SINH MAT NA VUNG CAM cho Nav2 (keepout filter) tu cac be thap trong file tram.

Lidar khong thay be (be cao 16.5 cm, thap hon mat phang quet), nen map va costmap khong co be.
dock_cam.py luu ghi 4 goc moi be (vung_be, frame map) vao file tram. Script nay ve cac be do
(noi rong them --bien) len mot anh cung kich thuoc, cung goc voi map, roi luu thanh map rieng:

  ros2 run amm_base_description vung_cam.py --map ~/maps/amm_lab5.yaml --stations ~/maps/amm_lab5_stations.yaml
    → ~/maps/amm_lab5_keepout.pgm, ~/maps/amm_lab5_keepout.yaml, ~/maps/amm_lab5_keepout_xem.png (de xem)

navigation.launch.py tu nap <ten map>_keepout.yaml neu file nay ton tai (tham so keepout:=auto, mac dinh).
Mat na: den (100) = cam vao, trang (0) = tu do. Map AMCL KHONG doi.

21/12/2026: gop them VUNG MEM tu tach_ban_do.py (<map>_mem.pgm, cho ban ghe hay dung). Mat na doi tu
mode trinary sang mode scale de giu gia tri trung gian: be = 100 (cost 254, cam), vung mem = gia_tri trong
<map>_mem.yaml (mac dinh 50, cost 127: dat nhung di qua duoc). Khong co file tram van chay neu co vung mem.
map_server mode scale: p = (255 - pixel) / 255, gia tri = rint((p - free) / (occ - free) x 100).
KeepoutFilter (Jazzy): cost = round(gia tri x 254 / 100).

Tuy chon:
  --bien 0.08      noi rong moi canh be (m): sai so do be (khoang 1 cm) + lam tron o ban do (toi nua o, 2.5 cm)
                   + du phong. Xe dock bang camera, khong qua Nav2, nen vung nay khong can tro viec vao tram
  --out PATH       ten file ra (khong co duoi), mac dinh <map>_keepout
"""

import argparse
import math
import os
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
    origin = m['origin']
    if abs(float(origin[2])) > 1e-6:
        sys.exit('Map co goc xoay origin khac 0: chua ho tro')
    return m, img, img_path


def expand_rect(corners, margin):
    """4 goc (theo thu tu quanh hinh) → 4 goc da noi rong 'margin' moi canh."""
    p = np.array(corners, dtype=float)
    c = p.mean(axis=0)
    u = p[1] - p[0]                 # doc chieu sau be
    v = p[3] - p[0]                 # doc chieu rong be
    lu, lv = np.linalg.norm(u), np.linalg.norm(v)
    u, v = u / lu, v / lv
    hu, hv = lu / 2 + margin, lv / 2 + margin
    return [c - hu * u - hv * v, c + hu * u - hv * v, c + hu * u + hv * v, c - hu * u + hv * v], lu, lv


OCC_TH, FREE_TH = 0.65, 0.25


def pixel_cho(gia_tri):
    """Pixel pgm de map_server mode scale doc ra dung gia_tri (1-99)."""
    doc = lambda px: int(np.rint(((255 - px) / 255.0 - FREE_TH) / (OCC_TH - FREE_TH) * 100.0))
    px = int(round((1.0 - (FREE_TH + gia_tri / 100.0 * (OCC_TH - FREE_TH))) * 255))
    for d in (0, 1, -1, 2, -2):
        if doc(px + d) == gia_tri:
            return px + d
    return px


def gop_mem(goc, mask, xem, h, w, res, ox, oy):
    """Gop <goc>_mem.pgm (tach_ban_do.py) vao mask. Tra ve so o mem."""
    f_yaml = goc + '_mem.yaml'
    if not os.path.isfile(f_yaml):
        return 0
    with open(f_yaml, encoding='utf-8') as f:
        my = yaml.safe_load(f)
    mem = cv2.imread(os.path.join(os.path.dirname(f_yaml), my['image']), cv2.IMREAD_GRAYSCALE)
    if mem is None or mem.shape != (h, w) or abs(float(my['resolution']) - res) > 1e-9 \
            or abs(float(my['origin'][0]) - ox) > 1e-6 or abs(float(my['origin'][1]) - oy) > 1e-6:
        print(f'Bo qua {f_yaml}: khong cung kich thuoc / goc voi ban do (chay lai tach_ban_do.py)')
        return 0
    v = int(my.get('gia_tri', 50))
    if v <= 0:      # 23/12/2026: gia tri 0 = tat vung mem. Truoc day van to cam tren anh xem (cost 0, vo hai)
        print(f'Vung mem: tat (gia tri {v} trong {os.path.basename(f_yaml)})')
        return 0
    px = pixel_cho(v)
    o = mem < 128
    mask[o] = np.minimum(mask[o], px)
    xem[o] = (0, 165, 255)
    print(f'Vung mem: {int(np.count_nonzero(o))} o, gia tri {v} (pixel {px}, cost {round(v * 2.54)})')
    return int(np.count_nonzero(o))


def main():
    ap = argparse.ArgumentParser(description='Sinh mat na vung cam Nav2 tu vung_be trong file tram')
    ap.add_argument('--map', required=True)
    ap.add_argument('--stations', default='', help='file tram (vung_be). Bo trong: chi gop vung mem')
    ap.add_argument('--bien', type=float, default=0.08)
    ap.add_argument('--out', default='')
    a = ap.parse_args()

    m, img, img_path = load_map(a.map)
    res = float(m['resolution'])
    ox, oy = float(m['origin'][0]), float(m['origin'][1])
    h, w = img.shape
    tram = {}
    if a.stations:
        with open(os.path.expanduser(a.stations), encoding='utf-8') as f:
            tram = (yaml.safe_load(f) or {}).get('tram', {})
    goc = os.path.splitext(os.path.expanduser(a.map))[0]
    goc = goc[:-5] if goc.endswith('_tinh') else goc       # ban do tinh cung goc voi ban do goc

    mask = np.full((h, w), 255, np.uint8)
    xem = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    n_mem = gop_mem(goc, mask, xem, h, w, res, ox, oy)
    n = 0
    for name, s in tram.items():
        if not s.get('vung_be'):
            continue
        rect, lu, lv = expand_rect(s['vung_be'], a.bien)
        # Toa do tam o anh: cot i ung voi x = ox + (i + 0.5) res, hang j ung voi y = oy + (h - 1 - j + 0.5) res
        px = np.array([[(x - ox) / res - 0.5, (h - 1) - ((y - oy) / res - 0.5)] for x, y in rect], dtype=np.float64)
        pts = np.round(px).astype(np.int32).reshape(-1, 1, 2)
        cv2.fillPoly(mask, [pts], 0)
        cv2.fillPoly(xem, [pts], (0, 0, 255))
        cx, cy = np.mean([q[0] for q in rect]), np.mean([q[1] for q in rect])
        cv2.putText(xem, str(name), (int(px[:, 0].mean()) - 4, int(px[:, 1].mean()) + 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 255, 255), 1)
        cells = int(np.count_nonzero(cv2.fillPoly(np.zeros_like(mask), [pts], 1)))
        print(f'Be {name}: tam ({cx:.3f}, {cy:.3f}) m, {lu:.3f} x {lv:.3f} m, noi rong {a.bien * 100:.0f} cm '
              f'→ {cells} o ({res * 100:.0f} cm)')
        n += 1
    if n == 0 and n_mem == 0:
        sys.exit('Khong co be (vung_be trong file tram) va khong co vung mem (<map>_mem.pgm). Khong ghi gi.')

    base = os.path.expanduser(a.out) if a.out else goc + '_keepout'
    cv2.imwrite(base + '.pgm', mask)
    out_yaml = {'image': os.path.basename(base) + '.pgm', 'mode': 'scale', 'resolution': res,
                'origin': [ox, oy, 0.0], 'negate': 0, 'occupied_thresh': OCC_TH, 'free_thresh': FREE_TH}
    with open(base + '.yaml', 'w', encoding='utf-8') as f:
        f.write(f'# Mat na Nav2, sinh boi vung_cam.py. Den = be cam (100). Xam = vung mem. mode scale\n')
        yaml.safe_dump(out_yaml, f, sort_keys=False)
    big = cv2.resize(xem, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST)
    cv2.imwrite(base + '_xem.png', big)
    print(f'Da ghi {base}.pgm, {base}.yaml ({w} x {h} o, cung goc voi map)')
    print(f'Anh xem (be to do): {base}_xem.png')
    print('Chay lai navigation.launch.py de nap (tu nhan file <map>_keepout.yaml).')


if __name__ == '__main__':
    main()
