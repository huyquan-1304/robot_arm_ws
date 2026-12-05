#!/usr/bin/env python3
"""SINH MAT NA VUNG CAM cho Nav2 (keepout filter) tu cac be thap trong file tram.

Lidar khong thay be (be cao 16.5 cm, thap hon mat phang quet), nen map va costmap khong co be.
dock_cam.py luu ghi 4 goc moi be (vung_be, frame map) vao file tram. Script nay ve cac be do
(noi rong them --bien) len mot anh cung kich thuoc, cung goc voi map, roi luu thanh map rieng:

  ros2 run amm_base_description vung_cam.py --map ~/maps/amm_lab5.yaml --stations ~/maps/amm_lab5_stations.yaml
    → ~/maps/amm_lab5_keepout.pgm, ~/maps/amm_lab5_keepout.yaml, ~/maps/amm_lab5_keepout_xem.png (de xem)

navigation.launch.py tu nap <ten map>_keepout.yaml neu file nay ton tai (tham so keepout:=auto, mac dinh).
Mat na: den (100) = cam vao, trang (0) = tu do. Map AMCL KHONG doi.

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


def main():
    ap = argparse.ArgumentParser(description='Sinh mat na vung cam Nav2 tu vung_be trong file tram')
    ap.add_argument('--map', required=True)
    ap.add_argument('--stations', required=True)
    ap.add_argument('--bien', type=float, default=0.08)
    ap.add_argument('--out', default='')
    a = ap.parse_args()

    m, img, img_path = load_map(a.map)
    res = float(m['resolution'])
    ox, oy = float(m['origin'][0]), float(m['origin'][1])
    h, w = img.shape
    with open(os.path.expanduser(a.stations), encoding='utf-8') as f:
        tram = (yaml.safe_load(f) or {}).get('tram', {})

    mask = np.full((h, w), 255, np.uint8)
    xem = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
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
    if n == 0:
        sys.exit('File tram khong co muc nao co vung_be. Day tram bang dock_cam.py luu truoc.')

    base = os.path.expanduser(a.out) if a.out else os.path.splitext(os.path.expanduser(a.map))[0] + '_keepout'
    cv2.imwrite(base + '.pgm', mask)
    out_yaml = {'image': os.path.basename(base) + '.pgm', 'mode': 'trinary', 'resolution': res,
                'origin': [ox, oy, 0.0], 'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25}
    with open(base + '.yaml', 'w', encoding='utf-8') as f:
        f.write(f'# Mat na vung cam Nav2, sinh boi vung_cam.py tu {os.path.basename(a.stations)}. Den = cam.\n')
        yaml.safe_dump(out_yaml, f, sort_keys=False)
    big = cv2.resize(xem, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST)
    cv2.imwrite(base + '_xem.png', big)
    print(f'Da ghi {base}.pgm, {base}.yaml ({w} x {h} o, cung goc voi map)')
    print(f'Anh xem (be to do): {base}_xem.png')
    print('Chay lai navigation.launch.py de nap (tu nhan file <map>_keepout.yaml).')


if __name__ == '__main__':
    main()
