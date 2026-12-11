#!/usr/bin/env python3
"""CHEP HIEU CHUAN TAY MAY sang xe (11/12/2026): m6_track.yaml (nhom) -> config/camera_arm_calib.yaml (xe).

dock_vision.py dung mo hinh A (Kabsch) de doi marker hop sang he tay may, dock_cam.py dung vung gap va
dich toi hop. Moi lan hieu chuan lai tay (calib-solve) hoac doi hop / vung gap thi chay lai lenh nay.

  ros2 run amm_base_description calib_sync.py                     # xem truoc, KHONG ghi
  ros2 run amm_base_description calib_sync.py --ghi               # ghi
  ros2 run amm_base_description calib_sync.py --m6 ~/amm_ws/prototype/tools/m6_track.yaml --ghi

Chep:  model.A.R, model.A.t -> model_a     box_depth_mm -> box_depth_m
       region.x_mm, y_mm    -> region_x, region_y (m)     tam vung -> pick_xy (dich dock_cam [C5])
Giu:   j1_x, j1_y (vi tri J1 tren xe).
Ghi vao file trong share (colcon --symlink-install: chinh la file trong src). Sau do khoi dong lai dock_vision.
"""

import argparse
import os
import sys

import yaml

HEADER = '''# Ngoai tham camera -> he tay may (dock_vision.py) va vung gap (dock_cam.py).
# GHI TU DONG boi calib_sync.py tu {src}
# ({when}). Hieu chuan lai tay may thi chay lai calib_sync.py --ghi, KHONG sua tay.
#
#   p_arm = R * p_cam + t   (mo hinh A, Kabsch 3D cua m6_track calib-solve)
#   p_cam: camera_optical_frame (z ra truoc, x sang phai, y xuong), m
#   p_arm: he tay may (goc duoi truc J1, x ra truoc, y sang trai, z len), m
# m6_track dang dung mo hinh: {use}. dock_vision chi doc mo hinh A.
'''


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--m6', default='~/amm_ws/prototype/tools/m6_track.yaml')
    ap.add_argument('--out', default='', help='mac dinh: config/camera_arm_calib.yaml cua amm_base_description')
    ap.add_argument('--ghi', action='store_true', help='ghi file (khong co thi chi in ra)')
    a, _ = ap.parse_known_args()

    src = os.path.expanduser(a.m6)
    with open(src, encoding='utf-8') as f:
        m6 = yaml.safe_load(f)
    model = (m6.get('model') or {})
    A = model.get('A')
    if not A or 'R' not in A or 't' not in A:
        sys.exit(f'{src} chua co mo hinh A (chay m6_track.py calib-solve truoc)')
    if model.get('use', 'A') != 'A':
        print(f'CANH BAO: m6_track dang dung mo hinh {model.get("use")}, xe chi dung duoc A. '
              'Tay va xe co the tinh tam hop lech nhau vai mm.')

    out = a.out
    if not out:
        from ament_index_python.packages import get_package_share_directory
        out = os.path.join(get_package_share_directory('amm_base_description'), 'config', 'camera_arm_calib.yaml')
    out = os.path.realpath(out)
    old = {}
    if os.path.exists(out):
        with open(out, encoding='utf-8') as f:
            old = yaml.safe_load(f) or {}

    reg = m6.get('region') or {}
    rx = [v / 1000.0 for v in reg.get('x_mm', [340.0, 360.0])]
    ry = [v / 1000.0 for v in reg.get('y_mm', [-60.0, 75.0])]
    new = {
        'model_a': {'R': [[round(float(v), 6) for v in row] for row in A['R']],
                    't': [round(float(v), 6) for v in A['t']]},
        'j1_x': float(old.get('j1_x', 0.055)),
        'j1_y': float(old.get('j1_y', 0.0)),
        'box_depth_m': round(float(m6.get('box_depth_mm', 60.0)) / 1000.0, 4),
        'region_x': [round(v, 4) for v in rx],
        'region_y': [round(v, 4) for v in ry],
        'pick_xy': [round(0.5 * (rx[0] + rx[1]), 4), round(0.5 * (ry[0] + ry[1]), 4)],
    }

    print(f'Nguon: {src}\nDich : {out}')
    for k in ('model_a', 'box_depth_m', 'region_x', 'region_y', 'pick_xy', 'j1_x'):
        o, n = old.get(k, '(chua co)'), new[k]
        print(f'  {k:12s} {"giu nguyen" if o == n else "DOI"}\n      cu : {o}\n      moi: {n}')
    if not a.ghi:
        print('\nChua ghi. Them --ghi de ghi file.')
        return
    import time
    with open(out, 'w', encoding='utf-8') as f:
        f.write(HEADER.format(src=src, when=time.strftime('%d/%m/%Y %H:%M'), use=model.get('use', 'A')))
        yaml.safe_dump(new, f, sort_keys=False, default_flow_style=None, allow_unicode=True)
    print(f'\nDa ghi {out}. Khoi dong lai dock_vision (camera.launch.py / navigation.launch.py) de nap.')


if __name__ == '__main__':
    main()
