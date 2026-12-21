#!/usr/bin/env python3
"""DOI CHO GHE trong mo phong (world amm_ghe.sdf) - 21/12/2026.

Xoa model ghe roi tao lai o vi tri moi qua dich vu Gazebo (gz service .../remove, .../create). Khong can
khoi dong lai Gazebo hay Nav2: lidar thay ghe o cho moi ngay.

  ros2 run amm_base_description sim_ghe.py goc          # ve cho luc quet SLAM: (0.6, +0.55) va (0.6, -0.55)
  ros2 run amm_base_description sim_ghe.py doi          # doi sat tuong duoi: thu "bong ma" ghe
  ros2 run amm_base_description sim_ghe.py vang         # dua ra ngoai phong
  ros2 run amm_base_description sim_ghe.py khe 0.6      # 2 ghe o x 0.6, khe giua 2 hang chan 0.6 m (mep chan)
  ros2 run amm_base_description sim_ghe.py khe 0.6 --x 0.8 --y 0.2   # khe tai (0.8, 0.2)
  ros2 run amm_base_description sim_ghe.py dat ghe_1 0.6 0.55 0      # 1 ghe, x y yaw (do)
"""

import argparse
import math
import os
import subprocess
import sys
import tempfile
import time

WORLD = 'amm_world'
NUA = 0.18          # tam ghe → tam chan (m)
R_CHAN = 0.02

GOC = {'ghe_1': (0.6, 0.55, 0.0), 'ghe_2': (0.6, -0.55, 0.0)}
DOI = {'ghe_1': (-0.2, -1.65, 0.0), 'ghe_2': (-0.75, -1.65, 0.0)}
VANG = {'ghe_1': (10.0, 10.0, 0.0), 'ghe_2': (10.0, 11.0, 0.0)}


def sdf_ghe():
    leg = ('<collision name="c{k}"><pose>{x} {y} 0.225 0 0 0</pose><geometry><cylinder><radius>{r}</radius>'
           '<length>0.45</length></cylinder></geometry></collision>'
           '<visual name="v{k}"><pose>{x} {y} 0.225 0 0 0</pose><geometry><cylinder><radius>{r}</radius>'
           '<length>0.45</length></cylinder></geometry><material><ambient>0.55 0.35 0.2 1</ambient>'
           '<diffuse>0.55 0.35 0.2 1</diffuse></material></visual>')
    legs = ''.join(leg.format(k=k, x=x, y=y, r=R_CHAN)
                   for k, (x, y) in enumerate([(NUA, NUA), (NUA, -NUA), (-NUA, -NUA), (-NUA, NUA)]))
    return ('<?xml version="1.0"?><sdf version="1.9"><model name="ghe"><static>true</static><link name="link">'
            + legs +
            '<collision name="mat_c"><pose>0 0 0.47 0 0 0</pose><geometry><box><size>0.4 0.4 0.04</size></box>'
            '</geometry></collision><visual name="mat_v"><pose>0 0 0.47 0 0 0</pose><geometry><box>'
            '<size>0.4 0.4 0.04</size></box></geometry><material><ambient>0.55 0.35 0.2 1</ambient>'
            '<diffuse>0.55 0.35 0.2 1</diffuse></material></visual></link></model></sdf>')


def gz(service, reqtype, req):
    cmd = ['gz', 'service', '-s', f'/world/{WORLD}/{service}', '--reqtype', reqtype,
           '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req]
    r = subprocess.run(cmd, capture_output=True, text=True)
    return r.returncode == 0 and 'true' in r.stdout, (r.stdout + r.stderr).strip()


def dat(ten, x, y, yaw_deg, f_sdf):
    gz('remove', 'gz.msgs.Entity', f'name: "{ten}" type: MODEL')
    time.sleep(0.4)
    q = math.radians(yaw_deg) / 2.0
    ok, out = gz('create', 'gz.msgs.EntityFactory',
                 f'sdf_filename: "{f_sdf}" name: "{ten}" allow_renaming: false '
                 f'pose: {{position: {{x: {x}, y: {y}, z: 0.0}}, orientation: {{z: {math.sin(q)}, w: {math.cos(q)}}}}}')
    print(f'  {ten}: ({x:+.2f}, {y:+.2f}) yaw {yaw_deg:.0f}° {"OK" if ok else "LOI " + out}')
    return ok


def main():
    ap = argparse.ArgumentParser(description='Doi cho ghe trong mo phong amm_ghe')
    ap.add_argument('lenh', choices=['goc', 'doi', 'vang', 'khe', 'dat'])
    ap.add_argument('thamso', nargs='*', help='khe: <be rong m> | dat: <ten> <x> <y> [yaw do]')
    ap.add_argument('--x', type=float, default=0.6, help='khe: x cua hang ghe (m)')
    ap.add_argument('--y', type=float, default=0.0, help='khe: y tam khe (m)')
    a = ap.parse_args()

    if a.lenh == 'khe':
        if len(a.thamso) != 1:
            sys.exit('khe can 1 so: be rong khe giua mep 2 hang chan (m), vd khe 0.6')
        g = float(a.thamso[0])
        dy = g / 2.0 + R_CHAN + NUA          # mep chan trong cach tam khe g/2
        vt = {'ghe_1': (a.x, a.y + dy, 0.0), 'ghe_2': (a.x, a.y - dy, 0.0)}
        print(f'Khe {g:.2f} m (mep chan) tai ({a.x:.2f}, {a.y:.2f})')
    elif a.lenh == 'dat':
        if len(a.thamso) not in (3, 4):
            sys.exit('dat can: <ten> <x> <y> [yaw do]')
        vt = {a.thamso[0]: (float(a.thamso[1]), float(a.thamso[2]),
                            float(a.thamso[3]) if len(a.thamso) == 4 else 0.0)}
    else:
        vt = {'goc': GOC, 'doi': DOI, 'vang': VANG}[a.lenh]

    fd, f_sdf = tempfile.mkstemp(prefix='amm_ghe_', suffix='.sdf')
    with os.fdopen(fd, 'w') as f:
        f.write(sdf_ghe())
    try:
        ok = all([dat(t, x, y, yaw, f_sdf) for t, (x, y, yaw) in vt.items()])
        time.sleep(0.5)                      # cho Gazebo doc file truoc khi xoa
    finally:
        os.unlink(f_sdf)
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
