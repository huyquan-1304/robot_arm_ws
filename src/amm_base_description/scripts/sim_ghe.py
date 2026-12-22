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
  ros2 run amm_base_description sim_ghe.py vach -0.3 -1.8 90         # tam chan 1.3 m (world amm_tuong), x y yaw
  ros2 run amm_base_description sim_ghe.py tren_duong 1.2 --dich=-0.9,1.7   # ghe_1 TREN duong toi dich, cach xe 1.2 m
  World amm_tuong (22/12/2026): 'vang' cung don tam chan. Ghe sau dau vach: dat ghe_1 -0.9 -1.5 0.
  Bit kin loi di o day: vach -0.3 -1.8 90.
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
DAI_VACH = 1.3      # tam chan vach_chan (amm_tuong.sdf): 1.3 x 0.05 x 0.5 m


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


def sdf_vach(dai=DAI_VACH):
    return ('<?xml version="1.0"?><sdf version="1.9"><model name="vach_chan"><static>true</static><link name="link">'
            f'<collision name="c"><pose>0 0 0.25 0 0 0</pose><geometry><box><size>{dai} 0.05 0.5</size></box></geometry>'
            f'</collision><visual name="v"><pose>0 0 0.25 0 0 0</pose><geometry><box><size>{dai} 0.05 0.5</size></box>'
            '</geometry><material><ambient>0.2 0.4 0.8 1</ambient><diffuse>0.2 0.4 0.8 1</diffuse></material></visual>'
            '</link></model></sdf>')


def diem_tren_duong(d, dich):
    """(x, y, yaw do) tren duong Nav2 tu vi tri xe toi dich (x, y map), cach xe d m theo duong. Hoi thang planner
    (action compute_path_to_pose, cung planner BT dang dung) vi BT khong lap lai duong dinh ky nen /plan it phat.
    Map mo phong = toa do world."""
    import rclpy
    from nav2_msgs.action import ComputePathToPose
    from rclpy.action import ActionClient
    from rclpy.parameter import Parameter
    rclpy.init()
    n = rclpy.create_node('sim_ghe_tren_duong', parameter_overrides=[Parameter('use_sim_time', value=True)])
    cl = ActionClient(n, ComputePathToPose, 'compute_path_to_pose')
    if not cl.wait_for_server(timeout_sec=10.0):
        sys.exit('Khong thay action compute_path_to_pose (Nav2 chua chay?)')
    g = ComputePathToPose.Goal()
    g.goal.header.frame_id = 'map'
    g.goal.pose.position.x, g.goal.pose.position.y = dich
    g.goal.pose.orientation.w = 1.0
    g.planner_id = 'GridBased'
    g.use_start = False                      # tu vi tri xe hien tai
    f = cl.send_goal_async(g)
    rclpy.spin_until_future_complete(n, f, timeout_sec=10.0)
    if not f.done() or not f.result().accepted:
        sys.exit('Planner khong nhan yeu cau')
    r = f.result().get_result_async()
    rclpy.spin_until_future_complete(n, r, timeout_sec=15.0)
    path = r.result().result.path if r.done() else None
    n.destroy_node()
    rclpy.shutdown()
    if path is None or not path.poses:
        sys.exit('Planner khong tra duong')
    pts = [(q.pose.position.x, q.pose.position.y) for q in path.poses]
    s = 0.0
    for i in range(len(pts) - 1):
        s += math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        if s >= d:
            x, y = pts[i + 1]
            yaw = math.degrees(math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0]))
            print(f'Diem tren duong cach xe {s:.2f} m: ({x:+.2f}, {y:+.2f}), huong duong {yaw:+.0f} do')
            return x, y, yaw
    sys.exit(f'Duong con lai chi {s:.2f} m < {d} m: xe gan dich roi')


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
    ap.add_argument('lenh', choices=['goc', 'doi', 'vang', 'khe', 'dat', 'vach', 'tren_duong'])
    ap.add_argument('thamso', nargs='*', help='khe: <be rong m> | dat: <ten> <x> <y> [yaw do]')
    ap.add_argument('--x', type=float, default=0.6, help='khe: x cua hang ghe (m)')
    ap.add_argument('--y', type=float, default=0.0, help='khe: y tam khe (m)')
    ap.add_argument('--dich', type=lambda v: tuple(float(t) for t in v.split(',')), default=None,
                    help='tren_duong: dich Nav2 x,y (map), vd --dich=-0.9,1.7')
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
        vt = {'goc': GOC, 'doi': DOI, 'vang': VANG}.get(a.lenh, {})

    vach = None
    if a.lenh == 'tren_duong':
        if a.dich is None:
            sys.exit('tren_duong can --dich x,y (dich Nav2 dang chay toi), vd --dich=-0.9,1.7')
        d = float(a.thamso[0]) if a.thamso else 1.2
        vt = {'ghe_1': diem_tren_duong(d, a.dich)}
    if a.lenh == 'vach':
        if len(a.thamso) not in (2, 3):
            sys.exit('vach can: <x> <y> [yaw do]')
        vt = {}
        vach = (float(a.thamso[0]), float(a.thamso[1]), float(a.thamso[2]) if len(a.thamso) == 3 else 0.0)
    elif a.lenh == 'vang':
        vach = (10.0, 12.0, 0.0)
    fd, f_sdf = tempfile.mkstemp(prefix='amm_ghe_', suffix='.sdf')
    with os.fdopen(fd, 'w') as f:
        f.write(sdf_ghe())
    fd2, f_vach = tempfile.mkstemp(prefix='amm_vach_', suffix='.sdf')
    with os.fdopen(fd2, 'w') as f:
        f.write(sdf_vach())
    try:
        ok = all([dat(t, x, y, yaw, f_sdf) for t, (x, y, yaw) in vt.items()])
        if vach is not None:
            ok = dat('vach_chan', *vach, f_vach) and ok
        time.sleep(0.5)                      # cho Gazebo doc file truoc khi xoa
    finally:
        os.unlink(f_sdf)
        os.unlink(f_vach)
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
