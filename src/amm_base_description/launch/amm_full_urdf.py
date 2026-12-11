"""GHEP URDF XE + TAY MAY thanh MOT robot_description (11/12/2026). Dung boi real_base.launch.py with_arm:=true.

Ly do: xe va tay deu chay ros2_control (JointStateTopicSystem, topic rieng: xe /base/wheel_*,
tay /robot_joint_*). Hai launch rieng thi co 2 robot_state_publisher cung phat /robot_description
va 2 controller_manager cung ten. Ghep thanh 1 URDF -> 1 robot_state_publisher, 1 controller_manager,
cay TF lien: map -> odom -> base_footprint -> ... -> arm_mount -> tay may -> GRIPPER_TCP.

Cach ghep (khong sua file xacro nao):
  1. Xu ly xacro xe (drive_mode real) va xacro tay (use_real_hw true) nhu 2 launch cu.
  2. Link tay trung ten link xe (base_link) -> doi ten: base_link -> arm_base_link (ten m6_track dung lam goc IK).
     Goc 'world' cua tay -> arm_world. Material trung ten -> them tien to arm_.
  3. Goc tay gan vao arm_mount cua xe sao cho link CHA CUA JOINT_1 (de tay, O0) trung arm_mount
     (amm_base.urdf.xacro: "arm_mount trung voi base_link cua canh tay (O0) khi ghep tay").
     Ban robot_arm_4_dof nao (ban goc world -> base_link z 0.2, hay ban nhom goc arm_base_link) cung ghep dung.
"""

import math
import xml.etree.ElementTree as ET

import numpy as np


def _rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _origin_T(joint):
    T = np.eye(4)
    o = joint.find('origin')
    if o is not None:
        xyz = [float(v) for v in o.get('xyz', '0 0 0').split()]
        rpy = [float(v) for v in o.get('rpy', '0 0 0').split()]
        T[:3, :3] = _rpy_matrix(*rpy)
        T[:3, 3] = xyz
    return T


def _matrix_rpy(R):
    p = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(math.cos(p)) > 1e-9:
        r = math.atan2(R[2, 1], R[2, 2])
        y = math.atan2(R[1, 0], R[0, 0])
    else:                                   # suy bien, khong gap voi tay nay
        r, y = 0.0, math.atan2(-R[0, 1], R[1, 1])
    return r, p, y


def _unique(name, taken, prefixes=('arm_', 'arm_mesh_', 'arm2_')):
    for pre in prefixes:
        if pre + name not in taken:
            return pre + name
    raise RuntimeError(f'Khong tim duoc ten moi cho {name}')


def merge(car_xml: str, arm_xml: str, mount_link: str = 'arm_mount', base_joint: str = 'JOINT_1'):
    """Tra ve (urdf_ghep, thong_tin)."""
    car = ET.fromstring(car_xml)
    arm = ET.fromstring(arm_xml)

    car_links = {e.get('name') for e in car.findall('link')}
    car_joints = {e.get('name') for e in car.findall('joint')}
    car_mats = {e.get('name') for e in car.findall('material')}
    if mount_link not in car_links:
        raise RuntimeError(f'URDF xe khong co link {mount_link}')

    arm_links = [e.get('name') for e in arm.findall('link')]
    joints = arm.findall('joint')

    # ---- doi ten link trung / goc world ----
    taken = car_links | set(arm_links)
    ren = {}
    for n in arm_links:
        if n == 'world':
            ren[n] = _unique('world', taken)
        elif n in car_links:
            ren[n] = _unique(n, taken)
        else:
            continue
        taken.add(ren[n])
    for e in arm.findall('link'):
        e.set('name', ren.get(e.get('name'), e.get('name')))
    for j in joints:
        for tag in ('parent', 'child'):
            el = j.find(tag)
            el.set('link', ren.get(el.get('link'), el.get('link')))
        if j.get('name') in car_joints:
            raise RuntimeError(f'Ten khop tay trung khop xe: {j.get("name")}')

    # ---- material trung ten ----
    mren = {}
    for m in arm.findall('material'):
        n = m.get('name')
        if n in car_mats:
            mren[n] = 'arm_' + n
            m.set('name', mren[n])
    if mren:
        for vis in arm.iter('visual'):
            m = vis.find('material')
            if m is not None and m.get('name') in mren:
                m.set('name', mren[m.get('name')])

    # ---- goc tay va bien doi goc -> de tay (cha cua JOINT_1) ----
    child_of = {j.find('child').get('link'): j for j in joints}
    roots = [n for n in (e.get('name') for e in arm.findall('link')) if n not in child_of]
    if len(roots) != 1:
        raise RuntimeError(f'Tay may phai co dung 1 link goc, thay {roots}')
    root = roots[0]
    j1 = next((j for j in joints if j.get('name') == base_joint), None)
    if j1 is None:
        raise RuntimeError(f'Khong thay {base_joint} trong URDF tay')
    base = j1.find('parent').get('link')
    T = np.eye(4)                            # root -> base, chi qua khop co dinh
    n = base
    while n != root:
        j = child_of[n]
        if j.get('type') != 'fixed':
            raise RuntimeError(f'Tu {root} toi {base} co khop khong co dinh: {j.get("name")}')
        T = _origin_T(j) @ T
        n = j.find('parent').get('link')
    Ti = np.linalg.inv(T)                   # dat base trung mount_link: mount -> root = inv(root -> base)
    r, p, y = _matrix_rpy(Ti[:3, :3])

    mount = ET.SubElement(car, 'joint', {'name': 'arm_mount_to_arm', 'type': 'fixed'})
    ET.SubElement(mount, 'parent', {'link': mount_link})
    ET.SubElement(mount, 'child', {'link': root})
    ET.SubElement(mount, 'origin', {'xyz': ' '.join(f'{v:.6g}' for v in Ti[:3, 3]),
                                    'rpy': f'{r:.6g} {p:.6g} {y:.6g}'})

    for e in list(arm):
        car.append(e)
    car.set('name', 'amm_full')
    info = {'goc_tay': root, 'de_tay': base, 'mount_xyz': [round(float(v), 4) for v in Ti[:3, 3]],
            'doi_ten': ren, 'material': mren}
    return ET.tostring(car, encoding='unicode'), info
