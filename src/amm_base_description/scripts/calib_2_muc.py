#!/usr/bin/env python3
"""CALIB CAMERA -> TAY O 2 DO CAO, DUA HOP VAO KEP MOT LAN (25/12/2026).

Giong calib-auto cua nhom (m6_track.py, KHONG sua file nao cua nhom: nap lam thu vien), khac o:
  1. Moi diem luoi duoc do o 2 do cao: mat be (be thap, vd 160 mm) va tren TAM KE (be + do day tam).
  2. Xen ke thap, ke, thap, ke ... (cung mot diem luoi lien tiep): neu hop truot dan trong kep (servo nong)
     thi do truot chia deu cho 2 do cao, khong bi hieu nham la loi do cao.
  3. Dua hop vao kep MOT lan cho ca 2 do cao: hop nam cung mot cho trong kep, nen chenh lech giua 2 do cao la
     chenh lech THAT (camera + tay), khong lan voi chenh lech do dua hop (truoc: +-5 mm moi lan dua).
  4. Truoc moi lan ha: tay dung o tren (PRE), cho ban DAT / RUT tam ke roi Enter.
  5. Sau moi lan doc camera: Enter ghi | r lam lai diem nay (kep da lech hop, hop nghieng) | b bo qua.
Diem ghi vao file RIENG (cung dinh dang m6_track_points.csv), khong dung vao file diem cua nhom.

CHUAN BI: xe dock truoc be A (dock_cam.py gap A), lay hop khoi be, T1 chay (tay + camera che do arm:
  ros2 service call /cam_manager/arm std_srvs/srv/Trigger). Tam ke: PHANG, CUNG, mat tren lon hon day hop
  (40 x 45 mm) moi ben >= 10 mm, vd 70 x 70 mm, day khoang 30 mm, DO BANG THUOC CAP.

CHAY:
  python3 calib_2_muc.py chay --ke_mm 30.2
  python3 calib_2_muc.py giai                     (giai + neo vao be A, ghi camera_arm_calib_moi.yaml)
Thu muc mac dinh ~/calib_2_muc (--thu_muc). Dung khan: ros2 service call /stm32_bridge/estop std_srvs/srv/Trigger
"""

import argparse
import importlib.util
import math
import os
import sys
import time

import numpy as np

M6_DIR = '~/amm_ws/prototype/tools'
LUOI = [(0.310, -0.045), (0.310, 0.0), (0.310, 0.045),
        (0.333, -0.045), (0.333, 0.0), (0.333, 0.045),
        (0.355, -0.045), (0.355, 0.0), (0.355, 0.045)]


def nap_m6(m6_dir):
    duong_dan = os.path.join(os.path.expanduser(m6_dir), 'm6_track.py')
    if not os.path.exists(duong_dan):
        sys.exit(f'Khong thay {duong_dan}. Dung --m6_dir.')
    spec = importlib.util.spec_from_file_location('m6_track', duong_dan)
    mod = importlib.util.module_from_spec(spec)
    sys.modules['m6_track'] = mod
    spec.loader.exec_module(mod)
    # Kiem tra dung ban da doc (25/12/2026), tranh goi sai khi nhom doi ham
    import inspect
    can = {'plan_at': ['mq', 'chain', 'cfg', 'grip', 'xy', 'h', 'yaw_off', 'keys'],
           'collect_still': ['io', 'ids', 'last', 'min_n', 'timeout', 'label'],
           'record_point': ['path', 'level', 'h', 'x', 'y', 'mid', 's'],
           'solve_models': ['rows', 'depth_m']}
    for ten, tham in can.items():
        fn = getattr(mod, ten, None)
        if fn is None or list(inspect.signature(fn).parameters) != tham:
            sys.exit(f'm6_track.{ten} khac ban da kiem tra (25/12/2026). Khong chay, bao lai de sua calib_2_muc.')
    return mod, duong_dan


def doc_luoi(items):
    if not items:
        return list(LUOI)
    return [tuple(float(v) for v in it.split(',')) for it in items]


# ------------------------------------------------------------------------------------------------ chay
def lenh_chay(a):
    m6, duong_dan = nap_m6(a.m6_dir)
    base, lv = m6.base, m6.lv
    cfg = lv.load_cfg(a.cfg or lv.DEFAULT_CFG)
    tcfg = m6.load_tcfg(m6.DEFAULT_TCFG)
    h_thap = a.be_m if a.be_m > 0 else float(cfg['levels']['thap']['stand_h_m'])
    h_ke = h_thap + a.ke_mm / 1000.0
    if not 5.0 <= a.ke_mm <= 45.0:
        sys.exit('--ke_mm phai trong 5 .. 45 mm (tam ke cao qua camera khong thay marker)')
    thu_muc = os.path.expanduser(a.thu_muc)
    os.makedirs(thu_muc, exist_ok=True)
    file_diem = os.path.join(thu_muc, 'diem.csv')
    if os.path.exists(file_diem) and not a.noi_tiep:
        sys.exit(f'{file_diem} da co. Doi ten / xoa, hoac --noi_tiep de ghi them')
    luoi = doc_luoi(a.luoi)
    print(f'm6_track: {duong_dan}')
    print(f'Be thap {h_thap * 1000:.1f} mm, tam ke {a.ke_mm:.1f} mm -> mat ke {h_ke * 1000:.1f} mm. '
          f'{len(luoi)} diem luoi x 2 do cao. File: {file_diem}')
    if a.ke_dat_them_mm:
        print(f'Tren tam ke: tay dat / gap cao hon {a.ke_dat_them_mm:+.1f} mm (diem van ghi mat ke {h_ke * 1000:.1f} mm)')

    table = base.load_object_table()
    mq = lv.load_mq()
    io = m6.TrackIo(need_arm=True, need_cam=True)
    da_ghi = []
    try:
        io.wait_joints()
        io.ensure_ready(mq.POSES['HOME'])
        chain = mq.UrdfChain(io.wait_urdf())
        grip = lv.grip_model(cfg)
        q_hold = grip[1]
        # Thu tu: moi diem luoi do thap roi ke (lien tiep, cung cho) -> xen ke theo thoi gian
        ds = []
        for xy in luoi:
            for ten, h in (('thap', h_thap), ('ke', h_ke)):
                # 25/12: --ke_dat_them_mm: tren tam ke tay DAT va GAP cao hon mot doan (tay o tu the cao ha thap
                # hon lenh, de hop xuong tam). Diem ghi van lay h that cua mat ke (h), khong cong phan nay
                h_lenh = h + (a.ke_dat_them_mm / 1000.0 if ten == 'ke' else 0.0)
                try:
                    ds.append((xy, ten, h, m6.plan_at(mq, chain, cfg, grip, xy, h_lenh, 0.0, ('PRE', 'GRASP', 'PLACE'))))
                except ValueError as e:
                    print(f'BO QUA ({xy[0]:.3f}, {xy[1]:.3f}) {ten}: {e}')
        if sum(1 for d in ds if d[1] == 'thap') < 4 or sum(1 for d in ds if d[1] == 'ke') < 4:
            sys.exit('Moi do cao can it nhat 4 diem tay toi duoc')
        if ds[0][1] != 'thap':
            sys.exit('Diem dau phai la be thap (dua hop vao kep tren mat be)')
        print(f'{len(ds)} lan dat: ' + ', '.join(f'({d[0][0]:.3f},{d[0][1]:+.3f}) {d[1]}' for d in ds))
        base.confirm('Be TRONG (khong tam ke), cam san 1 hop va tam ke. Mot nguoi dung canh cong tac 24 V.', a.yes)

        HOME = mq.POSES['HOME']
        p0 = ds[0][3]
        io.move_gripper(mq.GRIPPER_OPEN, 'MO')
        io.move_arm(HOME, label='HOME')
        io.move_arm(p0['PRE'][:4], label='tren diem dau (J1..J4)')
        io.move_wrist(p0['GRASP'][4])
        io.move_arm(p0['GRASP'][:4], base.SPEED_SLOW, 'diem gap dau')
        input('>>> Dat hop vao GIUA 2 ngon dang mo: day hop cham mat be, marker quay ve camera, canh hop song song\n'
              '    mep be, vach giua hop o giua be rong ngon. DAY LA LAN DUA HOP DUY NHAT cho ca 2 do cao.\n'
              '    Bo tay ra roi Enter de kep ...')
        io.move_gripper(q_hold, f'KEP ({cfg["grip_hold_us"]} us)')
        io.spin(1.0)
        ke_dang_dat = False

        def kep_lai_va_dat_lai(p):
            """Hop dang nam o diem nay, tay o HOME: kep lai, nhac len, ha dat lai dung diem do."""
            io.move_arm(p['PRE'][:4], label='tren hop (J1..J4)')
            io.move_wrist(p['GRASP'][4])
            io.move_arm(p['GRASP'][:4], base.SPEED_SLOW, 'gap lai')
            io.move_gripper(q_hold, f'KEP ({cfg["grip_hold_us"]} us)')
            io.spin(1.0)
            io.move_arm(p['PRE'][:4], base.SPEED_SLOW, 'nhac hop')
            io.move_wrist(p['PLACE'][4])
            io.move_arm(p['PLACE'][:4], base.SPEED_SLOW, 'dat lai')

        for i, (xy, ten, h, p) in enumerate(ds):
            print(f'\n--- Lan {i + 1}/{len(ds)}: ({xy[0]:.3f}, {xy[1]:+.3f}) m, {"TAM KE" if ten == "ke" else "MAT BE"} '
                  f'({h * 1000:.1f} mm) ---')
            if i > 0:
                # Hop dang duoc kep o diem truoc: nhac, sang tren diem moi, (dat / rut tam ke), ha dat
                truoc = ds[i - 1][3]
                io.move_arm(truoc['PRE'][:4], base.SPEED_SLOW, 'nhac hop')
                io.move_wrist(0.0)
                io.move_arm(p['PRE'][:4], label='tren diem moi (J1..J4)')
                can_ke = ten == 'ke'
                if can_ke != ke_dang_dat:
                    viec = ('DAT tam ke ngay duoi hop dang treo (hop phai nam tron tren tam)' if can_ke
                            else 'RUT tam ke ra khoi be (hop se dat thang len mat be)')
                    input(f'>>> {viec}. Tay KHONG cham hop, KHONG cham xe. Enter khi xong ...')
                    ke_dang_dat = can_ke
                io.move_wrist(p['PLACE'][4])
                io.move_arm(p['PLACE'][:4], base.SPEED_SLOW, 'dat hop')
            # Hop dang o diem nay, con kep: tha, tranh ra, doc camera. Lam lai thi kep va dat lai roi doc lai
            while True:
                io.move_gripper(mq.GRIPPER_OPEN, 'MO (tha hop)')
                io.spin(0.5)
                io.move_arm(p['PRE'][:4], base.SPEED_SLOW, 'nhac len')
                io.move_wrist(0.0)
                io.move_arm(HOME, label='HOME (de camera nhin ro)')
                mid, s = m6.collect_still(io, table.keys(), {}, label='')
                if mid is None:
                    print(f'  KHONG doc duoc camera ({ {k: len(v) for k, v in s.items()} })')
                    tl = input('>>> r kep va dat lai roi doc lai | b bo qua diem nay: ').strip().lower()
                else:
                    P = np.array([v[0] for v in s]) * 1000
                    pc, std = np.median(P, axis=0), float(np.max(np.std(P, axis=0)))
                    print(f'  Camera: x {pc[0]:.1f} y {pc[1]:.1f} z {pc[2]:.1f} mm, ID {mid}, rung {std:.2f} mm'
                          + ('  CANH BAO: rung > 2 mm' if std > 2.0 else ''))
                    tl = input(f'>>> Hop nam phang, sat mat {"ke" if ten == "ke" else "be"}? Enter ghi | '
                               'r kep va dat lai | b bo qua: ').strip().lower()
                if tl == 'b':
                    print('  Bo qua diem nay')
                    break
                if tl == '' and mid is not None:
                    pc, std = m6.record_point(file_diem, ten, h, xy[0], xy[1], mid, s)
                    da_ghi.append((xy, ten, pc, std))
                    print(f'  Da ghi ({len(da_ghi)} diem)')
                    break
                print('  Kep va dat lai diem nay ...')
                kep_lai_va_dat_lai(p)
            if i < len(ds) - 1:
                io.move_arm(p['PRE'][:4], label='tren hop (J1..J4)')
                io.move_wrist(p['GRASP'][4])
                io.move_arm(p['GRASP'][:4], base.SPEED_SLOW, 'gap lai')
                io.move_gripper(q_hold, f'KEP ({cfg["grip_hold_us"]} us)')
                io.spin(1.0)
        print('\nXong. Tay o HOME, hop nam o diem cuoi.' + (' Nho RUT tam ke.' if ke_dang_dat else ''))
    except RuntimeError as e:
        print(f'LOI: {e}\nDung khan neu can: ros2 service call /stm32_bridge/estop std_srvs/srv/Trigger')
    except KeyboardInterrupt:
        print('\nHuy. Neu tay con chay: ros2 service call /stm32_bridge/estop std_srvs/srv/Trigger')
    finally:
        io.close()
        if da_ghi:
            print(f'\nDa ghi {len(da_ghi)} diem vao {file_diem}:')
            for xy, ten, pc, std in da_ghi:
                print(f'  ({xy[0]:.3f}, {xy[1]:+.3f}) {ten:4s} <- ({pc[0]:6.1f}, {pc[1]:6.1f}, {pc[2]:6.1f}) mm, '
                      f'rung {std:.2f}')
            print('Tiep: python3 calib_2_muc.py giai')


# ------------------------------------------------------------------------------------------------ giai
def lenh_giai(a):
    m6, _ = nap_m6(a.m6_dir)
    tcfg = m6.load_tcfg(m6.DEFAULT_TCFG)
    depth = float(tcfg['box_depth_mm']) / 1000.0
    thu_muc = os.path.expanduser(a.thu_muc)
    file_diem = os.path.join(thu_muc, 'diem.csv')
    rows = m6.read_points(file_diem)
    bo = set(a.bo or [])
    rows = [r for k, r in enumerate(rows) if k not in bo]
    if len(rows) < 8:
        sys.exit(f'Chi co {len(rows)} diem trong {file_diem}')
    P = np.array([[float(r['cam_x_mm']), float(r['cam_y_mm']), float(r['cam_z_mm'])] for r in rows]) / 1000
    # Diem marker trong he tay theo dung cach calib-solve cua nhom: tam hop lui nua chieu sau, z = mat dat hop
    Q = np.array([[float(r['x_m']) - depth / 2, float(r['y_m']), float(r['stand_h_m'])] for r in rows])
    cap = np.array([r['level'] for r in rows])
    z_ref = float(a.neo_diem.split(',')[2])
    co_bu = not a.khong_bu_cao and len(set(np.round(Q[:, 2], 3))) >= 2
    print(f'{len(rows)} diem, chieu sau hop {depth * 1000:.0f} mm' + (f', bo {sorted(bo)}' if bo else ''))

    def bao_cao(ten_mh, bu):
        def fit(idx):
            return khop(P[idx], Q[idx], m6.kabsch, bu, z_ref)

        def du(Rtk, i):
            return du_doan(Rtk, P[i], z_ref) - Q[i]
        Rtk = fit(list(range(len(rows))))
        sai = np.array([du(Rtk, i) for i in range(len(rows))]) * 1000
        loo = np.array([du(fit([j for j in range(len(rows)) if j != i]), i) for i in range(len(rows))]) * 1000
        print(f'\n================ {ten_mh} ================')
        print('  #  do cao     tay (x, y)        sai giai chung x y z (mm)    kiem cheo x  y  z')
        for k, (r, e, l) in enumerate(zip(rows, sai, loo)):
            print(f' {k:2d}  {r["level"]:4s} {float(r["stand_h_m"]) * 1000:5.1f}  ({float(r["x_m"]):.3f}, '
                  f'{float(r["y_m"]):+.3f})   {e[0]:+6.2f} {e[1]:+6.2f} {e[2]:+6.2f}     {l[0]:+5.1f} {l[1]:+5.1f} {l[2]:+5.1f}')
        for ten in sorted(set(cap)):
            m = cap == ten
            tb = sai[m].mean(0)
            print(f'  Trung binh {ten:4s}: x {tb[0]:+.2f}  y {tb[1]:+.2f}  z {tb[2]:+.2f} mm  ({int(m.sum())} diem)')
        rx = np.sqrt((loo ** 2).mean(0))
        print(f'  Kiem cheo (bo 1 diem) RMS: x {rx[0]:.2f}  y {rx[1]:.2f}  z {rx[2]:.2f} mm, '
              f'xy lon nhat {np.max(np.linalg.norm(loo[:, :2], axis=1)):.2f} mm')
        if bu:
            print(f'  Bu theo do cao: x {Rtk[2][0] * 30:+.2f} mm, y {Rtk[2][1] * 30:+.2f} mm moi 30 mm')
        return Rtk, rx

    Rtk0, rx0 = bao_cao('MO HINH CUNG (nhu calib-solve cua nhom)', False)
    Rtk, rx = Rtk0, rx0
    if co_bu:
        Rtk1, rx1 = bao_cao('MO HINH CUNG + BU THEO DO CAO (x, y doi theo z)', True)
        # Chi dung bu khi kiem cheo x tot ro (it nhat 0.3 mm): bot an khi khong can
        if rx1[0] < rx0[0] - 0.3:
            Rtk, rx = Rtk1, rx1
            print('\n=> DUNG bu theo do cao (kiem cheo x tot hon ro)')
        else:
            print('\n=> KHONG dung bu theo do cao (khong cai thien ro)')
    print('Dat neu: kiem cheo x RMS <= 1.5 mm, trung binh 2 do cao gan nhau (|chenh x| < 1 mm).')
    R, t, k = Rtk
    if a.khong_neo:
        print('R =', R.round(6).tolist(), '\nt =', t.round(6).tolist(), '\nbu kx ky =', None if k is None else k)
        return
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import calib_ngoai_tham as cn
    bu = None if k is None else {'kx': float(k[0]), 'ky': float(k[1])}
    cn.neo_mo_hinh(argparse.Namespace(neo_diem=a.neo_diem, thu_muc=a.thu_muc), os.path.expanduser(a.so_voi), R, t, bu)


def khop(P, Q, kabsch, bu, z_ref, vong=200):
    """Q ~ R P + t (+ [kx, ky, 0] (z - z_ref) neu bu). Lap xen ke: giai cung tren Q da tru bu, roi hoi quy bu
    tren phan du theo do cao. Tra ve (R, t, k hoac None)."""
    k = np.zeros(2)
    dz = Q[:, 2] - z_ref
    for _ in range(vong if bu else 1):
        Qc = Q.copy()
        Qc[:, :2] -= np.outer(dz, k)
        R, t = kabsch(P, Qc)
        if not bu:
            break
        du = Q - (P @ R.T + t)
        k_moi = (du[:, :2] * dz[:, None]).sum(0) / max((dz ** 2).sum(), 1e-12)
        if np.abs(k_moi - k).max() < 1e-7:
            k = k_moi
            break
        k = k_moi
    return R, t, (k if bu else None)


def du_doan(Rtk, p, z_ref):
    R, t, k = Rtk
    q = R @ p + t
    if k is not None:
        q = q + np.array([k[0], k[1], 0.0]) * (q[2] - z_ref)
    return q


def main():
    ap = argparse.ArgumentParser(description='Calib camera -> tay o 2 do cao, dua hop mot lan')
    ap.add_argument('--m6_dir', default=M6_DIR)
    ap.add_argument('--thu_muc', default='~/calib_2_muc')
    sub = ap.add_subparsers(dest='lenh', required=True)
    c = sub.add_parser('chay', help='tay dat hop o 2 do cao, camera doc')
    c.add_argument('--ke_mm', type=float, required=True, help='do day tam ke do bang thuoc cap (mm)')
    c.add_argument('--ke_dat_them_mm', type=float, default=0.0,
                   help='tren tam ke, dat va gap cao hon lenh chung nay mm (tay de hop xuong tam). Khong doi diem ghi')
    c.add_argument('--be_m', type=float, default=0.0, help='do cao mat be (m). Mac dinh: be thap trong m6_levels')
    c.add_argument('--luoi', nargs='*', metavar='X,Y', help='diem luoi (m). Mac dinh 9 diem x 310/333/355 y -45/0/+45')
    c.add_argument('--cfg', default='', help='m6_levels.yaml (mac dinh cua nhom)')
    c.add_argument('--noi_tiep', action='store_true', help='ghi them vao diem.csv da co')
    c.add_argument('-y', '--yes', action='store_true')
    g = sub.add_parser('giai', help='giai R, t va neo vao be A')
    g.add_argument('--bo', type=int, nargs='*', help='so thu tu diem bo ra (theo bang in)')
    g.add_argument('--khong_neo', action='store_true')
    g.add_argument('--khong_bu_cao', action='store_true', help='chi mo hinh cung, khong bu theo do cao')
    g.add_argument('--neo_diem', default='0.310,0.0,0.160', help='diem neo (m, he tay nghia cu)')
    g.add_argument('--so_voi', default='~/ros2_ws/src/amm_base_description/config/camera_arm_calib.yaml')
    a = ap.parse_args()
    {'chay': lenh_chay, 'giai': lenh_giai}[a.lenh](a)


if __name__ == '__main__':
    main()
