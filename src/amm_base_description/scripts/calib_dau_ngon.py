#!/usr/bin/env python3
"""CALIB CAMERA -> TAY BANG MARKER DAN O DAU 2 NGON KEP (28/12/2026, phuong an cua thay).

Y tuong: dan tam marker hop (28.5 mm, ID 0/1/2) vao dau 2 ngon DANG KHEP, mat marker dung thang quay ve camera.
Tay tu chay qua luoi diem (nhieu x, y, NHIEU DO CAO), moi diem camera doc marker, dong hoc thuan cho vi tri
dau ngon. Giai R, t tu cac cap diem. Khac calib-auto cua nhom (17/12, chi mot do cao 160 mm, phai gap dat hop):
  - phu ca khong gian 3D nen lo / sua duoc loi theo do cao
  - chuan do la dong hoc thuan cua tay, khong qua hop, be, thuoc
Khong sua file nao cua nhom: m6_track.py nap lam thu vien (giong calib_2_muc.py).

GIU QUY UOC MO HINH A CUA NHOM: mo hinh A tra z = MAT BE noi hop dat (calib-solve ghep marker voi stand_h),
x = MAT MARKER (tam hop lui nua chieu sau). Marker tren hop nam cao hon mat be --marker_hop_mm (20 mm, hop 40 mm).
Vi vay diem chuan cua moi lan do:
  Q = dau ngon that + lech marker (--lech_mm) - (0, 0, marker_hop_mm)
  dau ngon that z = TCP mo hinh z + tip_dz(khe ngon) + z_offset_mm (m6_levels.yaml), dung cach tcp_z_for_tip cua nhom
Neu bo buoc tru marker_hop_mm, tay se gap cao hon 20 mm (truot khoi hop).

GIAM SAI SO CUA TAY (ro J1 ~0.7 do, J2 J3):
  - moi diem deu toi tu CUNG MOT HUONG: J1 quay toi tu phia am (--j1_bu do), roi ha thang tu tren xuong 40 mm
  - kep giu cung mot huong trong khong gian (yaw nhu luc gap hop) nen mat marker luon quay ve camera
  - chay luoi --vong 2 lan: chenh lech giua 2 lan cung diem = do lap lai cua tay + camera (in ra khi giai)

CHUAN BI:
  1. T1 chay, camera che do arm: ros2 service call /cam_manager/arm std_srvs/srv/Trigger
  2. DON TRONG vung truoc xe (khong be, khong hop): tay ha toi do cao 130 mm tinh tu san.
  3. Dan marker len TAM CUNG (bia cung, nhua in 3D), khong dan giay roi.
  4. Do bang thuoc kep: tam marker lech bao nhieu so voi diem giua 2 dau ngon (--lech_mm, xem duoi).
CHAY:
  python3 calib_dau_ngon.py kiem                                  (chi tinh IK luoi, tay KHONG chay)
  python3 calib_dau_ngon.py chay --lech_mm -6,0,0                 (tay chay, ghi ~/calib_dau_ngon/diem.csv)
  python3 calib_dau_ngon.py giai                                  (giai, so voi mo hinh dang dung, ghi ket qua)
--lech_mm dx,dy,dz: tam marker tru diem giua 2 dau ngon, theo he tay: x ra truoc (xa xe), y sang trai, z len (mm).
  Marker dan phia truoc ngon (phia camera) thi dx AM, vd ngon day 8 mm + tam 2 mm -> dx = -(4 + 2) = -6.
Dung khan: ros2 service call /stm32_bridge/estop std_srvs/srv/Trigger
"""

import argparse
import csv
import importlib.util
import inspect
import math
import os
import sys
import time

import numpy as np

M6_DIR = '~/amm_ws/prototype/tools'
X_MAC_DINH = (0.290, 0.310, 0.330)          # x TAM MARKER (m) = mat marker hop: tam hop 312 .. 352 (vung gap 310 .. 355)
Y_MAC_DINH = (-0.045, 0.0, 0.045)          # y tam marker (m)
H_MAC_DINH = (0.130, 0.160, 0.190, 0.220)   # do cao MAT BE tuong duong (m): marker o h + marker_hop_mm
GIOI_HAN_DO = 88.0                          # nhu FW_LIMIT cua IK nhom (firmware +-90)
TRUONG = ['vong', 'diem', 'h_m', 'tcp_x', 'tcp_y', 'tcp_z', 'q1', 'q2', 'q3', 'q4', 'q5',
          'Qx', 'Qy', 'Qz', 'id', 'n', 'cam_x', 'cam_y', 'cam_z', 'rung_mm']


def nap_m6(m6_dir):
    duong_dan = os.path.join(os.path.expanduser(m6_dir), 'm6_track.py')
    if not os.path.exists(duong_dan):
        sys.exit(f'Khong thay {duong_dan}. Dung --m6_dir.')
    spec = importlib.util.spec_from_file_location('m6_track', duong_dan)
    mod = importlib.util.module_from_spec(spec)
    sys.modules['m6_track'] = mod
    spec.loader.exec_module(mod)
    # Kiem tra dung ban da doc (28/12/2026), tranh goi sai khi nhom doi ham
    can = {'collect_still': ['io', 'ids', 'last', 'min_n', 'timeout', 'label'],
           'yaw0_of': ['mq', 'chain'], 'kabsch': ['P', 'Q'], 'load_tcfg': ['path']}
    for ten, tham in can.items():
        fn = getattr(mod, ten, None)
        if fn is None or list(inspect.signature(fn).parameters) != tham:
            sys.exit(f'm6_track.{ten} khac ban da kiem tra (28/12/2026). Khong chay, bao lai de sua calib_dau_ngon.')
    for ten in ('gap_to_rad', 'tip_dz_mm', 'grip_model', 'load_cfg', 'load_mq'):
        if not hasattr(mod.lv, ten):
            sys.exit(f'm6_pick_levels thieu {ten}. Bao lai de sua calib_dau_ngon.')
    return mod, duong_dan


def so_list(s, mac_dinh):
    return tuple(float(v) for v in s.split(',')) if s else mac_dinh


def lap_luoi(m6, mq, chain, a, cfg, crank):
    """IK cho moi diem luoi. Tra ve list dict, va list loi."""
    lech = np.array(so_list(a.lech_mm, (0.0, 0.0, 0.0))) / 1000.0
    q_khe = m6.lv.gap_to_rad(a.khe_mm, crank)
    tip_dz = m6.lv.tip_dz_mm(q_khe, crank) / 1000.0
    z_off = float(cfg['z_offset_mm']) / 1000.0
    m_hop = a.marker_hop_mm / 1000.0
    yaw = m6.yaw0_of(mq, chain)
    ds, loi = [], []
    xs, ys, hs = so_list(a.x, X_MAC_DINH), so_list(a.y, Y_MAC_DINH), so_list(a.h, H_MAC_DINH)
    for h in sorted(hs, reverse=True):            # cao truoc: tay di tu tren xuong, it vuong
        for x in xs:
            for y in ys:
                # tam marker that o (x + dx, y + dy, h + m_hop) => dau ngon that o tam marker - lech
                # => TCP mo hinh z = dau ngon z - tip_dz - z_off (nguoc tcp_z_for_tip cua nhom)
                tip = np.array([x, y, h + m_hop]) - lech
                tcp = np.array([tip[0], tip[1], tip[2] - tip_dz - z_off])
                diem = {'h': h, 'tcp': tcp}
                try:
                    q, e_p, e_t, e_y = mq.plan_tcp(chain, list(tcp), yaw, mq.POSES['GRASP_A'])
                    tren = tcp + [0.0, 0.0, a.tren_mm / 1000.0]
                    qt, e_p2, e_t2, _ = mq.plan_tcp(chain, list(tren), yaw, mq.POSES['PRE_A'])
                except Exception as e:  # noqa: BLE001 - IK nhom nem nhieu loai loi
                    loi.append(f'({x:.3f}, {y:+.3f}, h {h * 1000:.0f}): {e}')
                    continue
                if max(e_p, e_p2) > 1.0 or max(e_t, e_t2) > 0.5 or e_y > 0.5:
                    loi.append(f'({x:.3f}, {y:+.3f}, h {h * 1000:.0f}): IK khong toi, lech {max(e_p, e_p2):.1f} mm')
                    continue
                if max(abs(math.degrees(v)) for v in q + qt) > GIOI_HAN_DO:
                    loi.append(f'({x:.3f}, {y:+.3f}, h {h * 1000:.0f}): khop vuot {GIOI_HAN_DO:.0f} do')
                    continue
                if abs(q[4] - qt[4]) > math.radians(1.0):
                    loi.append(f'({x:.3f}, {y:+.3f}, h {h * 1000:.0f}): J5 tren va duoi khac nhau')
                    continue
                diem.update(q=q, q_tren=qt)
                ds.append(diem)
    return ds, loi, (q_khe, tip_dz, z_off, m_hop, lech)


def diem_chuan(chain, mq, q, hang):
    """Q (m, quy uoc mo hinh A cua nhom) tu goc khop THAT doc ve: dong hoc thuan -> dau ngon -> tam marker."""
    _, tip_dz, z_off, m_hop, lech = hang
    t = chain.fk(dict(zip(mq.IK_JOINTS, q)))[:3, 3]
    tip = t + np.array([0.0, 0.0, tip_dz + z_off])
    return t, tip + lech - np.array([0.0, 0.0, m_hop])


# ------------------------------------------------------------------------------------------------ kiem / chay
def lenh_chay(a, chi_kiem=False):
    m6, duong_dan = nap_m6(a.m6_dir)
    base, lv = m6.base, m6.lv
    cfg = lv.load_cfg(a.cfg or lv.DEFAULT_CFG)
    table = base.load_object_table()
    mq = lv.load_mq()
    io = m6.TrackIo(need_arm=not chi_kiem, need_cam=not chi_kiem)
    thu_muc = os.path.expanduser(a.thu_muc)
    file_diem = os.path.join(thu_muc, 'diem.csv')
    ghi = 0
    try:
        chain = mq.UrdfChain(io.wait_urdf())
        crank, _ = lv.grip_model(cfg)
        ds, loi, hang = lap_luoi(m6, mq, chain, a, cfg, crank)
        q_khe, tip_dz, z_off, m_hop, lech = hang
        print(f'm6_track: {duong_dan}')
        print(f'Khe ngon {a.khe_mm:.1f} mm (goc {math.degrees(q_khe):.2f} do, dau ngon cao them {tip_dz * 1000:.2f} mm), '
              f'z_offset {z_off * 1000:+.1f} mm, marker tren hop {m_hop * 1000:.0f} mm, '
              f'lech marker {np.round(lech * 1000, 1).tolist()} mm')
        print(f'{len(ds)} diem tay toi duoc' + (f', bo {len(loi)}:' if loi else ''))
        for s in loi:
            print('  BO ' + s)
        for k, d in enumerate(ds):
            print(f'  {k:2d} h {d["h"] * 1000:3.0f}  TCP ({d["tcp"][0] * 1000:5.1f}, {d["tcp"][1] * 1000:+5.1f}, '
                  f'{d["tcp"][2] * 1000:5.1f})  J1..J5 {base.fmt_deg(d["q"])}')
        if len({d['h'] for d in ds}) < 3 or len(ds) < 12:
            sys.exit('Can it nhat 12 diem tren it nhat 3 do cao. Doi --x --y --h.')
        if chi_kiem:
            print('\nChi kiem tra, tay KHONG chay. Chay that: python3 calib_dau_ngon.py chay --lech_mm dx,dy,dz')
            return
        os.makedirs(thu_muc, exist_ok=True)
        if os.path.exists(file_diem) and not a.noi_tiep:
            sys.exit(f'{file_diem} da co. Doi ten / xoa, hoac --noi_tiep de ghi them')
        if not a.lech_mm:
            sys.exit('Thieu --lech_mm dx,dy,dz (mm): do bang thuoc kep tam marker so voi diem giua 2 dau ngon')
        base.confirm('Vung truoc xe da DON TRONG (khong be, khong hop). Mot nguoi dung canh cong tac 24 V.', a.yes)

        io.wait_joints()
        HOME = mq.POSES['HOME']
        io.ensure_ready(HOME)
        io.move_arm(HOME, label='HOME')
        io.move_wrist(0.0)
        io.move_gripper(q_khe, f'KHEP NGON (khe {a.khe_mm:.1f} mm)')
        io.spin(1.0)
        input('>>> Dan TAM marker vao dau 2 ngon dang khep: mat marker DUNG THANG, quay ve camera (phia xe),\n'
              '    canh marker song song mat xe. Bo tay ra roi Enter de bat dau ...')
        bu = math.radians(a.j1_bu)
        new = not os.path.exists(file_diem)
        with open(file_diem, 'a', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            if new:
                w.writerow(TRUONG)
            for vong in range(1, a.vong + 1):
                print(f'\n================ VONG {vong}/{a.vong} ================')
                for k, d in enumerate(ds):
                    print(f'\n--- Vong {vong}, diem {k + 1}/{len(ds)}: h {d["h"] * 1000:.0f} mm, '
                          f'TCP ({d["tcp"][0] * 1000:.0f}, {d["tcp"][1] * 1000:+.0f}) mm ---')
                    # cung mot huong toi: J1 tu phia am, J5 dat truoc, roi ha thang tu tren
                    q_truoc = list(d['q_tren'][:4])
                    q_truoc[0] -= bu
                    io.move_arm(q_truoc, label='tren diem, J1 lui (cung huong toi)')
                    io.move_wrist(d['q'][4])
                    io.move_arm(d['q_tren'][:4], base.SPEED_SLOW, 'tren diem')
                    io.move_arm(d['q'][:4], base.SPEED_SLOW, 'ha toi diem')
                    mid, s = m6.collect_still(io, table.keys(), {}, label='')
                    if mid is None:
                        print(f'  KHONG doc duoc marker ({ {kk: len(v) for kk, v in s.items()} }), bo qua diem nay')
                    else:
                        io.spin(0.2)
                        q_that = [float(io.joint.get(n, v)) for n, v in zip(mq.IK_JOINTS, d['q'])]
                        tcp, Q = diem_chuan(chain, mq, q_that, hang)
                        P = np.array([v[0] for v in s]) * 1000.0
                        pc, rung = np.median(P, axis=0), float(np.max(np.std(P, axis=0)))
                        w.writerow([vong, k, f'{d["h"]:.4f}'] + [f'{v:.5f}' for v in tcp]
                                   + [f'{v:.5f}' for v in q_that] + [f'{v:.5f}' for v in Q]
                                   + [mid, len(s)] + [f'{v:.2f}' for v in pc] + [f'{rung:.2f}'])
                        f.flush()
                        ghi += 1
                        print(f'  Camera ({pc[0]:.1f}, {pc[1]:.1f}, {pc[2]:.1f}) mm, ID {mid}, rung {rung:.2f} mm'
                              + ('  CANH BAO rung > 2 mm' if rung > 2.0 else '') + f'  | Q {np.round(Q * 1000, 1)}')
                    io.move_arm(d['q_tren'][:4], base.SPEED_SLOW, 'nhac len')
        io.move_wrist(0.0)
        io.move_arm(HOME, label='HOME')
        print(f'\nXong {ghi} lan do. Tiep: python3 calib_dau_ngon.py giai')
    except RuntimeError as e:
        print(f'LOI: {e}\nDung khan neu can: ros2 service call /stm32_bridge/estop std_srvs/srv/Trigger')
    except KeyboardInterrupt:
        print('\nHuy. Neu tay con chay: ros2 service call /stm32_bridge/estop std_srvs/srv/Trigger')
    finally:
        io.close()
        if ghi:
            print(f'Da ghi {ghi} dong vao {file_diem}')


# ------------------------------------------------------------------------------------------------ giai
def doc_diem(path):
    with open(path, encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        sys.exit(f'{path} trong')
    P = np.array([[float(r['cam_x']), float(r['cam_y']), float(r['cam_z'])] for r in rows]) / 1000.0
    Q = np.array([[float(r['Qx']), float(r['Qy']), float(r['Qz'])] for r in rows])
    return rows, P, Q


def bang_du(ten, rows, du):
    """In trung binh phan du (mm) theo do cao: chi ra loi theo do cao neu co."""
    print(f'\n{ten}: phan du = mo hinh - chuan (mm), trung binh theo do cao')
    print('   h (mm)   so lan    x       y       z')
    hs = np.array([float(r['h_m']) for r in rows])
    for h in sorted(set(np.round(hs, 4))):
        m = np.isclose(hs, h)
        tb = du[m].mean(0)
        print(f'   {h * 1000:5.0f}    {int(m.sum()):3d}   {tb[0]:+6.2f}  {tb[1]:+6.2f}  {tb[2]:+6.2f}')
    r = np.sqrt((du ** 2).mean(0))
    print(f'   RMS tat ca: x {r[0]:.2f}  y {r[1]:.2f}  z {r[2]:.2f} mm')


def lenh_giai(a):
    m6, _ = nap_m6(a.m6_dir)
    thu_muc = os.path.expanduser(a.thu_muc)
    rows, P, Q = doc_diem(os.path.join(thu_muc, 'diem.csv'))
    bo = set(a.bo or [])
    giu = [i for i in range(len(rows)) if i not in bo]
    rows, P, Q = [rows[i] for i in giu], P[giu], Q[giu]
    if len(rows) < 12:
        sys.exit(f'Chi co {len(rows)} diem')
    print(f'{len(rows)} lan do' + (f', bo {sorted(bo)}' if bo else ''))

    # 1. Do lap lai: cung diem, khac vong
    nhom = {}
    for i, r in enumerate(rows):
        nhom.setdefault(r['diem'], []).append(i)
    lap = [P[v[1]] - P[v[0]] for v in nhom.values() if len(v) >= 2]
    lapq = [Q[v[1]] - Q[v[0]] for v in nhom.values() if len(v) >= 2]
    if lap:
        lap, lapq = np.array(lap) * 1000, np.array(lapq) * 1000
        print(f'\nDo lap lai giua 2 vong ({len(lap)} diem), camera thay marker lech (mm): '
              f'x {np.abs(lap[:, 0]).mean():.2f}  y {np.abs(lap[:, 1]).mean():.2f}  z {np.abs(lap[:, 2]).mean():.2f} '
              f'trung binh, lon nhat {np.linalg.norm(lap, axis=1).max():.2f}. '
              f'(Goc khop doc ve lech {np.linalg.norm(lapq, axis=1).max():.2f} mm)')

    # 2. Mo hinh dang dung (m6_track.yaml) tren cung du lieu: co loi theo do cao khong
    tcfg = m6.load_tcfg(m6.DEFAULT_TCFG)
    A = tcfg['model'].get('A')
    if A:
        R0, t0 = np.array(A['R']), np.array(A['t'])
        bang_du('MO HINH DANG DUNG (m6_track.yaml)', rows, (P @ R0.T + t0 - Q) * 1000)

    # 3. Mo hinh cung moi + kiem cheo bo 1 diem
    R, t = m6.kabsch(P, Q)
    du = (P @ R.T + t - Q) * 1000
    bang_du('MO HINH MOI (giai tu cac lan do nay)', rows, du)
    loo = []
    for i in range(len(rows)):
        j = [k for k in range(len(rows)) if k != i]
        Ri, ti = m6.kabsch(P[j], Q[j])
        loo.append((Ri @ P[i] + ti - Q[i]) * 1000)
    loo = np.array(loo)
    rl = np.sqrt((loo ** 2).mean(0))
    print(f'\nKiem cheo (bo 1 diem): RMS x {rl[0]:.2f}  y {rl[1]:.2f}  z {rl[2]:.2f} mm, '
          f'lon nhat xy {np.linalg.norm(loo[:, :2], axis=1).max():.2f} mm')
    print('Dat neu: RMS x kiem cheo <= 1.5 mm VA trung binh x theo do cao (bang tren) khong lech nhau qua 1.5 mm.')
    print('Neu trung binh x lech theo do cao co quy luat (mo hinh cung khong khu duoc): GIU mo hinh dang dung va dung')
    print('bang bu chieu sau theo do cao (config/bu_sau_theo_cao.yaml). Bang de xuat tu MO HINH DANG DUNG:')
    if A:
        hs = np.array([float(r['h_m']) for r in rows])
        d0 = (P @ R0.T + t0 - Q) * 1000
        print('  diem:            # [h mat hop (mm), dx = camera - chuan (mm)], tu calib dau ngon')
        for h in sorted(set(np.round(hs, 4))):
            print(f'    - [{h * 1000:.1f}, {d0[np.isclose(hs, h), 0].mean():.1f}]')

    # 4. Ghi ket qua (KHONG ghi de file cua nhom hay cua xe)
    out = os.path.join(thu_muc, 'ket_qua.yaml')
    with open(out, 'w', encoding='utf-8') as f:
        f.write(f'# calib_dau_ngon.py giai, {time.strftime("%Y-%m-%d %H:%M")}, {len(rows)} lan do\n')
        f.write(f'# kiem cheo RMS x {rl[0]:.2f} y {rl[1]:.2f} z {rl[2]:.2f} mm\n')
        f.write('# Dung cho m6_track.yaml (model.A) va camera_arm_calib.yaml (model_a). SAO LUU truoc khi chep.\n')
        f.write('model_a:\n  R:\n')
        for row in R:
            f.write(f'  - [{row[0]:.6f}, {row[1]:.6f}, {row[2]:.6f}]\n')
        f.write(f'  t: [{t[0]:.6f}, {t[1]:.6f}, {t[2]:.6f}]\n')
    print(f'\nDa ghi {out}. CHUA chep vao file nao: kiem tra ket qua truoc.')


def main():
    ap = argparse.ArgumentParser(description='Calib camera -> tay bang marker o dau 2 ngon khep')
    ap.add_argument('--m6_dir', default=M6_DIR)
    ap.add_argument('--thu_muc', default='~/calib_dau_ngon')
    sub = ap.add_subparsers(dest='lenh', required=True)
    for ten, mo_ta in (('kiem', 'chi tinh IK luoi, tay khong chay'), ('chay', 'tay chay luoi, camera doc')):
        c = sub.add_parser(ten, help=mo_ta)
        c.add_argument('--lech_mm', default='', help='dx,dy,dz tam marker tru diem giua 2 dau ngon (mm, he tay)')
        c.add_argument('--x', default='', help='x tam marker (m, = mat marker hop), vd 0.290,0.310,0.330')
        c.add_argument('--y', default='', help='y tam marker (m), vd -0.045,0,0.045')
        c.add_argument('--h', default='', help='do cao mat be tuong duong (m), vd 0.13,0.16,0.19,0.22')
        c.add_argument('--marker_hop_mm', type=float, default=20.0, help='tam marker cao hon mat be tren hop that')
        c.add_argument('--khe_mm', type=float, default=2.0, help='khe 2 dau ngon khi khep (mm). 0 = ep sat, servo nong')
        c.add_argument('--tren_mm', type=float, default=40.0, help='diem tren de ha thang xuong (mm)')
        c.add_argument('--j1_bu', type=float, default=2.0, help='J1 toi tu phia am lech them (do), khu ro J1')
        c.add_argument('--vong', type=int, default=2, help='so vong luoi (>= 2 de do lap lai)')
        c.add_argument('--cfg', default='', help='m6_levels.yaml (mac dinh cua nhom)')
        c.add_argument('--noi_tiep', action='store_true')
        c.add_argument('-y', '--yes', action='store_true')
    g = sub.add_parser('giai', help='giai R, t, so voi mo hinh dang dung')
    g.add_argument('--bo', type=int, nargs='*', help='so thu tu dong bo ra (0 = dong dau)')
    a = ap.parse_args()
    if a.lenh == 'giai':
        lenh_giai(a)
    else:
        lenh_chay(a, chi_kiem=(a.lenh == 'kiem'))


if __name__ == '__main__':
    main()
