#!/usr/bin/env python3
"""GAP NHANH (12/12/2026): chay m6_track cua nhom voi vong gap rut gon. KHONG sua file nao cua m6_track.

Nap m6_track.py (~/amm_ws/prototype/tools), thay 2 ham trong bo nho roi goi main() cua no.
Moi lenh con va tham so cua m6_track giu nguyen (run, --step, --tai-cho, --loop, watch ...).

Khac m6_track goc, CHI o doan gap:
  1. J5 xoay ngay khi roi HOME, song song voi doan HOME -> PRE. Khong con dung o PRE cho xoay co tay.
  2. PRE thap: diem tren hop cach diem gap --pre_gap mm (mac dinh 40, m6_levels.yaml dang 85).
     O khoang 40 mm, J4 tai PRE gan bang J4 o HOME, nen J4 quay MOT CHIEU tu HOME toi GRASP,
     khong doi chieu qua khe ro (o 85 mm J4 quay -13,8 do roi quay nguoc 24 do khi ha).
     Dau ngon dang mo van cao hon dinh hop 40 mm khoang 13 mm. Doan ha con khoang 1,0 s thay 1,6 s.
  3. Kep xong nhac THANG tu GRASP len CARRY_F, bo buoc nhac ve PRE.
     Mo phong (hop x 310-355, y +-45 mm, xoay 0-30 do): duong nhac doc 68-75 do ngay tu dau, do cao tang deu
     (hop khong bi keo le tren be). Hop khong vao vung tren lidar (x nho nhat cua hop 177 mm, lidar toi 160 mm).
     J5 ve 0 o CARRY_F, chay song song voi luc cho kiem tra gap hut (--cho_hut, mac dinh 0.8 s thay hold_s 1.5 s).
  4. (14/12) J5 xoay sang goc dat trong luc tay chay CARRY_F -> PRE dat, khong dung o PRE cho xoay.
     Doan ha dat, tha, nhac giu nguyen (dat can than).
  5. (14/12) Kiem tra cho dat sau HOME: du 20 mau va it nhat 1.5 s thi dung (truoc: luon cho check_s 5 s,
     ma chi dung 20 mau cuoi, nen do chinh xac nhu cu).
  6. (14/12) --cho_file: dock_cam khoi dong san trong luc xe dock, gap_nhanh nap xong, ve HOME roi cho lenh.
     Lenh kem toa do [C6] (JSON): dung luon, khong bat camera do lai (C6 va tay lech 0.0 - 0.8 mm khi so).
     Detection.__init__ khac ban kiem tra thi do lai bang camera nhu cu.
  7. (16/12) --mang (can --cho_file): gap xong GIU HOP o CARRY_F, in '[gap_nhanh] DANG GIU HOP' roi cho lenh
     dat trong CUNG file: {"lenh": "dat", "x": .., "y": .. (m, tu J1), "be": "cao"} (hoac "h": m). Xe chay sang
     tram tha trong luc nay (tay khong spin ROS, khong ton CPU). Nhan lenh: dat o (x, y) do cao be do, mo kep,
     ve HOME, kiem tra cho dat bang camera tai (x, y). 'huy': thoat, tay VAN GIU HOP (nguoi lay hop ra).
     --be_dat TEN: be mac dinh cho lenh dat (ten trong m6_levels.yaml), kiem tra ngay luc khoi dong.
  9. (17/12) --j1_bu DO (mac dinh 0 = TAT tu 17/12 17:30, bat lai: --j1_bu 2.5): J1 LUON TOI DICH TU MOT PHIA (goc tang). Dich nho hon goc hien tai thi
     di lo xuong dich - DO roi quay len dich (them ~0.5 s). Ly do: sau khi thay khop 1, J1 ro khi doi chieu
     khoang 0.6-0.8 do (sau encoder: mat bich vit tri, dai, hop so). calib-auto 17/12: tay di ngang 90 mm camera
     chi thay 78-81 mm, nua co doi chieu hut them ~3.5 mm (0.6 do o 0.333 m). Ap dung cho MOI lenh (run, calib-auto,
     zone-test...) khi chay qua gap_nhanh: hieu chuan va gap phai cung cach toi dich. --j1_bu 0: tat.
     1.5 → 2.5 (17/12 13:50): so lan calib cu va moi, diem y -45 doi 4.0-8.2 mm = ro 0.7-1.4 do, 1.5 khong du bien.
     2.5 → 0 (17/12 17:30): thu that (gap tai cho va xe dock roi gap), KHONG bu gap trung tam hop (dat lech
     0.3-0.9 mm), CO bu ngon trai day hop 2-2.8 mm va 1 lan ngon de len hop. Buoc J1 quay lai sau khi di lo
     con lam tay khung. Mo hinh camera 14:00 giai voi bu: lan hieu chuan sau chay KHONG bu cho cung cach.
  8. (16/12) --nhieu (can --cho_file): SONG SUOT MISSION, gap nhieu hop. Xong moi hop (in 'Ket qua: ...') quay
     lai cho lenh moi trong cung file, khong thoat (m6_track chay --loop). Mission chi khoi dong 1 lan luc xe
     con dung o home: khong mo tien trinh moi (bao discovery DDS, Pi nghet, Nav2 tu huy) trong luc xe chay.
     'huy' luc dang cho lenh gap: thoat sach (tay o HOME).
  10. (17/12) Tha hop xong ve HOME nhanh (--nhac_tha, --thang_j5, --thang_j1). Truoc: nhac len PRE dat (85 mm),
     DUNG cho J5 ve 0, roi moi ve HOME (khoang 5.5 s). Duong khop PLACE -> HOME la duong HOME -> GRASP di nguoc:
     mo phong 12/12, dau ngon con THAP HON DINH HOP trong 34 mm ngang cuoi, ngon dang mo om hop (khe 7-10 mm
     moi ben) nen se quet hop neu J5 lech (lan 34 sin|J5| mm), J5 xoay luc con om hop, hoac J1 doi goc.
     - |J5 o PLACE| <= --thang_j5 (5 do) va J1 quet <= --thang_j1 (2 do, tinh ca --j1_bu di lo): ve THANG
       PLACE -> HOME, J5 ve 0 song song (khoang 2.5 s). Mission --mang dat o (0.35, 0) thuong vao truong hop nay.
     - Khong du: nhac NGAN --nhac_tha mm (40, nhu PRE gap: dau ngon mo cao hon dinh hop ~13 mm), roi ve HOME,
       J5 ve 0 song song (khoang 3.9 s). Diem nhac lay tren duong khop PLACE -> PRE dat (dung duong nhac cu),
       khong giai IK lai. PRE truoc khi dat giu nguyen (xep 2 tang sau nay).
     --nhac_tha 0: cach cu. --thang_j5 0: khong bao gio ve thang.
  12. (17/12) --nhac_cham K (mac dinh 1.4): doan nhac hop GRASP -> CARRY_F cham K lan (proxy keo dai T, van toc / K,
     gia toc / K^2). Ly do: buoc do J4 quyet dinh (~3.4 s), J2 nang ca tay + hop toi 29 do/s, ham 17 do/s2 o cuoi
     → J2 giat ban, ca de xe rung. K 1.4: ham con ~8.7 do/s2, them ~1.4 s. 1.0: tat. Can arm_fast_proxy ban 17/12.
  11. (17/12) DAT nhu GAP: --pre_dat mac dinh 40 mm (truoc: 85 mm theo m6_levels.yaml). Tay toi diem tren cho dat
     40 mm (J5 xoay song song), roi ha thang dung dat hop. --pre_dat 0: KHONG dung o PRE, ha thang tu CARRY_F
     xuong PLACE (nguoc duong nhac GRASP -> CARRY_F, doc 68-75 do), PRE van tinh o --nhac_tha de nhac len sau
     khi tha. Xep 2 tang sau nay: dat lai --pre_dat cao hon chieu cao hop.
  13. (18/12) XEP CHONG 2 TANG (hop cao HOP_CAO 40 mm). Toa do [C6] co "tang" (dock_cam tinh tu z marker):
     GAP o do cao be + 40 mm x (tang - 1). plan_at GAP dung do cao nay bat ke m6_track lay h tu dau (ST['h_gap']).
     Kiem tra gap hut o CARRY_F: hop tang >= 2 bo qua cac hop tang khac (hop duoi co the cung ID, lech 2-3 mm).
     Lenh dat co "tang": dat o do cao be + 40 mm x (tang - 1), dung x, y cua o (hop tang 1 da dat o do).
     Han che: m6_track chi biet do cao be, hop tang 2 bi tat ca level loai, nen kiem tra gap hut va kiem tra
     cho dat bang camera KHONG thay hop tang 2 (gap hut khong bat duoc, dat xong bao DA_DAT).
  14. (18/12) KEP / NHA NHANH. Log mission co gio (18/12 12:57): Kep -> KEP toi CARRY_F 2.7 s, Kep -> MO toi ve
     HOME 2.0 s. m6_pick_test Io.move_gripper chay quy dao gripper 1.5 s (servo MG996R tu quay 35 do trong ~0.15 s),
     roi gap_nhanh cho them 1.0 s (kep) / 0.5 s (nha). Nay: quy dao --t_kep 0.3 s, cho --cho_kep 0.3 s, --cho_nha
     0.2 s. Bot ~3.5 s moi hop. --t_kep 1.5 --cho_kep 1.0 --cho_nha 0.5: nhu cu.
     Dat tang >= 2 (muc 13): bo kiem tra cho dat bang camera (m6 khong biet tang 2, 18/12 12:57 cho het 5.0 s).
  15. (25/12) --bo_be: BO NHAN DANG BE. m6_track goc chi nhan hop khi z do duoc cach mot be trong m6_levels.yaml
     <= level_tol_mm (15 mm), roi gap o z DO DUOC (Detection.h la z tinh tu mo hinh A, khong phai stand_h).
     --bo_be: nhan moi hop co z trong --h_min .. --h_max (mm, mac dinh 100 .. 230, nhu dock_cam. 26/12: truoc 150 .. 205), ten be in ra la
     'h<z mm>' (vd be h189). Gap va --tai-cho dat lai o chinh z do. Chi doi Model.level_of trong bo nho, chi mo
     hinh A, chi lenh run / watch. Vung gap van theo region trong m6_track.yaml. Ly do: thu gap tai cho o nhieu
     do cao (25/12: mo hinh 17/12 dung o ca be 160 va tam ke 190 mm) ma khong phai khai bao be cho tung do cao.
Lenh calib-* khong bi anh huong (chi doi PRE cho run va watch).

Cach dung (tham so rieng dat TRUOC lenh con):
  python3 ~/ros2_ws/src/amm_base_description/scripts/gap_nhanh.py run --step --tai-cho
  python3 ~/ros2_ws/src/amm_base_description/scripts/gap_nhanh.py --pre_gap 45 run --tai-cho
  python3 ~/ros2_ws/src/amm_base_description/scripts/gap_nhanh.py --goc run --tai-cho     (vong goc, de so sanh)
  python3 ~/ros2_ws/src/amm_base_description/scripts/gap_nhanh.py --bo_be run --step --tai-cho   (moi do cao)
  dock_cam.py gap A --tay --m6 ~/ros2_ws/src/amm_base_description/scripts/gap_nhanh.py --tay_args 'run --tai-cho'
"""

import argparse
import importlib.util
import inspect
import math
import os
import sys
import time

M6_DIR = '~/amm_ws/prototype/tools'
RUN_CYCLE_ARGS = ['io', 'mq', 'cfg', 'tcfg', 'model', 'd', 'pick', 'place', 'grip_hold', 'last']
PLAN_AT_ARGS = ['mq', 'chain', 'cfg', 'grip', 'xy', 'h', 'yaw_off', 'keys']
DETECT_ARGS = ['io', 'model', 'tcfg', 'cfg', 'ids', 'last', 'buf', 'use_yaw', 'excl']


def load_m6(m6_dir):
    path = os.path.join(os.path.expanduser(m6_dir), 'm6_track.py')
    if not os.path.exists(path):
        sys.exit(f'Khong thay {path}. Dung --m6_dir.')
    spec = importlib.util.spec_from_file_location('m6_track', path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules['m6_track'] = mod
    spec.loader.exec_module(mod)
    for name, want in (('run_cycle', RUN_CYCLE_ARGS), ('plan_at', PLAN_AT_ARGS)):
        fn = getattr(mod, name, None)
        if fn is None or list(inspect.signature(fn).parameters) != want:
            sys.exit(f'm6_track.{name} khac ban da kiem tra (12/12/2026). Chay --goc hoac bao lai de sua gap_nhanh.')
    return mod, path


def patch_j1_mot_phia(base, bu_deg):
    """Thay Io.move_arm: J1 luon toi dich tu phia goc tang (khu ro J1 khi doi chieu). Xem dau file, muc 9."""
    orig = base.Io.move_arm
    d = math.radians(bu_deg)
    amax = (base.REAL_MAX_ACC[0] if hasattr(base, 'REAL_MAX_ACC') else math.radians(40.0))

    def move_arm(self, target_rad, speed=base.SPEED_NORMAL, label=''):
        target = list(target_rad)
        try:
            j1 = self.arm_q()[0]
        except Exception:  # noqa: BLE001
            return orig(self, target, speed, label)
        if target[0] >= j1 - math.radians(0.05):
            return orig(self, target, speed, label)      # dang di len (hoac dung yen): toi thang
        qua = list(target)
        qua[0] = target[0] - d
        orig(self, qua, speed, f'{label or "tay"} (J1 lo {bu_deg:.1f} do)')
        start = self.arm_q()
        dur = max(0.4, math.sqrt(6.0 * d / amax))
        print(f'Tay -> J1 ve dich tu phia goc tang ({dur:.1f} s)')
        self._send(self.arm, base.ARM_JOINTS, self._traj(start, target, dur), 'arm_controller')

    base.Io.move_arm = move_arm


def patch_bo_be(m6, h_min, h_max):
    """Muc 15 (25/12): Model.level_of nhan moi z trong [h_min, h_max] (m), ten be 'h<z mm>'. Chi mo hinh A."""
    orig = m6.Model.level_of

    def level_of(self, p_cam, stand_hs, tol_m):
        if self.kind != 'A':
            return orig(self, p_cam, stand_hs, tol_m)
        R, t = m6.np.asarray(self.d['A']['R']), m6.np.asarray(self.d['A']['t'])
        z = float((R @ p_cam + t)[2])
        if h_min <= z <= h_max:
            return f'h{z * 1000:.0f}', z
        return None, z

    m6.Model.level_of = level_of


def patch_kep_nhanh(base, dur):
    """18/12: thay Io.move_gripper cua m6_pick_test (quy dao 1.5 s) bang quy dao dur giay. Xem dau file, muc 14."""
    io_cls, joint = getattr(base, 'Io', None), getattr(base, 'GRIPPER_JOINT', None)
    if io_cls is None or joint is None or not hasattr(io_cls, 'move_gripper'):
        print('[gap_nhanh] Canh bao: m6_pick_test khac ban da kiem tra (Io.move_gripper), giu kep 1.5 s')
        return
    gap = getattr(base, 'gap_for_grip_rad', None)

    def move_gripper(self, q, label=''):
        self.spin(0.05)
        start = [self.joint.get(joint, q)]
        khe = f'khe ho {gap(q):.1f} mm, ' if gap is not None else ''
        print(f'Kep -> {label} ({khe}{q:.3f} rad, {dur:.2f} s)')
        self._send(self.grip, [joint], self._traj(start, [q], dur), 'gripper_controller')

    io_cls.move_gripper = move_gripper


# ---------------- co tay chay song song voi canh tay ----------------
def wrist_start(io, q, speed=1.5):
    """Gui quy dao J5 (giong LevelIo.move_wrist) nhung KHONG cho. Tra ve (future, ten) de wrist_wait."""
    io.spin(0.1)
    start = [io.joint.get('JOINT_5', 0.0)]
    dur = max(0.5, 1.5 * abs(q - start[0]) / speed)
    print(f'Khop 5 -> {math.degrees(q):.1f} do ({dur:.1f} s, chay song song)')
    if not io.wrist.wait_for_server(timeout_sec=10.0):
        raise RuntimeError('Khong thay action cua wrist_controller')
    goal = io.FJT.Goal()
    goal.trajectory.joint_names = ['JOINT_5']
    goal.trajectory.points = io._traj(start, [q], dur)
    return io.wrist.send_goal_async(goal)


def move_arm_cham(io, base, target, k, label):
    """Nhu io.move_arm nhung gan nhan 'cham:K' vao quy dao: arm_fast_proxy keo dai buoc K lan (xem muc 12)."""
    if k <= 1.0:
        return io.move_arm(target, base.SPEED_SLOW, label)
    goc = io.FJT

    class _Shim:
        def __getattr__(self, n):
            return getattr(goc, n)

        @staticmethod
        def Goal():  # noqa: N802  (giong ten lop cua control_msgs)
            g = goc.Goal()
            g.trajectory.header.frame_id = f'cham:{k:.2f}'
            return g
    start = io.arm_q()
    print(f'Tay -> {label} (cham x{k:.2f})')
    io.FJT = _Shim()
    try:
        io._send(io.arm, base.ARM_JOINTS, io._traj(start, list(target), 3.0), 'arm_controller')
    finally:
        io.FJT = goc


def wrist_wait(io, fut):
    """Cho quy dao J5 da gui xong. Loi -> RuntimeError (giong _send)."""
    io.rclpy.spin_until_future_complete(io.node, fut)
    handle = fut.result()
    if handle is None or not handle.accepted:
        raise RuntimeError('wrist_controller tu choi quy dao')
    rf = handle.get_result_async()
    try:
        io.rclpy.spin_until_future_complete(io.node, rf)
    except KeyboardInterrupt:
        handle.cancel_goal_async()
        io.spin(0.3)
        raise
    res = rf.result().result
    if res.error_code != 0:
        raise RuntimeError(f'wrist_controller bao loi {res.error_code}: {res.error_string}')


OPT = {'cho_hut': 0.8,    # giay dung o CARRY_F cho camera kiem tra gap hut
       'kt_min': 0.0,     # 14/12: kiem tra cho dat sau HOME: cho it nhat chung nay giay ...
       'kt_mau': 3,       # ... va du chung nay mau, toi da check_s nhu cu. 17/12: 1.5 s / 20 → 0.8 s / 10 → 0 s / 3
                          # (--kt_dat): chi can XAC NHAN hop da nam o cho dat (trong 80 mm), khong can do chinh xac
                          # (mission 19:59: 20 mau mat 2.8 s, camera ~7 mau/s. 10 mau ~1.4 s, van lay trung binh)
       'mang': False,     # 16/12: gap xong giu hop, cho lenh dat (xem dau file, muc 7)
       'file': '',        # file lenh (--cho_file)
       'be_dat': '',      # be mac dinh cho lenh dat
       'pre_dat': 40.0,   # 17/12: do cao PRE cho dat da tinh (mm). Xem muc 11
       'nhac_cham': 1.4,  # 17/12: muc 12
       'dat_thang': False,  # 17/12: --pre_dat 0, ha thang CARRY_F -> PLACE
       'j1_bu': 0.0,      # --j1_bu da ap dung (do), 0: tat
       'nhac_tha': 40.0,  # 17/12: tha xong nhac ngan chung nay mm (tu do cao gap) roi ve HOME. 0: cach cu
       'thang_j5': 5.0,   # 17/12: |J5 o PLACE| <= chung nay do ...
       'thang_j1': 2.0,   # ... va J1 quet <= chung nay do thi ve thang HOME tu PLACE
       'cho_kep': 0.3,    # 18/12: muc 14, cho sau khi kep (truoc 1.0 s)
       'cho_nha': 0.2}    # 18/12: muc 14, cho sau khi nha (truoc 0.5 s)
ST = {}                   # chain, grip: plan_at ghi lai (m6_track tao trong cmd_run) de tinh lai cho dat
HOP_CAO = 0.040           # 18/12: chieu cao hop (m), moi tang cao them chung nay. Xem muc 13


def cho_file_lenh(path):
    """Ngu (khong spin ROS) toi khi file lenh xuat hien. Doc, xoa, tra ve noi dung."""
    while not os.path.exists(path):
        time.sleep(0.05)
    try:
        with open(path) as f:
            lenh = f.read().strip()
        os.remove(path)
    except OSError:
        lenh = ''
    return lenh


def cho_lenh_dat(io, m6, mq, cfg, tcfg, carry):
    """Tay dang giu hop o CARRY_F. Cho lenh dat, tinh IK cho dat moi. Tra ve (place, xy) hoac ('LOI', ghi chu)."""
    import json
    np = m6.np
    print(f'[gap_nhanh] DANG GIU HOP o CARRY_F, cho lenh dat ({OPT["file"]})')
    t0 = time.monotonic()
    lenh = cho_file_lenh(OPT['file'])
    print(f'[gap_nhanh] Nhan lenh sau {time.monotonic() - t0:.1f} s giu hop: {lenh}')
    if lenh == 'huy':
        print('[gap_nhanh] HUY: tay VAN GIU HOP o CARRY_F. Lay hop ra roi mo kep bang tay (console o)')
        sys.exit(0)
    try:
        c = json.loads(lenh)
        xy = np.array([float(c['x']), float(c['y'])])
        if 'h' in c:
            h, ten = float(c['h']), f'h {float(c["h"]) * 1000:.0f} mm'
        else:
            be = c.get('be') or OPT['be_dat']
            hs = m6.stand_heights(cfg)
            h, ten = (float(hs[be]), f'be {be}') if be else (float(tcfg['place']['stand_h_m']), 'be cho dat m6_track.yaml')
        tang = int(c.get('tang', 1))                      # 18/12: muc 13
        if not 1 <= tang <= 3:
            raise ValueError(f'tang {tang} ngoai 1..3')
        ST['tang_dat'] = tang
        if tang > 1:
            h += HOP_CAO * (tang - 1)
            ten += f' tang {tang}'
            # 23/12/2026: dock_cam do z hop duoi, lech bao nhieu thi bu (gioi han +-10 mm, dock_cam da cat)
            dz = max(-0.010, min(0.010, float(c.get('dz', 0.0))))
            if dz:
                h += dz
                ten += f' (bu {dz * 1000:+.1f} mm theo hop duoi)'
    except Exception as e:  # noqa: BLE001
        return 'LOI', f'lenh dat sai ({e})'
    # Xe chay lau, khong spin: cap nhat lai trang thai khop va STM32 truoc khi chay
    io.spin(0.3)
    if io.status is not None and io.status & m6.lv.ST_WATCHDOG:
        print('[gap_nhanh] STM32 bao WATCHDOG trong luc giu hop, bat lai dong co tai CARRY_F')
        io.recover_watchdog(carry)
    io.check_enabled()
    try:
        place = m6.plan_at(mq, ST['chain'], cfg, ST['grip'], xy, h, 0.0, ('PRE', 'PLACE'))
    except ValueError as e:
        return 'LOI', f'IK cho dat ({xy[0] * 1000:.0f}, {xy[1] * 1000:.0f}) mm loi: {e}'
    print(f'[gap_nhanh] Dat tai ({xy[0] * 1000:.0f}, {xy[1] * 1000:.0f}) mm tu J1, {ten} ({h * 1000:.0f} mm)')
    return place, xy


# ---------------- vong gap rut gon ----------------
def diem_nhac_ngan(place, cfg):
    """Diem cao hon diem gap OPT['nhac_tha'] mm, lay tren duong khop PLACE -> PRE dat (duong nhac cu)."""
    dz_pre = float(OPT['pre_dat'] if OPT['pre_dat'] is not None else cfg['pre_dz_mm'])
    dz0 = float(cfg['place_dz_mm']) - float(cfg['grasp_dz_mm'])        # PLACE cao hon GRASP chung nay mm
    if dz_pre - dz0 <= 1.0:
        return list(place['PRE'][:4]), dz_pre
    s = (OPT['nhac_tha'] - dz0) / (dz_pre - dz0)
    if s >= 1.0:
        return list(place['PRE'][:4]), dz_pre
    s = max(0.0, s)
    a, b = place['PLACE'][:4], place['PRE'][:4]
    return [x + s * (y - x) for x, y in zip(a, b)], dz0 + s * (dz_pre - dz0)


def ve_home_sau_tha(io, base, P, place, cfg):
    """Kep da mo o PLACE. Ve HOME thang hoac nhac ngan roi ve, J5 ve 0 song song (xem dau file, muc 10)."""
    if OPT['nhac_tha'] <= 0:
        io.move_arm(place['PRE'][:4], base.SPEED_SLOW, 'nhac len')
        io.move_wrist(0.0)
        io.move_arm(P['HOME'], label='HOME')
        return
    j1, h1 = math.degrees(place['PLACE'][0]), math.degrees(P['HOME'][0])
    j5 = math.degrees(place['PLACE'][4])
    quet = abs(j1 - h1) + (OPT['j1_bu'] if h1 < j1 - 0.05 else 0.0)
    t0 = time.monotonic()
    if OPT['thang_j5'] > 0 and abs(j5) <= OPT['thang_j5'] and quet <= OPT['thang_j1']:
        print(f'[gap_nhanh] Ve THANG HOME tu PLACE (J5 {j5:.1f} do, J1 quet {quet:.1f} do), J5 ve 0 song song')
    else:
        q, dz = diem_nhac_ngan(place, cfg)
        print(f'[gap_nhanh] Nhac {dz:.0f} mm roi ve HOME (J5 {j5:.1f} do, J1 quet {quet:.1f} do: '
              f'chua du dieu kien ve thang |J5| <= {OPT["thang_j5"]:.0f}, J1 <= {OPT["thang_j1"]:.0f})')
        io.move_arm(q, base.SPEED_SLOW, f'nhac {dz:.0f} mm')
    w = wrist_start(io, 0.0)
    io.move_arm(P['HOME'], label='HOME (J5 ve 0 song song)')
    wrist_wait(io, w)
    print(f'[gap_nhanh] Tha -> HOME {time.monotonic() - t0:.2f} s')


def make_run_cycle(m6):
    core = _make_run_cycle(m6)

    def run_cycle(*args, **kw):
        try:
            return core(*args, **kw)
        finally:
            ST['cho_lai'] = True            # --nhieu: lan goi detections_loop sau cho lenh moi
    return run_cycle


def _make_run_cycle(m6):
    base, detect, stand_heights = m6.base, m6.detect, m6.stand_heights
    np = m6.np

    def run_cycle(io, mq, cfg, tcfg, model, d, pick, place, grip_hold, last):
        """Nhu m6_track.run_cycle, doan gap rut gon (xem dau file). Tra ve (ket qua, vi tri sau dat, ghi chu)."""
        P = mq.POSES
        io.ensure_ready(P['HOME'])
        t0 = time.monotonic()
        # 1. J5 xoay trong luc J1..J4 toi PRE (PRE thap, xem plan_at ben duoi)
        w = wrist_start(io, pick['GRASP'][4])
        io.move_arm(pick['PRE'][:4], label=f'PRE thap tren hop (J1..J4, J1 {math.degrees(pick["PRE"][0]):.1f} do)')
        wrist_wait(io, w)
        if getattr(io, 'step', False):
            # 28/12: in them do cao mat be do duoc (d.h, m) truoc khi ha. Truoc: chi hoi Enter, khong in h.
            # Ly do: thu mo hinh moi (z doi ~8.6 mm), can so h voi be that truoc khi cho ngon ha xuong.
            h_mm = d.h * 1000 if getattr(d, 'h', None) is not None else float('nan')
            print(f'>>> DO CAO MAT BE DO DUOC: h = {h_mm:.1f} mm, tam hop x {d.center[0] * 1000:.1f} '
                  f'y {d.center[1] * 1000:.1f} mm. Neu h THAP hon be that > 3 mm: Ctrl+C (ngon se cham mat be).')
            input('>>> Tay dang o TREN hop (PRE thap). Nhin tu tren: 2 ngon phai om 2 ben hop, song song mat hop. '
                  'Enter de ha xuong, Ctrl+C de huy ...')
        io.move_arm(pick['GRASP'][:4], base.SPEED_SLOW, 'GRASP')
        t_gap = time.monotonic() - t0
        io.move_gripper(grip_hold, f'KEP ({cfg["grip_hold_us"]} us)')
        io.spin(OPT['cho_kep'])
        # 2. Nhac thang len CARRY_F, J5 giu goc gap toi khi hop da len cao
        carry = list(P['CARRY_F'])
        carry[0] = pick['PRE'][0]
        t1 = time.monotonic()
        move_arm_cham(io, base, carry, OPT['nhac_cham'], 'CARRY_F thang tu GRASP (giu hop)')   # 17/12: muc 12
        print(f'[gap_nhanh] HOME -> GRASP {t_gap:.2f} s (tinh ca Enter neu --step), '
              f'GRASP -> CARRY_F {time.monotonic() - t1:.2f} s')
        w = wrist_start(io, 0.0)
        stand_hs = stand_heights(cfg)
        end, near = time.monotonic() + OPT['cho_hut'], 0          # 14/12: 0.8 s thay hold_s 1.5 s (du ~12 khung anh)
        while time.monotonic() < end:
            io.spin(0.05)
            for _, mid, p, n in io.marker_poses([d.mid], last):
                dd = detect(model, tcfg, stand_hs, [(p, n)], False)
                if dd.center is not None and np.linalg.norm(dd.center - d.center) * 1000 < tcfg['carry_hut_mm']:
                    if ST.get('h_gap') is not None and abs(float(getattr(dd, 'h', 0.0)) - ST['h_gap']) > 0.02:
                        continue            # 18/12: gap tang >= 2, day la hop tang duoi (muc 13)
                    near += 1
        wrist_wait(io, w)
        # ---- tu day giong het m6_track.run_cycle ----
        if near >= 5:
            io.move_gripper(mq.GRIPPER_OPEN, 'MO')
            io.move_wrist(0.0)
            io.move_arm(P['HOME'], label='HOME')
            return 'HUT', None, 'van thay hop o cho gap khi tay o CARRY_F'
        dat_xy = None
        if OPT['mang']:
            place, dat_xy = cho_lenh_dat(io, m6, mq, cfg, tcfg, carry)
            if isinstance(place, str):
                print(f'[gap_nhanh] {dat_xy}. Tay VAN GIU HOP o CARRY_F')
                return 'LOI_DAT', None, dat_xy
        # 14/12: J5 xoay sang goc dat TRONG LUC tay chay toi PRE dat (hop dang o cao), khong dung o PRE cho xoay
        w = wrist_start(io, place['PLACE'][4])
        if OPT['dat_thang']:                              # 17/12: --pre_dat 0, ha thang tu CARRY_F
            io.move_arm(place['PLACE'][:4], base.SPEED_SLOW, 'PLACE thang tu CARRY_F (giu hop)')
            wrist_wait(io, w)
        else:
            io.move_arm(place['PRE'][:4], label=f'PRE cho dat {OPT["pre_dat"]:.0f} mm (J1..J4)')
            wrist_wait(io, w)
            io.move_arm(place['PLACE'][:4], base.SPEED_SLOW, 'PLACE')
        io.move_gripper(mq.GRIPPER_OPEN, 'MO')
        io.spin(OPT['cho_nha'])
        ve_home_sau_tha(io, base, P, place, cfg)          # 17/12: ve thang / nhac ngan, J5 song song
        target = dat_xy if dat_xy is not None else np.array(tcfg['place']['xy_m'], float)
        # 14/12/2026: m6_track goc cho du check_s (5 s) roi chi dung 20 mau cuoi. Nay: bo mau cu (luc tay con
        # che / dang chay), cho it nhat kt_min s cho tay het rung, du kt_mau mau thi dung. Toi da check_s nhu cu
        if OPT['kt_mau'] <= 0:                            # 17/12: --kt_dat 0, bo qua kiem tra bang camera
            return 'DA_DAT', None, 'bo qua kiem tra cho dat (--kt_dat 0)'
        tang_dat = ST.get('tang_dat', 1) if OPT['mang'] else ST.get('tang_gap', 1)
        if tang_dat > 1:                                  # 18/12: muc 14, m6 khong do duoc hop tang 2
            return 'DA_DAT', None, f'dat tang {tang_dat}, bo qua kiem tra cho dat (camera tay chua biet tang 2)'
        io.spin(0.05)
        list(io.marker_poses([d.mid], last))
        t_kt = time.monotonic()
        end, seen = t_kt + float(cfg['check_s']), []
        while time.monotonic() < end:
            io.spin(0.05)
            seen += [(p, n) for _, _, p, n in io.marker_poses([d.mid], last)]
            if len(seen) >= OPT['kt_mau'] and time.monotonic() - t_kt >= OPT['kt_min']:
                break
        print(f'[gap_nhanh] Kiem tra cho dat: {len(seen)} mau sau {time.monotonic() - t_kt:.1f} s')
        if len(seen) >= max(1, OPT['kt_mau']):
            dd = detect(model, tcfg, stand_hs, seen[-20:], True)
            if dd.center is not None and np.linalg.norm(dd.center - target) * 1000 < 80:
                err = float(np.linalg.norm(dd.center - target) * 1000)
                return ('OK' if err <= float(cfg['place_tol_mm']) else 'LECH'), dd.center, f'dat lech {err:.1f} mm'
        return 'DA_DAT', None, 'camera khong do duoc cho dat (ngoai tam nhin?)'

    return run_cycle


def make_plan_at(orig, pre_gap, pre_dat, stand_heights):
    def plan_at(mq, chain, cfg, grip, xy, h, yaw_off, keys):
        """Nhu m6_track.plan_at, doi do cao PRE: gap (co GRASP) -> pre_gap, dat (co PLACE) -> pre_dat."""
        ST['chain'], ST['grip'] = chain, grip            # 16/12: --mang tinh lai cho dat o tram tha
        if 'GRASP' in keys:
            ST['da_plan_gap'] = True                     # 23/12: tay da bat dau gap, khong dung lai toa do [C6]
        if 'PLACE' in keys and OPT['mang'] and OPT['be_dat'] and not ST.get('be_ok'):
            hs = stand_heights(cfg)
            if OPT['be_dat'] not in hs:          # bao loi ngay luc khoi dong, truoc khi gap
                sys.exit(f'[gap_nhanh] LOI: --be_dat {OPT["be_dat"]} khong co trong m6_levels.yaml (co: {list(hs)})')
            ST['be_ok'] = True
            print(f'[gap_nhanh] Be dat {OPT["be_dat"]}: {hs[OPT["be_dat"]] * 1000:.0f} mm')
        if 'GRASP' in keys and ST.get('h_gap') is not None and abs(h - ST['h_gap']) > 1e-4:
            print(f'[gap_nhanh] Gap hop tang {ST["tang_gap"]}: do cao {h * 1000:.0f} -> {ST["h_gap"] * 1000:.0f} mm')
            h = ST['h_gap']                # 18/12: muc 13
        pre = pre_gap if 'GRASP' in keys else (pre_dat if 'PLACE' in keys else None)
        if pre is not None and 'PRE' in keys:
            cfg = dict(cfg)
            cfg['pre_dz_mm'] = float(pre)
        return orig(mq, chain, cfg, grip, xy, h, yaw_off, keys)
    return plan_at


DETECTION_ARGS = ['mid', 'p_cam', 'level', 'h', 'center', 'face', 'grip', 'yaw_std_deg', 'note', 'depth_m']


def detection_from_c6(m6, tcfg, cfg, hop, be):
    """Tao Detection cua m6_track tu toa do [C6] cua dock_cam (cung mo hinh hieu chuan A, cung box_pose).
    Goc xoay loc nhu m6_track.detect: rung qua yaw_std_max_deg thi coi 0, nho hon yaw_deadband_deg thi kep 0."""
    np = m6.np
    hs = m6.stand_heights(cfg)
    if not hs:
        raise ValueError('m6_levels.yaml khong co be nao co stand_h_m')
    level = be if be in hs else min(hs, key=hs.get)        # mac dinh: be thap nhat
    face = math.radians(float(hop['xoay_deg']))
    std = float(hop.get('xoay_std', 0.0))
    note = 'toa do tu [C6] dock_vision'
    if std > tcfg['yaw_std_max_deg']:
        face, note = 0.0, note + f', goc xoay rung {std:.1f} do, coi nhu 0'
    grip = m6.wrap_period(face, math.pi / 2 if tcfg['box_square'] else math.pi)
    if abs(math.degrees(grip)) < tcfg['yaw_deadband_deg']:
        grip = 0.0
    tang = int(hop.get('tang', 1))                        # 18/12: muc 13
    if not 1 <= tang <= 3:
        raise ValueError(f'tang {tang} ngoai 1..3')
    if 'h' in hop:
        # 24/12/2026: dock_cam giao do cao tuyet doi (mat be tram + 40 mm moi tang), be nao cung gap dung
        h = float(hop['h'])
        ST['h_gap'], ST['tang_gap'] = h, tang
        note += f', tang {tang} (gap o {h * 1000:.0f} mm, theo be tram)'
    else:
        h = float(hs[level]) + HOP_CAO * (tang - 1)
        ST['h_gap'], ST['tang_gap'] = (h, tang) if tang > 1 else (None, 1)
        if tang > 1:
            note += f', tang {tang} (gap o {h * 1000:.0f} mm)'
    d = m6.Detection(int(hop['id']), np.zeros(3), level, h, np.array([float(hop['x']), float(hop['y'])]),
                     face, grip, std, note, tcfg['box_depth_mm'] / 1000.0)
    d.mid = int(hop['id'])
    return d


def make_detections_loop(m6, orig, path, be, dung_c6=True):
    """Lan goi dau: bao SAN SANG roi cho file lenh (dock_cam tao khi xe da dung truoc hop). Van spin ROS.
    File co toa do [C6] (JSON) thi dung luon, khong doc camera (14/12/2026). File chi 'go' thi do nhu cu."""
    st = {'cho': True, 'c6': None, 'c6_cu': None}

    def detections_loop(io, model, tcfg, cfg, ids, last, buf, use_yaw, excl=None):
        if ST.pop('cho_lai', False):
            st['cho'], st['c6'], st['c6_cu'] = True, None, None   # --nhieu: xong 1 hop, cho lenh gap moi
            tcfg['select_wait_s'] = st.setdefault('select_wait_goc', tcfg['select_wait_s'])
        st.setdefault('select_wait_goc', tcfg['select_wait_s'])
        if st['c6'] is not None:
            d, st['c6'] = st['c6'], None            # chi dung 1 lan (--loop: vong sau do bang camera)
            return [d]
        # 23/12/2026 (xe that, hop thu 2): tay cho lenh 121.7 s o HOME, STM32 bao WATCHDOG. m6_track bat lai dong
        # co (1.2 s) roi bo lan chon hop, goi lai ham nay: truoc day roi vao nhanh do bang camera, cho "chua co hop
        # dung yen trong vung" 15 s (gap mat 28.7 s thay vi 12.5 s). Nay: goi lai trong 30 s ma tay chua plan GRASP
        # thi dung lai toa do [C6] vua giao (hop khong doi cho), chi 1 lan
        c6_cu = st['c6_cu']
        if c6_cu is not None and not st['cho'] and not ST.get('da_plan_gap') and time.monotonic() - c6_cu[1] < 30.0:
            st['c6_cu'] = None
            tcfg['select_wait_s'] = 0.0
            print('[gap_nhanh] Goi lai truoc khi tay chay (vd vua bat lai dong co sau WATCHDOG): '
                  'dung lai toa do [C6], khong do lai')
            return [c6_cu[0]]
        if st['cho']:
            print(f'[gap_nhanh] SAN SANG, cho lenh gap ({path})')
            t0 = time.monotonic()
            # 14/12/2026 (vmstat xe that): luc dock 3 nhan 0-2 gan het CPU (id 10-15 %). Truoc day vong cho nay
            # spin ROS lien tuc (giai ma /tf, joint_states bang Python) suot luc xe dock. Nay chi ngu, khong spin:
            # khong ton CPU. Nhan lenh xong spin 0.1 s cho cap nhat lai roi moi chay
            lenh = cho_file_lenh(path)
            io.spin(0.1)
            list(io.marker_poses(ids, last))         # bo mau cu
            if lenh == 'huy':
                print('[gap_nhanh] Huy (dock khong dat), tay van o HOME')
                sys.exit(0)
            st['cho'] = False
            buf.clear()
            ST['h_gap'], ST['tang_gap'] = None, 1       # 18/12: lenh moi, detection_from_c6 dat lai neu co tang
            print(f'[gap_nhanh] Nhan lenh gap sau {time.monotonic() - t0:.1f} s cho')
            if lenh.startswith('{') and dung_c6:
                try:
                    import json
                    d = detection_from_c6(m6, tcfg, cfg, json.loads(lenh), be)
                except Exception as e:  # noqa: BLE001
                    print(f'[gap_nhanh] Khong dung duoc toa do [C6] ({e}), do lai bang camera')
                else:
                    tcfg['select_wait_s'] = 0.0      # hop da chon o [C3], khong cho them
                    print(f'[gap_nhanh] Dung toa do [C6], khong do lai: {d.text()}')
                    st['c6_cu'], ST['da_plan_gap'] = (d, time.monotonic()), False
                    return [d]
        return orig(io, model, tcfg, cfg, ids, last, buf, use_yaw, excl)
    return detections_loop


def main():
    ap = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    ap.add_argument('--m6_dir', default=M6_DIR, help='thu muc chua m6_track.py')
    ap.add_argument('--pre_gap', type=float, default=40.0, help='PRE gap cao hon diem gap (mm). m6_levels.yaml: 85')
    ap.add_argument('--pre_dat', type=float, default=40.0,
                    help='PRE dat cao hon diem gap (mm), mac dinh 40. 0: ha thang tu CARRY_F xuong PLACE')
    ap.add_argument('--goc', action='store_true', help='chay m6_track goc, khong thay gi (de so sanh)')
    ap.add_argument('--cho_hut', type=float, default=0.8,
                    help='giay dung o CARRY_F cho camera kiem tra gap hut (m6_levels.yaml hold_s 1.5)')
    ap.add_argument('--cho_file', default='',
                    help='(dock_cam tu dung) nap xong, mo kep, HOME roi CHO file nay xuat hien moi detect hop')
    ap.add_argument('--be', default='', help='(--cho_file, toa do [C6]) ten be trong m6_levels.yaml. Mac dinh: be thap nhat')
    ap.add_argument('--mang', action='store_true',
                    help='(--cho_file) gap xong GIU HOP o CARRY_F, cho lenh dat trong cung file (mang sang tram tha)')
    ap.add_argument('--be_dat', default='', help='(--mang) be mac dinh khi dat, ten trong m6_levels.yaml (vd cao)')
    ap.add_argument('--nhieu', action='store_true',
                    help='(--cho_file) song suot mission: xong moi hop quay lai cho lenh moi (m6_track --loop)')
    ap.add_argument('--j1_bu', type=float, default=0.0,
                    help='J1 luon toi dich tu phia goc tang, di lo chung nay do khi phai di xuong (khu ro). 0: tat')
    ap.add_argument('--nhac_tha', type=float, default=40.0,
                    help='tha hop xong nhac ngan chung nay mm (tu do cao gap) roi ve HOME, J5 song song. 0: cach cu')
    ap.add_argument('--thang_j5', type=float, default=5.0,
                    help='|J5 o PLACE| <= chung nay do (va J1 quet <= --thang_j1) thi ve THANG HOME. 0: khong ve thang')
    ap.add_argument('--thang_j1', type=float, default=2.0, help='J1 quet toi da (do) de ve thang HOME')
    ap.add_argument('--nhac_cham', type=float, default=1.4,
                    help='doan nhac hop GRASP -> CARRY_F cham bao nhieu lan (1.0 = tat, toi da 2.5). Xem muc 12')
    ap.add_argument('--kt_dat', type=int, default=3,
                    help='so mau camera xac nhan hop da dat (mac dinh 3, ~0.5 s). 0: bo qua kiem tra')
    ap.add_argument('--t_kep', type=float, default=0.3,
                    help='thoi gian quy dao kep / nha (s). m6 goc 1.5. Xem muc 14')
    ap.add_argument('--cho_kep', type=float, default=0.3, help='cho sau khi kep (s), truoc 1.0')
    ap.add_argument('--cho_nha', type=float, default=0.2, help='cho sau khi nha (s), truoc 0.5')
    ap.add_argument('--bo_be', action='store_true',
                    help='(run, watch) bo nhan dang be: nhan hop o moi do cao trong --h_min..--h_max. Xem muc 15')
    # 26/12/2026: 150 -> 100 va 205 -> 230 mm (= gioi han cung 100 .. 230), khoi go --h_min 100 --h_max 230 moi lan
    ap.add_argument('--h_min', type=float, default=100.0, help='(--bo_be) do cao thap nhat (mm), nhu dock_cam')
    ap.add_argument('--h_max', type=float, default=230.0, help='(--bo_be) do cao cao nhat (mm), nhu dock_cam')
    ap.add_argument('--gap_help', action='store_true', help='in huong dan gap_nhanh')
    mine, rest = ap.parse_known_args()
    if mine.gap_help:
        print(__doc__)
        return
    if not 25.0 <= mine.pre_gap <= 120.0 or (mine.pre_dat != 0 and not 25.0 <= mine.pre_dat <= 120.0):
        sys.exit('--pre_gap / --pre_dat phai trong 25..120 mm (duoi 25 mm dau ngon mo cham dinh hop 40 mm). '
                 '--pre_dat 0: ha thang')
    dat_thang = mine.pre_dat == 0
    if dat_thang:                          # PRE cho dat chi de nhac len sau khi tha
        mine.pre_dat = mine.nhac_tha if mine.nhac_tha > 0 else 40.0
    if mine.mang and not mine.cho_file:
        sys.exit('--mang can --cho_file (dock_cam / mission tu dat)')
    if mine.nhieu and not mine.cho_file:
        sys.exit('--nhieu can --cho_file (mission tu dat)')
    if mine.mang and '--loop' in rest and not mine.nhieu:
        sys.exit('--mang khong dung voi --loop (dung --nhieu)')
    if mine.nhieu and '--loop' not in rest:
        rest = rest + ['--loop']
    if mine.nhac_tha != 0 and not 25.0 <= mine.nhac_tha <= 120.0:
        sys.exit('--nhac_tha phai trong 25..120 mm (hoac 0: cach cu)')
    if not 0.0 <= mine.thang_j5 <= 8.0 or not 0.0 <= mine.thang_j1 <= 3.0:
        sys.exit('--thang_j5 trong 0..8 do, --thang_j1 trong 0..3 do (ngon mo chi hon hop 7-10 mm moi ben)')
    if not 1.0 <= mine.nhac_cham <= 2.5:
        sys.exit('--nhac_cham phai trong 1.0 .. 2.5')
    OPT['nhac_cham'] = mine.nhac_cham
    if not 0 <= mine.kt_dat <= 20:
        sys.exit('--kt_dat phai trong 0..20 (0 = bo qua kiem tra cho dat)')
    OPT['kt_mau'] = mine.kt_dat
    if not 0.2 <= mine.t_kep <= 2.0 or not 0.0 <= mine.cho_kep <= 2.0 or not 0.0 <= mine.cho_nha <= 2.0:
        sys.exit('--t_kep trong 0.2..2 s, --cho_kep / --cho_nha trong 0..2 s')
    OPT.update(cho_kep=mine.cho_kep, cho_nha=mine.cho_nha)
    OPT.update(mang=mine.mang, file=mine.cho_file, be_dat=mine.be_dat, pre_dat=mine.pre_dat, dat_thang=dat_thang,
               nhac_tha=mine.nhac_tha, thang_j5=mine.thang_j5, thang_j1=mine.thang_j1)
    m6, path = load_m6(mine.m6_dir)
    if mine.goc:
        print(f'[gap_nhanh] --goc: chay {path} nguyen ban')
    elif mine.j1_bu > 0:
        if not 0.5 <= mine.j1_bu <= 5.0:
            sys.exit('--j1_bu phai trong 0.5..5 do (hoac 0 de tat)')
        patch_j1_mot_phia(m6.base, mine.j1_bu)
        OPT['j1_bu'] = mine.j1_bu
        print(f'[gap_nhanh] J1 toi dich tu phia goc tang, di lo {mine.j1_bu:.1f} do khi phai di xuong (khu ro J1)')
    if mine.goc:
        pass
    elif 'run' in rest or 'watch' in rest:
        OPT['cho_hut'] = max(0.4, mine.cho_hut)
        if mine.t_kep != 1.5:
            patch_kep_nhanh(m6.base, mine.t_kep)
        m6.run_cycle = make_run_cycle(m6)
        if mine.bo_be:
            if not 100.0 <= mine.h_min < mine.h_max <= 230.0:
                sys.exit('--h_min < --h_max, trong 100..230 mm')
            if m6.load_tcfg(os.path.join(os.path.dirname(path), 'm6_track.yaml'))['model'].get('use') != 'A':
                sys.exit('--bo_be chi dung voi mo hinh A (m6_track.yaml model.use)')
            patch_bo_be(m6, mine.h_min / 1000.0, mine.h_max / 1000.0)
            print(f'[gap_nhanh] BO NHAN DANG BE: nhan hop co z {mine.h_min:.0f} .. {mine.h_max:.0f} mm, gap o z do duoc')
        m6.plan_at = make_plan_at(m6.plan_at, mine.pre_gap, mine.pre_dat, m6.stand_heights)
        if mine.cho_file:
            fn = getattr(m6, 'detections_loop', None)
            if fn is None or list(inspect.signature(fn).parameters) != DETECT_ARGS:
                # Khong boc duoc thi KHONG chay: tay se gap ngay trong luc xe con dang dock
                sys.exit('[gap_nhanh] LOI: m6_track.detections_loop khac ban da kiem tra (14/12/2026), '
                         'khong dung duoc --cho_file. Chay dock_cam voi --tay_muon')
            det = getattr(m6, 'Detection', None)
            dung_c6 = det is not None and list(inspect.signature(det.__init__).parameters)[1:] == DETECTION_ARGS
            if not dung_c6:
                print('[gap_nhanh] Canh bao: m6_track.Detection khac ban da kiem tra, se do lai bang camera')
            m6.detections_loop = make_detections_loop(m6, m6.detections_loop, mine.cho_file, mine.be, dung_c6)
        print(f'[gap_nhanh] {path}: PRE gap {mine.pre_gap:.0f} mm, '
              + ('dat: ha thang tu CARRY_F, ' if dat_thang else f'PRE dat {mine.pre_dat:.0f} mm, ')
              + 'J5 xoay song song, nhac thang GRASP -> CARRY_F, '
              + ('tha xong cach cu' if mine.nhac_tha == 0 else
                 f'tha xong ve thang HOME (|J5| <= {mine.thang_j5:.0f}, J1 <= {mine.thang_j1:.0f} do) '
                 f'hoac nhac {mine.nhac_tha:.0f} mm'))
    m6.main(rest)


if __name__ == '__main__':
    main()
