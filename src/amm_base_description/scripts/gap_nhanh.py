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
     J5 ve 0 o CARRY_F, chay song song voi luc cho kiem tra gap hut (hold_s).
Doan dat giu nguyen m6_track. Muon ha PRE cho dat: --pre_dat 40 (mac dinh dung so trong m6_levels.yaml).

DUONG CONG (14/12/2026, mac dinh bat, tat bang --khong_noi): 3 cho tay di qua diem tren hop ma KHONG dung:
  a. HOME -> PRE gap -> GRASP          (khong ap dung khi --step: van dung o PRE de nhin)
  b. CARRY_F -> PRE dat -> PLACE       (J5 xoay ngay luc bat dau, xong truoc khi hop xuong thap)
  c. PLACE -> nhac len -> HOME         (J5 ve 0 sau khi toi HOME, song song luc camera kiem tra cho dat)
  STM32 chay quy dao luon (CMD_PATH): doan thang khong gian khop noi bang parabol, duong cat goc o diem tren hop.
  Truoc khi gui, kiem tra bang FK: khi dau kep con cach diem gap / dat qua 3 mm theo phuong ngang thi TCP phai
  cao hon diem do it nhat --an_toan_gap mm (37: dau ngon dang mo cao hon dinh hop 40 mm khoang 10 mm) hoac
  --an_toan_dat mm (50: day hop dang cam cao hon hop ben canh cung co 10 mm). Tu thu do cao diem luon tu thap
  len cao, chon cai nhanh nhat dat yeu cau. Khong cai nao dat thi chay kieu cu (dung o PRE).
  Can firmware co CMD_PATH (14/12/2026) va arm_fast_proxy moi. Firmware cu: proxy tu chuyen sang cach cu.
Lenh calib-* khong bi anh huong (chi doi PRE cho run va watch).

Cach dung (tham so rieng dat TRUOC lenh con):
  python3 ~/ros2_ws/src/amm_base_description/scripts/gap_nhanh.py run --step --tai-cho
  python3 ~/ros2_ws/src/amm_base_description/scripts/gap_nhanh.py --pre_gap 45 run --tai-cho
  python3 ~/ros2_ws/src/amm_base_description/scripts/gap_nhanh.py --goc run --tai-cho     (vong goc, de so sanh)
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


# ---------------- duong cong (14/12/2026) ----------------
CTX = {}          # lan goi plan_at gan nhat cho gap ('GRASP') va dat ('PLACE'): tham so de tinh lai PRE o do cao khac
OPT = {'noi': True, 'an_toan_gap': 37.0, 'an_toan_dat': 50.0}
PRE_GAP = [40.0]
LIM = {}          # vmax_dps, amax_dps2 lay tu arm_fast_proxy (phai giong het de duong kiem tra = duong chay)


def proxy_limits(io):
    """Doc vmax_dps, amax_dps2 cua arm_fast_proxy. Khong doc duoc -> None (tat duong cong)."""
    if LIM:
        return LIM['v'], LIM['a']
    try:
        from rcl_interfaces.srv import GetParameters
        cli = io.node.create_client(GetParameters, '/arm_fast_proxy/get_parameters')
        if not cli.wait_for_service(timeout_sec=3.0):
            print('[gap_nhanh] khong thay /arm_fast_proxy: tat duong cong')
            return None
        req = GetParameters.Request()
        req.names = ['vmax_dps', 'amax_dps2']
        fut = cli.call_async(req)
        io.rclpy.spin_until_future_complete(io.node, fut, timeout_sec=3.0)
        r = fut.result()
        v, a = list(r.values[0].double_array_value), list(r.values[1].double_array_value)
        if len(v) != 4 or len(a) != 4:
            return None
        LIM['v'], LIM['a'] = v, a
        print(f'[gap_nhanh] duong cong dung gioi han proxy: toc do {v}, gia toc {a}')
        return v, a
    except Exception as e:  # noqa: BLE001
        print(f'[gap_nhanh] khong doc duoc gioi han proxy ({e}): tat duong cong')
        return None


def check_path(m6, chain, mq, start4, pts4, lim, ref_tcp, h_safe_m, tol_m=0.003):
    """Kiem tra duong cong start -> pts. Tra ve (dat?, tong thoi gian s, luc bat dau xuong thap s, thap nhat mm)."""
    import arm_fast_proxy as afp
    np = m6.np
    qs = [[math.degrees(x) for x in start4]] + [[math.degrees(x) for x in p] for p in pts4]
    T, b = afp.path_plan(qs, lim[0], lim[1])
    pdeg, tot = afp.path_make(qs, T, b)
    names = mq.IK_JOINTS
    t, t_low, worst = 0.0, None, 1e9
    while t <= tot + 1e-9:
        q = [math.radians(x) for x in pdeg(t)] + [0.0]
        tcp = chain.fk(dict(zip(names, q)))[:3, 3]
        horiz = float(np.linalg.norm(tcp[:2] - ref_tcp[:2]))
        dz = float(tcp[2] - ref_tcp[2])
        if dz < h_safe_m and t_low is None:
            t_low = t
        if horiz > tol_m:
            worst = min(worst, dz)
            if dz < h_safe_m - 1e-4:
                return False, tot, t_low, worst * 1000.0
        t += 0.02
    return True, tot, (t_low if t_low is not None else tot), worst * 1000.0


def tim_duong(m6, io, kind, start4, end4, h_safe_mm, cands, before_end):
    """Thu cac do cao diem luon (mm tren diem gap / dat). before_end=True: start -> PRE -> end (gap, dat).
    False: start -> PRE -> end voi PRE tren start (nhac sau khi tha). Tra ve (via4, tot, t_low) hoac None."""
    if not OPT['noi'] or kind not in CTX:
        return None
    lim = proxy_limits(io)
    if lim is None:
        return None
    c = CTX[kind]
    mq, chain, cfg, grip, xy, h, yaw = c['args']
    names = mq.IK_JOINTS
    ref_q = (end4 if before_end else start4)
    ref_tcp = chain.fk(dict(zip(names, list(ref_q) + [0.0])))[:3, 3]
    best = None
    for hmm in cands:
        cfg2 = dict(cfg)
        cfg2['pre_dz_mm'] = float(hmm)
        try:
            res = c['orig'](mq, chain, cfg2, grip, xy, h, yaw, c['keys'])
        except Exception:  # noqa: BLE001
            continue
        via = list(res['PRE'][:4])
        ok, tot, t_low, worst = check_path(m6, chain, mq, start4, [via, end4], lim, ref_tcp, h_safe_mm / 1000.0)
        if ok and (best is None or tot < best[1] - 1e-6):
            best = (via, tot, t_low, hmm)
    if best is None:
        print(f'[gap_nhanh] {kind}: khong co do cao luon nao dat khe {h_safe_mm:.0f} mm, chay kieu cu')
        return None
    print(f'[gap_nhanh] {kind}: luon qua diem cao {best[3]:.0f} mm, du kien {best[1]:.2f} s')
    return best


def send_path(io, m6, pts4, label):
    """Goal danh dau 'noi_doan' cho arm_fast_proxy: di qua cac diem, chi dung o diem cuoi."""
    from builtin_interfaces.msg import Duration
    from trajectory_msgs.msg import JointTrajectoryPoint
    goal = io.FJT.Goal()
    goal.trajectory.header.frame_id = 'noi_doan'
    goal.trajectory.joint_names = list(m6.base.ARM_JOINTS)
    t = 0.0
    for p in pts4:
        t += 6.0                                   # chi dung khi proxy phai chuyen cach cu (firmware cu)
        pt = JointTrajectoryPoint()
        pt.positions = list(p)
        pt.time_from_start = Duration(sec=int(t), nanosec=0)
        goal.trajectory.points.append(pt)
    print(f'Tay -> {label} (duong cong)')
    if not io.arm.wait_for_server(timeout_sec=10.0):
        raise RuntimeError('Khong thay action cua arm_controller')
    fut = io.arm.send_goal_async(goal)
    io.rclpy.spin_until_future_complete(io.node, fut)
    handle = fut.result()
    if handle is None or not handle.accepted:
        raise RuntimeError('arm_controller tu choi duong cong')
    rf = handle.get_result_async()
    try:
        io.rclpy.spin_until_future_complete(io.node, rf)
    except KeyboardInterrupt:
        handle.cancel_goal_async()
        io.spin(0.3)
        raise
    res = rf.result().result
    if res.error_code != 0:
        raise RuntimeError(f'arm_controller bao loi {res.error_code}: {res.error_string}')


def wrist_dur(io, q):
    io.spin(0.05)
    return max(0.5, 1.5 * abs(q - io.joint.get('JOINT_5', 0.0)) / 1.5)


# ---------------- vong gap rut gon ----------------
def make_run_cycle(m6):
    base, detect, stand_heights = m6.base, m6.detect, m6.stand_heights
    np = m6.np

    def run_cycle(io, mq, cfg, tcfg, model, d, pick, place, grip_hold, last):
        """Nhu m6_track.run_cycle, doan gap rut gon (xem dau file). Tra ve (ket qua, vi tri sau dat, ghi chu)."""
        P = mq.POSES
        io.ensure_ready(P['HOME'])
        t0 = time.monotonic()
        # 1. J5 xoay trong luc J1..J4 toi PRE (PRE thap, xem plan_at ben duoi)
        step = getattr(io, 'step', False)
        hgap = OPT['an_toan_gap']
        duong = None if step else tim_duong(m6, io, 'GRASP', io.arm_q(), list(pick['GRASP'][:4]), hgap,
                                            [max(PRE_GAP[0], hgap + 3) + 10 * k for k in range(6)], True)
        if duong:
            via, tot, t_low, _ = duong
            dw = wrist_dur(io, pick['GRASP'][4])
            w = wrist_start(io, pick['GRASP'][4])
            if dw + 0.4 > t_low:                  # J5 phai xong truoc khi ngon xuong thap ngang hop
                wrist_wait(io, w)
                w = None
            send_path(io, m6, [via, list(pick['GRASP'][:4])], 'HOME -> tren hop -> GRASP')
            if w is not None:
                wrist_wait(io, w)
        else:
            w = wrist_start(io, pick['GRASP'][4])
            io.move_arm(pick['PRE'][:4], label=f'PRE thap tren hop (J1..J4, J1 {math.degrees(pick["PRE"][0]):.1f} do)')
            wrist_wait(io, w)
            if step:
                input('>>> Tay dang o TREN hop (PRE thap). Nhin tu tren: 2 ngon phai om 2 ben hop, song song mat hop. '
                      'Enter de ha xuong, Ctrl+C de huy ...')
            io.move_arm(pick['GRASP'][:4], base.SPEED_SLOW, 'GRASP')
        t_gap = time.monotonic() - t0
        io.move_gripper(grip_hold, f'KEP ({cfg["grip_hold_us"]} us)')
        io.spin(1.0)
        # 2. Nhac thang len CARRY_F, J5 giu goc gap toi khi hop da len cao
        carry = list(P['CARRY_F'])
        carry[0] = pick['PRE'][0]
        t1 = time.monotonic()
        io.move_arm(carry, base.SPEED_SLOW, 'CARRY_F thang tu GRASP (giu hop)')
        print(f'[gap_nhanh] HOME -> GRASP {t_gap:.2f} s (tinh ca Enter neu --step), '
              f'GRASP -> CARRY_F {time.monotonic() - t1:.2f} s')
        w = wrist_start(io, 0.0)
        stand_hs = stand_heights(cfg)
        end, near = time.monotonic() + float(cfg['hold_s']), 0
        while time.monotonic() < end:
            io.spin(0.05)
            for _, mid, p, n in io.marker_poses([d.mid], last):
                dd = detect(model, tcfg, stand_hs, [(p, n)], False)
                if dd.center is not None and np.linalg.norm(dd.center - d.center) * 1000 < tcfg['carry_hut_mm']:
                    near += 1
        wrist_wait(io, w)
        # ---- tu day giong het m6_track.run_cycle ----
        if near >= 5:
            io.move_gripper(mq.GRIPPER_OPEN, 'MO')
            io.move_wrist(0.0)
            io.move_arm(P['HOME'], label='HOME')
            return 'HUT', None, 'van thay hop o cho gap khi tay o CARRY_F'
        # b. CARRY_F -> PRE dat -> PLACE (duong cong neu dat khe hop dang cam)
        hdat = OPT['an_toan_dat']
        pre_dat_now = CTX.get('PLACE', {}).get('pre', 85.0) or 85.0
        duong = tim_duong(m6, io, 'PLACE', io.arm_q(), list(place['PLACE'][:4]), hdat,
                          [max(hdat + 5, 50.0) + 10 * k for k in range(5)] + [float(pre_dat_now)], True)
        t2 = time.monotonic()
        if duong:
            via, tot, t_low, _ = duong
            dw = wrist_dur(io, place['PLACE'][4])
            w = wrist_start(io, place['PLACE'][4])
            if dw + 0.4 > t_low:
                wrist_wait(io, w)
                w = None
            send_path(io, m6, [via, list(place['PLACE'][:4])], 'CARRY_F -> tren cho dat -> PLACE')
            if w is not None:
                wrist_wait(io, w)
        else:
            io.move_arm(place['PRE'][:4], label='PRE cho dat (J1..J4)')
            io.move_wrist(place['PLACE'][4])
            io.move_arm(place['PLACE'][:4], base.SPEED_SLOW, 'PLACE')
        t_dat = time.monotonic() - t2
        io.move_gripper(mq.GRIPPER_OPEN, 'MO')
        io.spin(0.5)
        # c. PLACE -> nhac len -> HOME (duong cong neu dat khe ngon mo voi hop vua dat)
        t3 = time.monotonic()
        duong = tim_duong(m6, io, 'PLACE', list(place['PLACE'][:4]), list(P['HOME']), hgap,
                          [max(hgap + 3, 40.0) + 10 * k for k in range(6)], False)
        w = None
        if duong:
            send_path(io, m6, [duong[0], list(P['HOME'])], 'PLACE -> nhac len -> HOME')
            w = wrist_start(io, 0.0)              # ve 0 trong luc camera kiem tra cho dat
        else:
            io.move_arm(place['PRE'][:4], base.SPEED_SLOW, 'nhac len')
            io.move_wrist(0.0)
            io.move_arm(P['HOME'], label='HOME')
        print(f'[gap_nhanh] CARRY_F -> PLACE {t_dat:.2f} s, PLACE -> HOME {time.monotonic() - t3:.2f} s')
        target = np.array(tcfg['place']['xy_m'], float)
        end, seen = time.monotonic() + float(cfg['check_s']), []
        while time.monotonic() < end:
            io.spin(0.05)
            seen += [(p, n) for _, _, p, n in io.marker_poses([d.mid], last)]
        if w is not None:
            wrist_wait(io, w)
        if len(seen) >= 5:
            dd = detect(model, tcfg, stand_hs, seen[-20:], True)
            if dd.center is not None and np.linalg.norm(dd.center - target) * 1000 < 80:
                err = float(np.linalg.norm(dd.center - target) * 1000)
                return ('OK' if err <= float(cfg['place_tol_mm']) else 'LECH'), dd.center, f'dat lech {err:.1f} mm'
        return 'DA_DAT', None, 'camera khong do duoc cho dat (ngoai tam nhin?)'

    return run_cycle


def make_plan_at(orig, pre_gap, pre_dat):
    def plan_at(mq, chain, cfg, grip, xy, h, yaw_off, keys):
        """Nhu m6_track.plan_at, doi do cao PRE: gap (co GRASP) -> pre_gap, dat (co PLACE) -> pre_dat."""
        pre = pre_gap if 'GRASP' in keys else (pre_dat if 'PLACE' in keys else None)
        cfg0 = cfg
        if pre is not None and 'PRE' in keys:
            cfg = dict(cfg)
            cfg['pre_dz_mm'] = float(pre)
        res = orig(mq, chain, cfg, grip, xy, h, yaw_off, keys)
        kind = 'GRASP' if 'GRASP' in keys else ('PLACE' if 'PLACE' in keys else None)
        if kind and 'PRE' in keys:                 # ngu canh cho duong cong (tinh lai PRE o do cao khac)
            CTX[kind] = {'args': (mq, chain, cfg0, grip, xy, h, yaw_off), 'keys': keys, 'orig': orig,
                         'pre': float(cfg['pre_dz_mm'])}
        return res
    return plan_at


def main():
    ap = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    ap.add_argument('--m6_dir', default=M6_DIR, help='thu muc chua m6_track.py')
    ap.add_argument('--pre_gap', type=float, default=40.0, help='PRE gap cao hon diem gap (mm). m6_levels.yaml: 85')
    ap.add_argument('--pre_dat', type=float, default=None, help='PRE dat (mm). Mac dinh: so trong m6_levels.yaml')
    ap.add_argument('--goc', action='store_true', help='chay m6_track goc, khong thay gi (de so sanh)')
    ap.add_argument('--khong_noi', action='store_true', help='tat duong cong, dung o moi PRE nhu truoc 14/12')
    ap.add_argument('--an_toan_gap', type=float, default=37.0,
                    help='mm: TCP cao hon diem gap / dat khi con di ngang (ngon mo, hop cao 40 mm)')
    ap.add_argument('--an_toan_dat', type=float, default=50.0,
                    help='mm: TCP cao hon diem dat khi con di ngang luc cam hop (hop 40 mm + 10)')
    ap.add_argument('--gap_help', action='store_true', help='in huong dan gap_nhanh')
    mine, rest = ap.parse_known_args()
    if mine.gap_help:
        print(__doc__)
        return
    if not 25.0 <= mine.pre_gap <= 120.0 or (mine.pre_dat is not None and not 25.0 <= mine.pre_dat <= 120.0):
        sys.exit('--pre_gap / --pre_dat phai trong 25..120 mm (duoi 25 mm dau ngon mo cham dinh hop 40 mm)')
    m6, path = load_m6(mine.m6_dir)
    if mine.goc:
        print(f'[gap_nhanh] --goc: chay {path} nguyen ban')
    elif 'run' in rest or 'watch' in rest:
        OPT.update(noi=not mine.khong_noi, an_toan_gap=mine.an_toan_gap, an_toan_dat=mine.an_toan_dat)
        PRE_GAP[0] = mine.pre_gap
        m6.run_cycle = make_run_cycle(m6)
        m6.plan_at = make_plan_at(m6.plan_at, mine.pre_gap, mine.pre_dat)
        print(f'[gap_nhanh] {path}: PRE gap {mine.pre_gap:.0f} mm, '
              f'PRE dat {"theo m6_levels.yaml" if mine.pre_dat is None else f"{mine.pre_dat:.0f} mm"}, '
              'J5 xoay song song, nhac thang GRASP -> CARRY_F, '
              + ('duong cong o 3 cho' if not mine.khong_noi else 'KHONG duong cong'))
    m6.main(rest)


if __name__ == '__main__':
    main()
