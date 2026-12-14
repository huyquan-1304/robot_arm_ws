#!/usr/bin/env python3
"""CHIA CONG STM32 cho XE + TAY MAY chay cung luc (11/12/2026).

Firmware chi nhan MOT duong ROS: duong nao gui goi truoc thi STM32 bam theo, byte tren duong kia bi bo
(link_get_ros trong link.c). Xe (base_bridge) va tay (stm32_bridge) lai la 2 tien trinh rieng, cung
muon mo /dev/stm32. Node nay la tien trinh DUY NHAT mo cong that, tao 2 cong ao cho 2 cau noi:

                          ┌─ /tmp/stm32_base     ── base_bridge     (goi 0x10..0x12, nhan 0x90)
  /dev/stm32 ── stm32_mux ┼─ /tmp/stm32_arm      ── stm32_bridge    (goi 0x01..0x07, nhan 0x81)
                          └─ /tmp/stm32_arm_fast ── arm_fast_proxy  (goi 0x08 CMD_MOVE va 0x03, nhan ban sao 0x81)

  Khung chung (ros_link.h, base_link.h): AA 55 | TYPE | LEN | PAYLOAD | CRC16-CCITT (init FFFF, tren TYPE..PAYLOAD)
  STM32 -> Pi: 0x90 STATE_BASE -> cong xe. Moi khung khac (0x81 STATE ...) -> cong tay.
  Pi -> STM32: chi chuyen KHUNG DUNG CRC, nguyen ven tung khung (2 cau noi khong chen byte vao nhau).
               Cong xe: 0x10..0x12 va 0x03 (ESTOP). Cong tay: 0x01..0x07. Loai khac bi bo, co dem.
               Cong nhanh (12/12/2026): 0x08 CMD_MOVE (buoc lon driver tu chay) va 0x03. Nhan ban sao STATE 0x81
               de doc bit MOVING ngay, khong phu thuoc stm32_bridge. Khong ai mo thi khung ban sao bi bo (dem 'bo').
  Chu console STM32 (truoc khi vao che do ROS) bi bo.

Khong sua firmware, khong sua 2 cau noi: chi doi tham so port cua chung sang cong ao.
Cong ao la pty: pyserial mo binh thuong, baudrate bo qua.

Chay rieng (thu):
  ros2 run amm_base_description stm32_mux.py --port /dev/stm32
  # terminal khac: base_bridge port:=/tmp/stm32_base, stm32_bridge port:=/tmp/stm32_arm
Thuong duoc real_base.launch.py with_arm:=true goi.
"""

import argparse
import errno
import os
import select
import signal
import sys
import time
import tty

HDR = b'\xAA\x55'
MAX_PAYLOAD = 96                       # ros_link.c MAX_PAYLOAD (14/12: CMD_PATH toi 83 byte)
T_STATE_BASE = 0x90
BASE_TX = {0x10, 0x11, 0x12, 0x03}     # xe duoc gui (0x03 ESTOP dung chung)
ARM_TX = set(range(0x01, 0x08))        # tay duoc gui
FAST_TX = {0x08, 0x09, 0x03}           # arm_fast_proxy duoc gui: CMD_MOVE, CMD_PATH (14/12), ESTOP
T_STATE_ARM = 0x81


def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class Parser:
    """Tach khung nguyen ven (ca header va CRC) tu dong byte. Byte rac va khung sai CRC bi bo."""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data: bytes):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(HDR)
            if i < 0:
                del self.buf[:max(0, len(self.buf) - 1)]   # giu byte cuoi (co the la 0xAA)
                return out
            if i:
                del self.buf[:i]
            if len(self.buf) < 4:
                return out
            n = self.buf[3]
            if n > MAX_PAYLOAD:
                self.bad += 1
                del self.buf[:2]
                continue
            if len(self.buf) < 6 + n:
                return out
            frame = bytes(self.buf[:6 + n])
            body = frame[2:4 + n]
            if crc16_ccitt(body) == frame[4 + n] | (frame[5 + n] << 8):
                out.append(frame)
                del self.buf[:6 + n]
            else:
                self.bad += 1
                del self.buf[:2]


class VirtualPort:
    """Cong ao (pty). Mux giu dau master. Dau slave duoc tro boi link (vd /tmp/stm32_base)."""

    def __init__(self, link: str, name: str):
        self.name, self.link = name, link
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)               # tat echo / xu ly dong: byte di nguyen ven
        os.set_blocking(self.master, False)
        self.path = os.ttyname(self.slave)
        # Giu dau slave mo: khong co cau noi nao mo thi doc master khong bao EIO
        try:
            os.unlink(link)
        except FileNotFoundError:
            pass
        os.symlink(self.path, link)
        self.parser = Parser()
        self.rx = self.tx = self.drop = self.reject = 0

    def write(self, frame: bytes):
        try:
            os.write(self.master, frame)
            self.tx += 1
        except OSError as e:                 # bo dem day (cau noi chua mo / treo): bo khung, khong cho
            if e.errno not in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EIO):
                raise
            self.drop += 1

    def read(self):
        try:
            return os.read(self.master, 4096)
        except OSError as e:
            if e.errno in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EIO):
                return b''
            raise

    def close(self):
        for fd in (self.master, self.slave):
            try:
                os.close(fd)
            except OSError:
                pass
        try:
            if os.path.islink(self.link) and os.readlink(self.link) == self.path:
                os.unlink(self.link)
        except OSError:
            pass


def open_real(port: str, baud: int):
    import serial  # python3-serial
    s = serial.Serial(port, baudrate=baud, timeout=0)
    s.reset_input_buffer()
    return s


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/stm32', help='cong that cua STM32')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--base_link', default='/tmp/stm32_base', help='cong ao cho base_bridge (xe)')
    ap.add_argument('--arm_link', default='/tmp/stm32_arm', help='cong ao cho stm32_bridge (tay)')
    ap.add_argument('--fast_link', default='/tmp/stm32_arm_fast', help='cong ao cho arm_fast_proxy (rong: tat)')
    ap.add_argument('--stats', type=float, default=30.0, help='in thong ke moi N giay (0: tat)')
    a, _ = ap.parse_known_args()             # bo qua --ros-args khi chay bang launch

    base = VirtualPort(a.base_link, 'xe')
    arm = VirtualPort(a.arm_link, 'tay')
    fast = VirtualPort(a.fast_link, 'nhanh') if a.fast_link else None
    print(f'[stm32_mux] cong ao: xe {a.base_link} -> {base.path}, tay {a.arm_link} -> {arm.path}'
          + (f', nhanh {a.fast_link} -> {fast.path}' if fast else ''), flush=True)
    ports = [(base, BASE_TX), (arm, ARM_TX)] + ([(fast, FAST_TX)] if fast else [])

    stop = [False]

    def on_signal(*_):
        stop[0] = True
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    real, real_parser = None, Parser()
    next_try = 0.0
    from_stm = to_stm = 0
    t_stats = time.monotonic()
    try:
        while not stop[0]:
            now = time.monotonic()
            if real is None and now >= next_try:
                try:
                    real = open_real(a.port, a.baud)
                    real_parser = Parser()
                    print(f'[stm32_mux] da mo {a.port}', flush=True)
                except Exception as e:      # chua cam / dang reset
                    print(f'[stm32_mux] khong mo duoc {a.port}: {e}. Thu lai sau 1 s', flush=True)
                    next_try = now + 1.0

            fds = [vp.master for vp, _ in ports] + ([real.fileno()] if real is not None else [])
            try:
                ready, _, _ = select.select(fds, [], [], 0.05)
            except InterruptedError:
                continue

            if real is not None and real.fileno() in ready:
                try:
                    data = real.read(real.in_waiting or 1)
                except Exception as e:      # rut cap USB
                    print(f'[stm32_mux] loi doc {a.port}: {e}', flush=True)
                    real.close()
                    real, next_try = None, now + 1.0
                    data = b''
                for f in real_parser.feed(data):
                    from_stm += 1
                    (base if f[2] == T_STATE_BASE else arm).write(f)
                    if fast is not None and f[2] == T_STATE_ARM:
                        fast.write(f)

            for vp, allowed in ports:
                if vp.master not in ready:
                    continue
                for f in vp.parser.feed(vp.read()):
                    vp.rx += 1
                    if f[2] not in allowed:
                        vp.reject += 1
                        continue
                    if real is None:
                        continue
                    try:
                        real.write(f)       # ca khung mot lan: 2 cau noi khong chen nhau
                        to_stm += 1
                    except Exception as e:
                        print(f'[stm32_mux] loi ghi {a.port}: {e}', flush=True)
                        real.close()
                        real, next_try = None, now + 1.0

            if a.stats > 0 and now - t_stats >= a.stats:
                t_stats = now
                print(f'[stm32_mux] {a.stats:.0f} s: STM32->Pi {from_stm} khung (sai {real_parser.bad}), '
                      f'Pi->STM32 {to_stm} | xe nhan {base.tx} gui {base.rx} bo {base.drop} tu choi {base.reject} '
                      f'| tay nhan {arm.tx} gui {arm.rx} bo {arm.drop} tu choi {arm.reject}'
                      + (f' | nhanh gui {fast.rx} tu choi {fast.reject}' if fast else ''), flush=True)
                from_stm = to_stm = 0
    finally:
        for vp, _ in ports:
            vp.close()
        if real is not None:
            real.close()
        print('[stm32_mux] da dong', flush=True)


if __name__ == '__main__':
    sys.exit(main())
