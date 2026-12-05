"""Bộ lọc marker ID — chỉ tin một ID khi nó hợp lệ VÀ ổn định qua nhiều khung.

Ánh xạ báo cáo: mục 4.4.1 (node thị giác), mục 5.3 (tỉ lệ đọc sai ID).
Ánh xạ Decision Log: D13. Ánh xạ REGISTER: D4. Milestone: M4b.

VÌ SAO CẦN
`DICT_4X4_50` chỉ có 16 bit dữ liệu mỗi mã, nên khoảng cách Hamming giữa các
mã nhỏ. Khi ảnh nhòe hoặc marker nghiêng, OpenCV có thể giải ra một ID khác
hẳn mà không báo lỗi gì. Đã quan sát thực tế ngày 2026-10-10: cầm marker 0, 1,
2 trước camera, topic báo một lần ID 17, không tồn tại trong cảnh.

Đọc sai ID nguy hiểm hơn không đọc được. Không đọc được thì robot chờ. Đọc sai
thì robot tra ra SAI KÍCH THƯỚC và tính sai vị trí đặt trên pallet (SPEC O2,
L2), lỗi này không lộ ra cho tới khi chồng hàng bị lệch.

HAI LỚP LỌC (phương án B, chọn ngày 2026-10-12)

1. Whitelist. ID không có trong bảng tra O2 bị loại ngay. Lớp này chặn được
   trường hợp ID 17.

2. Đọc liên tiếp N khung. Một ID trong whitelist chỉ được xác nhận khi xuất
   hiện ở N khung LIỀN NHAU. Mất một khung thì đếm lại từ đầu. Lớp này chặn
   được trường hợp nguy hiểm hơn mà whitelist bỏ lọt: ID 0 bị đọc nhầm thành
   ID 1, cả hai đều nằm trong bảng.

   Lý do lớp 2 có tác dụng: đọc sai là sự kiện ngẫu nhiên phụ thuộc nhiễu
   của từng khung, nên hiếm khi lặp lại đúng một ID sai N lần liên tiếp. Đọc
   đúng thì ổn định khung này qua khung khác.

ĐÁNH ĐỔI
Xác nhận trễ N khung. Với camera khoảng 20 khung mỗi giây và N = 5, trễ khoảng
0,25 giây. Robot đã dừng trước khi đọc marker nên trễ này không ảnh hưởng.
Ngược lại, quy tắc "mất một khung là đếm lại" khá khắt khe. Nếu đo thực tế thấy
marker thật hay bị rớt khung lẻ, đó là dấu hiệu ảnh đang ở sát giới hạn đọc
được, nên xử lý bằng khoảng cách và ánh sáng chứ không nới bộ lọc.

PHƯƠNG ÁN ĐÃ CÂN NHẮC VÀ KHÔNG CHỌN
A. Chỉ whitelist: không chặn được đọc nhầm giữa hai ID cùng nằm trong bảng.
C. Bỏ phiếu đa số trong cửa sổ trượt: chịu rớt khung tốt hơn nhưng thêm một
   tham số và khó giải thích hơn. Chuyển sang C nếu số liệu M4b cho thấy B
   loại quá nhiều lần đọc đúng.

THỐNG KÊ
Bộ lọc đếm số lần loại để đo TỈ LỆ ĐỌC SAI ID, chỉ số bắt buộc của M4b (P6
§6.12). Hai loại lỗi được đếm riêng vì chúng có nguyên nhân khác nhau:
- ID lạ: ID không có trong bảng.
- Chuỗi ngắn: ID có trong bảng nhưng xuất hiện chưa đủ N khung đã mất. Đây là
  dấu hiệu của đọc nhầm giữa các ID trong bảng, HOẶC của marker thật vừa đi
  vào hay ra khỏi khung hình. Khi đo M4b phải giữ marker đứng yên để loại
  nguyên nhân thứ hai.

GIỚI HẠN ĐÃ BIẾT
Bộ lọc đếm theo ID, không theo từng marker vật lý. Hai vật cùng loại nằm trong
cùng khung hình có cùng ID, nên bộ lọc coi là một. Cả hai detection vẫn được
trả ra, nhưng node phía sau phải tự phân biệt chúng (ví dụ theo vị trí).

File này KHÔNG import rclpy, giống mọi file khác trong package lõi.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Sequence

from .aruco_detector import MarkerDetection


@dataclass
class FilterResult:
    """Kết quả lọc của MỘT khung hình."""

    confirmed: List[MarkerDetection] = field(default_factory=list)
    """Detection có ID đã xác nhận. Chỉ danh sách này được dùng để tra bảng."""

    pending_ids: List[int] = field(default_factory=list)
    """ID hợp lệ nhưng chưa đủ N khung liên tiếp."""

    unknown_ids: List[int] = field(default_factory=list)
    """ID không có trong bảng, bị loại ở khung này."""

    newly_confirmed_ids: List[int] = field(default_factory=list)
    """ID vừa đạt N khung ở đúng khung này. Dùng để in log theo sự kiện."""

    lost_ids: List[int] = field(default_factory=list)
    """ID đã xác nhận ở khung trước nhưng không còn thấy ở khung này."""

    @property
    def confirmed_ids(self) -> List[int]:
        """Danh sách ID đã xác nhận, mỗi ID một lần, sắp tăng dần."""
        return sorted({d.marker_id for d in self.confirmed})


class MarkerIdFilter:
    """Lọc marker ID theo whitelist và số khung liên tiếp.

    Cách dùng, gọi update() đúng MỘT lần cho MỖI khung hình, kể cả khung không
    thấy marker nào (truyền danh sách rỗng). Bỏ qua khung rỗng thì chuỗi đếm
    không bị cắt và bộ lọc mất tác dụng.

        f = MarkerIdFilter(allowed_ids=[0, 1, 2], confirm_frames=5)
        for frame in frames:
            result = f.update(detector.detect(frame))
            for det in result.confirmed:
                ...
    """

    def __init__(self, allowed_ids: Iterable[int], confirm_frames: int = 5) -> None:
        if confirm_frames < 1:
            raise ValueError("confirm_frames phải từ 1 trở lên")
        self.allowed_ids = frozenset(int(i) for i in allowed_ids)
        self.confirm_frames = int(confirm_frames)

        self._streak: Dict[int, int] = {}      # ID hợp lệ -> số khung liên tiếp hiện tại
        self._confirmed: set = set()           # ID đang ở trạng thái đã xác nhận

        # Thống kê, chỉ tăng, không reset theo khung
        self.frames = 0
        self.detections_total = 0
        self.unknown_counts: Counter = Counter()       # ID lạ -> số lần xuất hiện
        self.short_streak_counts: Counter = Counter()  # ID hợp lệ -> số chuỗi ngắn hơn N
        self.seen_counts: Counter = Counter()          # ID hợp lệ -> số khung có mặt
        self.confirmed_frame_counts: Counter = Counter()  # ID hợp lệ -> số khung ở trạng thái xác nhận

    # ------------------------------------------------------------------
    def update(self, detections: Sequence[MarkerDetection]) -> FilterResult:
        """Đưa vào toàn bộ detection của một khung, nhận về kết quả đã lọc."""
        self.frames += 1
        self.detections_total += len(detections)
        result = FilterResult()

        # Lớp 1: whitelist
        valid: List[MarkerDetection] = []
        for det in detections:
            if det.marker_id in self.allowed_ids:
                valid.append(det)
            else:
                result.unknown_ids.append(det.marker_id)
                self.unknown_counts[det.marker_id] += 1
        result.unknown_ids = sorted(set(result.unknown_ids))

        # Lớp 2: đếm khung liên tiếp. Hai marker cùng ID trong một khung chỉ
        # tính là một lần có mặt.
        present = {d.marker_id for d in valid}

        for mid in list(self._streak):
            if mid not in present:
                streak = self._streak.pop(mid)
                if streak < self.confirm_frames:
                    self.short_streak_counts[mid] += 1
                if mid in self._confirmed:
                    self._confirmed.discard(mid)
                    result.lost_ids.append(mid)

        for mid in present:
            self._streak[mid] = self._streak.get(mid, 0) + 1
            self.seen_counts[mid] += 1
            if self._streak[mid] >= self.confirm_frames:
                if mid not in self._confirmed:
                    self._confirmed.add(mid)
                    result.newly_confirmed_ids.append(mid)
                self.confirmed_frame_counts[mid] += 1
            else:
                result.pending_ids.append(mid)

        result.confirmed = [d for d in valid if d.marker_id in self._confirmed]
        result.pending_ids.sort()
        result.newly_confirmed_ids.sort()
        result.lost_ids.sort()
        return result

    def streak(self, marker_id: int) -> int:
        """Số khung liên tiếp hiện tại của một ID. Dùng để hiển thị k/N."""
        return self._streak.get(int(marker_id), 0)

    def reset(self) -> None:
        """Xóa chuỗi đếm, GIỮ thống kê. Gọi khi robot đổi chỗ, đổi cảnh."""
        self._streak.clear()
        self._confirmed.clear()

    # ------------------------------------------------------------------
    @property
    def unknown_total(self) -> int:
        return sum(self.unknown_counts.values())

    @property
    def short_streak_total(self) -> int:
        return sum(self.short_streak_counts.values())

    def unknown_rate(self) -> float:
        """Tỉ lệ detection mang ID lạ trên tổng số detection. 0 khi chưa có dữ liệu."""
        return self.unknown_total / self.detections_total if self.detections_total else 0.0

    def summary(self) -> str:
        """Tóm tắt thống kê, dạng chữ không dấu để in ra log ROS 2 không bị lỗi font."""
        lines = [
            f"Bo loc ID: N={self.confirm_frames}, whitelist={sorted(self.allowed_ids)}",
            f"  So khung: {self.frames}, tong detection: {self.detections_total}",
            f"  ID la (khong co trong bang): {self.unknown_total} lan"
            f" ({100.0 * self.unknown_rate():.3f}% so detection)"
            + (f", chi tiet {dict(sorted(self.unknown_counts.items()))}" if self.unknown_counts else ""),
            f"  Chuoi ngan hon N khung: {self.short_streak_total} lan"
            + (f", chi tiet {dict(sorted(self.short_streak_counts.items()))}"
               if self.short_streak_counts else ""),
        ]
        for mid in sorted(self.allowed_ids):
            seen = self.seen_counts[mid]
            if seen == 0:
                continue
            conf = self.confirmed_frame_counts[mid]
            lines.append(f"  ID {mid}: co mat {seen} khung, da xac nhan {conf} khung"
                         f" ({100.0 * conf / self.frames:.1f}% so khung)")
        return "\n".join(lines)
