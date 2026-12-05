"""Bảng tra loại vật thể — ánh xạ marker ID sang kích thước danh nghĩa.

Ánh xạ báo cáo: mục 4.4.2 "Node định danh vật thể và tra bảng kích thước".
Ánh xạ SPEC: O1 (tiêu chí phân loại), O2 (bảng tra).
Node ROS 2 tương lai: object_identifier_node.

GIỚI HẠN THIẾT KẾ phải nêu trong báo cáo (SPEC O1, P3 §3.9.2):
Hệ thống TRA kích thước từ bảng này, KHÔNG ĐO kích thước bằng thị giác. Nếu
marker bị dán nhầm lên vật khác loại, hệ thống không có cơ chế phát hiện.
Không được viết thành "hệ thống nhận dạng được kích thước vật thể".

Bảng đặt ở file cấu hình ngoài (src/amm_vision/config/object_table.yaml) chứ
không đặt trong code. File nằm trong package để `colcon build` cài nó vào
share/amm_vision/config, nhờ vậy node tìm được bảng trên mọi máy mà không phải
ghi đường dẫn tuyệt đối (chuyển vào ngày 2026-10-12).
Lý do đặt ngoài code: bảng O2 còn TBD và sẽ đổi nhiều lần khi nhóm chốt loại vật thể.
Sửa file cấu hình không phải sửa code, và không phải build lại package ROS 2.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional

import yaml


@dataclass(frozen=True)
class ObjectType:
    """Một loại vật thể trong bảng tra O2."""

    marker_id: int
    name: str
    size_mm: Optional[float]     # kích thước danh nghĩa, None nghĩa là còn TBD

    @property
    def is_complete(self) -> bool:
        """False khi ô kích thước còn TBD. Node phải kiểm tra trước khi dùng."""
        return self.size_mm is not None


class ObjectTable:
    """Bảng tra marker ID sang loại vật thể. Quan hệ một–một (SPEC O2)."""

    def __init__(self, entries: Dict[int, ObjectType]) -> None:
        self._entries = entries

    @classmethod
    def from_yaml(cls, path: str) -> "ObjectTable":
        with open(path, "r", encoding="utf-8") as f:
            raw = yaml.safe_load(f) or {}

        entries: Dict[int, ObjectType] = {}
        for item in raw.get("objects", []):
            mid = int(item["marker_id"])
            if mid in entries:
                raise ValueError(f"marker_id {mid} bị khai báo hai lần, vi phạm quan hệ một–một của SPEC O2")
            if not 0 <= mid <= 49:
                raise ValueError(f"marker_id {mid} nằm ngoài DICT_4X4_50 (0 tới 49)")
            size = item.get("size_mm")
            entries[mid] = ObjectType(
                marker_id=mid,
                name=str(item.get("name", f"id_{mid}")),
                size_mm=None if size in (None, "TBD") else float(size),
            )
        return cls(entries)

    def lookup(self, marker_id: int) -> Optional[ObjectType]:
        """Tra loại vật thể. Trả None khi marker ID không có trong bảng.

        Node gọi hàm này PHẢI xử lý trường hợp None. Theo P3 §3.11, marker ID
        không có trong bảng là một failure có định nghĩa, phải báo về Mission
        Coordinator, không được đoán loại vật thể.
        """
        return self._entries.get(int(marker_id))

    def ids(self) -> frozenset:
        """Tập marker ID có trong bảng. Đây là whitelist của bộ lọc ID (D13)."""
        return frozenset(self._entries)

    def incomplete_ids(self) -> list:
        """Danh sách marker ID còn thiếu kích thước. Dùng để cảnh báo lúc khởi động."""
        return sorted(mid for mid, obj in self._entries.items() if not obj.is_complete)

    def __len__(self) -> int:
        return len(self._entries)
