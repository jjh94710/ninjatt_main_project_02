"""Depth 이미지 -> 3D 좌표 투영 (ROS 비의존, numpy 전용).

이 모듈은 rclpy 를 import 하지 않는다.
-> 로봇/ROS 없이 PC 에서 pytest 로 검증 가능하다. (test/test_depth_projector.py)

좌표계: ROS 카메라 optical frame 규약
    x = 오른쪽, y = 아래쪽, z = 정면(광축)
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    """핀홀 카메라 내부 파라미터. sensor_msgs/CameraInfo 의 k 배열에서 만든다."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @classmethod
    def from_k(cls, k, width: int, height: int) -> "CameraIntrinsics":
        # CameraInfo.k = [fx, 0, cx, 0, fy, cy, 0, 0, 1]
        return cls(fx=float(k[0]), fy=float(k[4]),
                   cx=float(k[2]), cy=float(k[5]),
                   width=int(width), height=int(height))

    def is_valid(self) -> bool:
        return self.fx > 1.0 and self.fy > 1.0


@dataclass(frozen=True)
class BBox:
    """좌상단 기준 픽셀 bounding box."""

    x: int
    y: int
    w: int
    h: int

    @property
    def cx(self) -> float:
        return self.x + self.w / 2.0

    @property
    def cy(self) -> float:
        return self.y + self.h / 2.0


def depth_to_meters(depth_raw: np.ndarray, encoding: str,
                    depth_scale: float = 0.001) -> np.ndarray:
    """depth 이미지를 미터 단위 float32 로 변환하고 무효 픽셀을 NaN 으로 만든다.

    16UC1  : 정수 밀리미터 (Orbbec/RealSense 기본). 0 = 무효
    32FC1  : 이미 미터. 0 / NaN / inf = 무효
    """
    arr = np.asarray(depth_raw)

    if encoding in ("16UC1", "mono16"):
        out = arr.astype(np.float32) * float(depth_scale)
    elif encoding == "32FC1":
        out = arr.astype(np.float32)
    else:
        raise ValueError(f"지원하지 않는 depth encoding: {encoding}")

    out = np.where(np.isfinite(out), out, np.nan)
    out[out <= 0.0] = np.nan
    return out


def sample_region(bbox: BBox, center_ratio: float,
                  width: int, height: int) -> Tuple[int, int, int, int]:
    """bbox 중앙 center_ratio 비율의 샘플 영역을 이미지 범위 안으로 clip 해서 반환.

    bbox 전체를 쓰면 소화기 뒤 벽/바닥 depth 가 섞여 중앙값이 오염된다.
    중앙 30% 정도만 쓰는 것이 실측상 가장 안정적이다.
    """
    ratio = float(np.clip(center_ratio, 0.05, 1.0))
    half_w = max(1.0, bbox.w * ratio / 2.0)
    half_h = max(1.0, bbox.h * ratio / 2.0)

    x0 = int(np.floor(bbox.cx - half_w))
    x1 = int(np.ceil(bbox.cx + half_w))
    y0 = int(np.floor(bbox.cy - half_h))
    y1 = int(np.ceil(bbox.cy + half_h))

    x0 = max(0, min(x0, width - 1))
    y0 = max(0, min(y0, height - 1))
    x1 = max(x0 + 1, min(x1, width))
    y1 = max(y0 + 1, min(y1, height))
    return x0, y0, x1, y1


def median_depth(depth_m: np.ndarray, bbox: BBox,
                 center_ratio: float = 0.3,
                 min_depth_m: float = 0.25,
                 max_depth_m: float = 4.0) -> Tuple[Optional[float], float]:
    """bbox 중앙 영역 유효 depth 의 중앙값과 유효 픽셀 비율을 반환.

    returns: (depth_m 또는 None, valid_ratio 0.0~1.0)

    중앙값(median)을 쓰는 이유: 중심 1픽셀은 depth 홀/노이즈에 그대로 뚫린다.
    평균은 배경 픽셀 하나에 크게 끌려간다.
    """
    h, w = depth_m.shape[:2]
    x0, y0, x1, y1 = sample_region(bbox, center_ratio, w, h)

    patch = depth_m[y0:y1, x0:x1]
    total = patch.size
    if total == 0:
        return None, 0.0

    valid = patch[np.isfinite(patch)]
    valid = valid[(valid >= min_depth_m) & (valid <= max_depth_m)]

    valid_ratio = float(len(valid)) / float(total)
    if len(valid) == 0:
        return None, 0.0

    return float(np.median(valid)), valid_ratio


def deproject(u: float, v: float, z: float,
              intr: CameraIntrinsics) -> Tuple[float, float, float]:
    """픽셀(u,v) + depth z -> optical frame 3D 좌표."""
    x = (float(u) - intr.cx) * z / intr.fx
    y = (float(v) - intr.cy) * z / intr.fy
    return x, y, float(z)


def bbox_to_point(depth_m: np.ndarray, bbox: BBox, intr: CameraIntrinsics,
                  center_ratio: float = 0.3,
                  min_depth_m: float = 0.25,
                  max_depth_m: float = 4.0,
                  min_valid_ratio: float = 0.3):
    """bbox -> optical frame 3D 좌표 한 번에.

    returns: (point 또는 None, depth 또는 None, valid_ratio)
    유효 depth 비율이 min_valid_ratio 미만이면 좌표를 신뢰하지 않고 None 을 준다
    (판정 단계에서 UNCERTAIN 으로 떨어진다).
    """
    z, valid_ratio = median_depth(depth_m, bbox, center_ratio,
                                  min_depth_m, max_depth_m)
    if z is None or valid_ratio < min_valid_ratio:
        return None, z, valid_ratio

    return deproject(bbox.cx, bbox.cy, z, intr), z, valid_ratio


def xy_distance(a, b) -> float:
    """map 평면(XY) 거리. 바닥 설치형 소화기는 높이 차이를 판정에 쓰지 않는다."""
    return float(np.hypot(a[0] - b[0], a[1] - b[1]))
