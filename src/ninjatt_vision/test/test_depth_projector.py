"""depth 투영 단위시험 (numpy 만 필요)."""

import numpy as np
import pytest

from ninjatt_vision.depth_projector import (
    BBox, CameraIntrinsics, bbox_to_point, deproject, depth_to_meters, median_depth,
)

INTR = CameraIntrinsics(fx=600.0, fy=600.0, cx=320.0, cy=240.0, width=640, height=480)


def test_depth_to_meters_16uc1():
    raw = np.array([[1000, 2000], [0, 3000]], dtype=np.uint16)
    out = depth_to_meters(raw, '16UC1', 0.001)
    assert out[0][0] == pytest.approx(1.0)
    assert out[1][1] == pytest.approx(3.0)
    assert np.isnan(out[1][0])          # 0 = 무효


def test_depth_to_meters_32fc1():
    raw = np.array([[1.5, 0.0]], dtype=np.float32)
    out = depth_to_meters(raw, '32FC1')
    assert out[0][0] == pytest.approx(1.5)
    assert np.isnan(out[0][1])


def test_median_depth_ignores_background():
    # bbox 안이지만 가장자리는 먼 배경. 중앙 30% 만 보면 1.2 m 가 나와야 한다
    depth = np.full((100, 100), 5.0, dtype=np.float32)
    depth[35:65, 35:65] = 1.2
    d, ratio = median_depth(depth, BBox(0, 0, 100, 100), center_ratio=0.3)
    assert d == pytest.approx(1.2)
    assert ratio == pytest.approx(1.0)


def test_median_depth_all_invalid():
    depth = np.full((50, 50), np.nan, dtype=np.float32)
    d, ratio = median_depth(depth, BBox(0, 0, 50, 50))
    assert d is None
    assert ratio == 0.0


def test_median_depth_rejects_out_of_range():
    depth = np.full((50, 50), 9.0, dtype=np.float32)   # max_depth 초과
    d, _ = median_depth(depth, BBox(0, 0, 50, 50), max_depth_m=4.0)
    assert d is None


def test_deproject_center_pixel():
    x, y, z = deproject(320.0, 240.0, 2.0, INTR)
    assert (x, y, z) == pytest.approx((0.0, 0.0, 2.0))


def test_deproject_offset_pixel():
    # 중심에서 오른쪽 60 px, 2 m 거리 -> x = 60*2/600 = 0.2 m
    x, y, z = deproject(380.0, 240.0, 2.0, INTR)
    assert x == pytest.approx(0.2)
    assert y == pytest.approx(0.0)


def test_bbox_to_point_rejects_sparse_depth():
    depth = np.full((100, 100), np.nan, dtype=np.float32)
    depth[48:52, 48:52] = 1.0     # 유효 픽셀이 너무 적다
    pt, _, ratio = bbox_to_point(depth, BBox(0, 0, 100, 100), INTR,
                                 center_ratio=0.5, min_valid_ratio=0.3)
    assert pt is None
    assert ratio < 0.3


def test_bbox_to_point_success():
    depth = np.full((480, 640), 1.5, dtype=np.float32)
    pt, d, ratio = bbox_to_point(depth, BBox(300, 220, 40, 40), INTR)
    assert d == pytest.approx(1.5)
    assert ratio == pytest.approx(1.0)
    assert pt[2] == pytest.approx(1.5)
