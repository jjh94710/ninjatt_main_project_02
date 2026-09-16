"""trt_classifier 의 전처리/판정 함수 단위시험 (TensorRT, GPU 불필요)."""

import numpy as np
import pytest

from ninjatt_vision.trt_classifier import label_of, majority_vote, preprocess, to_probabilities

CLASSES = ['clear', 'blocked']


def _blue_frame():
    """cv_bridge 가 주는 BGR 프레임. 파란 채널만 255 로 채운다."""
    bgr = np.zeros((480, 640, 3), dtype=np.uint8)
    bgr[..., 0] = 255
    return bgr


def test_preprocess_keeps_bgr_and_scale_for_bgr_model():
    x = preprocess(_blue_frame(), 300, 300, model_expects_bgr=True)
    assert x.shape == (300, 300, 3)
    assert x.dtype == np.float32
    assert x[..., 0].max() == pytest.approx(255.0)   # 정규화하지 않는다 (모델 안에서 한다)
    assert x[..., 2].max() == pytest.approx(0.0)     # 채널 순서를 바꾸지 않는다


def test_preprocess_swaps_channels_for_rgb_model():
    x = preprocess(_blue_frame(), 160, 160, model_expects_bgr=False)
    assert x[..., 0].max() == pytest.approx(0.0)
    assert x[..., 2].max() == pytest.approx(255.0)


def test_to_probabilities_passes_softmax_output_through():
    p = np.array([0.1, 0.7, 0.2], dtype=np.float32)
    assert np.allclose(to_probabilities(p, 3), p, atol=1e-6)


def test_to_probabilities_applies_softmax_to_logits():
    q = to_probabilities(np.array([2.0, -1.0, 0.5]), 3)
    assert q.sum() == pytest.approx(1.0)
    assert int(np.argmax(q)) == 0


def test_to_probabilities_expands_sigmoid_output():
    # 출력 1개 + 클래스 2개 = 이진 분류. 두 번째 클래스가 학습 라벨 1.0 쪽이다.
    q = to_probabilities(np.array([0.82], dtype=np.float32), 2)
    assert q == pytest.approx([0.18, 0.82], abs=1e-6)
    assert CLASSES[int(np.argmax(q))] == 'blocked'


def test_label_of_applies_threshold():
    assert label_of(np.array([0.15, 0.85]), CLASSES, 0.7)[0] == 'blocked'
    assert label_of(np.array([0.45, 0.55]), CLASSES, 0.7)[0] == 'unknown'


def test_majority_vote():
    assert majority_vote(['blocked'] * 4 + ['unknown'], 0.6) == ('blocked', pytest.approx(0.8))
    assert majority_vote(['blocked', 'clear', 'unknown', 'blocked', 'clear'], 0.6) is None
    assert majority_vote([], 0.6) is None
