"""trt_classifier 의 전처리/판정 함수 단위시험 (TensorRT, GPU 불필요)."""

import numpy as np
import pytest

from ninjatt_vision.trt_classifier import label_of, majority_vote, preprocess, to_probabilities

CLASSES = ['elevator', 'emergency_exit', 'other']


def test_preprocess_resizes_without_normalizing_or_swapping_channels():
    rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    rgb[..., 0] = 255
    x = preprocess(rgb, 160, 160)
    assert x.shape == (160, 160, 3)
    assert x.dtype == np.float32
    assert x[..., 0].max() == pytest.approx(255.0)   # 정규화는 모델 안에서 한다
    assert x[..., 1].max() == pytest.approx(0.0)     # 채널 순서를 바꾸지 않는다


def test_to_probabilities_passes_softmax_output_through():
    p = np.array([0.1, 0.7, 0.2], dtype=np.float32)
    assert np.allclose(to_probabilities(p), p, atol=1e-6)


def test_to_probabilities_applies_softmax_to_logits():
    q = to_probabilities(np.array([2.0, -1.0, 0.5]))
    assert q.sum() == pytest.approx(1.0)
    assert int(np.argmax(q)) == 0


def test_label_of_applies_threshold():
    assert label_of(np.array([0.10, 0.85, 0.05]), CLASSES, 0.7)[0] == 'emergency_exit'
    assert label_of(np.array([0.40, 0.35, 0.25]), CLASSES, 0.7)[0] == 'unknown'


def test_majority_vote():
    assert majority_vote(['elevator'] * 4 + ['unknown'], 0.6) == ('elevator', pytest.approx(0.8))
    assert majority_vote(['elevator', 'other', 'unknown', 'elevator', 'other'], 0.6) is None
    assert majority_vote([], 0.6) is None
