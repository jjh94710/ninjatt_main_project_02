"""TensorRT 이미지 분류기 (엘리베이터/비상구 분류 모델용).

ROS 에 의존하지 않는다. scripts/export_elevator_exit_trt.sh 의 검증 단계가
노드와 똑같은 추론 코드를 쓰도록 노드에서 분리했다.

입력 규약 (학습 코드와 반드시 일치해야 한다. 어긋나면 결과가 조용히 틀어진다)
  * 0~255 float32 그대로 넣는다. 정규화는 모델 그래프 안에 있다
    (facility_blockage 는 Rescaling, elevator_exit_classifier 는 preprocess_input).
    여기서 /255 를 한 번 더 하면 안 된다.
  * 채널 순서는 학습 코드를 따른다.
    train_tensorflow_*.ipynb 는 cv2.imread 라서 BGR,
    image_dataset_from_directory / load_img 는 RGB 다.
  * 크기는 engine 입력 크기. 학습이 cv2.resize / image_dataset_from_directory 로
    종횡비를 무시하고 늘려 맞추므로 여기서도 자르지 않고 늘린다.

출력
  * 클래스 수만큼 나오면 softmax 확률로 본다.
  * 값이 1개면 sigmoid 이진 분류로 보고 [1-p, p] 로 펼친다.
    이때 클래스 파일의 두 번째 줄이 p 에 해당하는 클래스다 (학습 라벨 1.0 쪽).
"""

from __future__ import annotations

from collections import Counter
from typing import Optional, Sequence, Tuple

import cv2
import numpy as np


def preprocess(image_bgr: np.ndarray, height: int, width: int,
               model_expects_bgr: bool = True) -> np.ndarray:
    """카메라 BGR 프레임 -> 모델 입력 (H, W, 3) float32, 0~255.

    model_expects_bgr 가 False 면 RGB 로 뒤집는다 (학습 코드가 RGB 로 읽은 경우).
    """
    resized = cv2.resize(image_bgr, (width, height), interpolation=cv2.INTER_LINEAR)
    if not model_expects_bgr:
        resized = resized[:, :, ::-1]
    return np.ascontiguousarray(resized, dtype=np.float32)


def to_probabilities(output: np.ndarray, num_classes: int = 0) -> np.ndarray:
    """모델 출력 -> 클래스 확률.

    값이 1개인데 클래스가 2개면 sigmoid 이진 분류로 보고 [1-p, p] 로 펼친다.
    이미 softmax 면 그대로 두고, logits 면 softmax 를 적용한다.
    """
    out = np.asarray(output, dtype=np.float64).reshape(-1)
    if out.size == 1 and num_classes == 2:
        p = float(out[0])
        if not 0.0 <= p <= 1.0:          # sigmoid 가 모델 밖에 있는 경우
            p = 1.0 / (1.0 + np.exp(-p))
        return np.array([1.0 - p, p])
    if np.all(out >= 0.0) and abs(float(out.sum()) - 1.0) < 1e-2:
        return out
    e = np.exp(out - out.max())
    return e / e.sum()


def label_of(probs: np.ndarray, class_names: Sequence[str],
             threshold: float) -> Tuple[str, int, float]:
    """(라벨, 최고 클래스 번호, 신뢰도). 신뢰도가 threshold 미만이면 라벨은 unknown."""
    idx = int(np.argmax(probs))
    conf = float(probs[idx])
    return (class_names[idx] if conf >= threshold else 'unknown'), idx, conf


def majority_vote(labels: Sequence[str], min_ratio: float) -> Optional[Tuple[str, float]]:
    """최근 결과의 다수결. 최다 라벨의 비율이 min_ratio 이상일 때만 (라벨, 비율)."""
    if not labels:
        return None
    label, count = Counter(labels).most_common(1)[0]
    ratio = count / float(len(labels))
    return (label, ratio) if ratio >= min_ratio else None


class TrtClassifier:
    """직렬화된 TensorRT engine 1개로 이미지 1장을 분류한다.

    dl_ros2_application/trt_track_detect.py 와 같은 방식(pycuda 버퍼 + execute_v2)이다.
    이 로봇의 JetPack/TensorRT 에서 동작이 확인된 조합이라 그대로 따른다.

    pycuda.autoinit 은 import 한 스레드에 CUDA 컨텍스트를 만든다.
    infer() 는 생성한 스레드에서 불러야 한다 (rclpy 기본 단일 스레드 executor 면 만족).
    """

    def __init__(self, engine_path: str, num_classes: int = 0) -> None:
        import pycuda.autoinit  # noqa: F401  (CUDA 컨텍스트 생성)
        import pycuda.driver as cuda
        import tensorrt as trt

        self._cuda = cuda
        logger = trt.Logger(trt.Logger.WARNING)
        with open(engine_path, 'rb') as f:
            engine = trt.Runtime(logger).deserialize_cuda_engine(f.read())
        if engine is None:
            raise RuntimeError(
                'engine 을 읽지 못했다: %s (다른 장비나 TensorRT 버전에서 만든 engine 이면 '
                '이 로봇에서 scripts/export_elevator_exit_trt.sh 로 다시 만들 것)' % engine_path)
        self._engine = engine
        self._context = engine.create_execution_context()

        names = [engine.get_tensor_name(i) for i in range(engine.num_io_tensors)]
        inputs = [n for n in names if engine.get_tensor_mode(n) == trt.TensorIOMode.INPUT]
        outputs = [n for n in names if engine.get_tensor_mode(n) == trt.TensorIOMode.OUTPUT]
        if len(inputs) != 1 or len(outputs) != 1:
            raise RuntimeError('입력 1개 / 출력 1개 engine 만 지원한다 (입력 %s, 출력 %s)'
                               % (inputs, outputs))
        in_name, out_name = inputs[0], outputs[0]
        for n in (in_name, out_name):
            if engine.get_tensor_dtype(n) != trt.float32:
                raise RuntimeError('%s 의 자료형이 float32 가 아니다: %s'
                                   % (n, engine.get_tensor_dtype(n)))

        in_shape = tuple(int(d) for d in engine.get_tensor_shape(in_name))
        if any(d < 0 for d in in_shape):
            # 배치 차원이 동적으로 export 된 경우. 한 장씩만 넣는다.
            in_shape = tuple(1 if d < 0 else d for d in in_shape)
            self._context.set_input_shape(in_name, in_shape)
        out_shape = tuple(int(d) for d in self._context.get_tensor_shape(out_name))

        if len(in_shape) != 4 or in_shape[0] != 1:
            raise RuntimeError('입력 shape 가 (1, H, W, 3) / (1, 3, H, W) 가 아니다: %s'
                               % (in_shape,))
        if in_shape[3] == 3:            # tf2onnx 기본값. Keras 의 NHWC 를 유지한다
            self.nchw = False
            self.height, self.width = in_shape[1], in_shape[2]
        elif in_shape[1] == 3:
            self.nchw = True
            self.height, self.width = in_shape[2], in_shape[3]
        else:
            raise RuntimeError('입력 채널이 3 이 아니다: %s' % (in_shape,))

        self.input_shape = in_shape
        self.output_shape = out_shape
        self.output_size = int(np.prod(out_shape))
        # 출력이 1개면 sigmoid 이진 분류다. 클래스 수는 클래스 파일이 알려준다.
        self.num_classes = num_classes if (self.output_size == 1 and num_classes == 2) \
            else self.output_size

        self._h_in = cuda.pagelocked_empty(int(np.prod(in_shape)), dtype=np.float32)
        self._h_out = cuda.pagelocked_empty(int(np.prod(out_shape)), dtype=np.float32)
        self._d_in = cuda.mem_alloc(self._h_in.nbytes)
        self._d_out = cuda.mem_alloc(self._h_out.nbytes)
        # execute_v2 의 bindings 는 engine 의 I/O 텐서 번호 순서다
        self._bindings = [0] * len(names)
        self._bindings[names.index(in_name)] = int(self._d_in)
        self._bindings[names.index(out_name)] = int(self._d_out)

    def infer(self, image_hwc: np.ndarray) -> np.ndarray:
        """(H, W, 3) 0~255 float32 (채널 순서는 학습과 동일) -> 클래스 확률."""
        x = np.asarray(image_hwc, dtype=np.float32)
        if x.shape != (self.height, self.width, 3):
            raise ValueError('입력 크기 %s 가 engine 입력 (%d, %d, 3) 과 다르다'
                             % (x.shape, self.height, self.width))
        if self.nchw:
            x = x.transpose(2, 0, 1)
        np.copyto(self._h_in, x.ravel())
        self._cuda.memcpy_htod(self._d_in, self._h_in)
        if not self._context.execute_v2(self._bindings):
            raise RuntimeError('TensorRT execute_v2 실패')
        self._cuda.memcpy_dtoh(self._h_out, self._d_out)
        return to_probabilities(self._h_out, self.num_classes)
