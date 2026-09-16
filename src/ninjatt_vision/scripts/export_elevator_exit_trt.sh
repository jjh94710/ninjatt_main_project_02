#!/bin/bash
# 엘리베이터/비상구 분류 모델 변환:  .keras -> .onnx -> TensorRT .engine -> 수치 검증
#
#   cd ~/wego_ws && bash src/ninjatt_vision/scripts/export_elevator_exit_trt.sh
#   cd ~/wego_ws && colcon build --symlink-install --packages-select ninjatt_vision
#
# 반드시 로봇(Jetson) 위에서, ROS 스택(bringup/vision)을 끈 상태로 실행한다.
#   * engine 은 만든 장비의 GPU/TensorRT 버전 전용이다
#   * 1단계에서 TensorFlow 가 GPU 메모리를 크게 쓴다. YOLO 와 같이 돌면 메모리가 모자란다
#
# 단계
#   1) [conda dl_env]   Keras 로드 -> ONNX (입력 1xHxWx3 NHWC, RGB 0~255 float32)
#                       + 검증용 입력과 그에 대한 Keras 출력 저장
#   2) [conda dl_env]   ONNX -> TensorRT engine (FP16)
#   3) [시스템 python3]  노드와 같은 추론 코드(ninjatt_vision/trt_classifier.py)로 engine 을 돌려
#                       Keras 출력과 비교. 노드가 실제로 도는 환경(ROS python)에서 검증한다.
#
# 환경 변수
#   CONDA_ENV=dl_env   TensorFlow/tf2onnx 가 있는 conda 환경. none 이면 conda 없이 python3
#   FP32=1             FP16 대신 FP32 engine (3단계 차이가 크게 나올 때)
#
# 참고: dl_images 로 학습한 300x300 모델(facility_blockage.h5)은 팀이 쓰던
#   dl_ros2_application/script/tf_to_trt.sh 로 변환한다 (입력 크기가 300x300 으로 맞춰져 있다).
#   이 스크립트는 입력 크기를 모델에서 읽고 Keras 결과와 대조까지 하므로, 확인이 필요할 때 쓴다.

set -o pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODELS_DIR="$PKG_DIR/models"
export KERAS_PATH="${1:-$MODELS_DIR/elevator_exit_classifier.keras}"
export CLASSES_PATH="$MODELS_DIR/elevator_exit_classes.txt"
export ONNX_PATH="$MODELS_DIR/elevator_exit.onnx"
export ENGINE_PATH="$MODELS_DIR/elevator_exit.engine"
export DATASET_DIR="$PKG_DIR/dataset"
WORK_DIR="$(mktemp -d)"
export REF_PATH="$WORK_DIR/reference.npz"
CONDA_ENV="${CONDA_ENV:-dl_env}"

fail() {
    echo "[실패] $*" >&2
    rm -rf "$WORK_DIR"
    exit 1
}

[ -f "$KERAS_PATH" ] || fail "Keras 모델 없음: $KERAS_PATH"
[ -f "$CLASSES_PATH" ] || fail "클래스 파일 없음: $CLASSES_PATH"

if [ "$CONDA_ENV" != "none" ]; then
    command -v conda >/dev/null 2>&1 \
        || fail "conda 명령이 없다. TensorFlow 가 시스템 python3 에 있으면 CONDA_ENV=none 으로 실행"
    # shellcheck disable=SC1091
    source "$(conda info --base)/etc/profile.d/conda.sh"
    conda activate "$CONDA_ENV" || fail "conda 환경 활성화 실패: $CONDA_ENV"
fi

# ---------------------------------------------------------------------------- 1
echo "== 1/3 Keras -> ONNX"
python3 - <<'PY' || fail "1단계 (Keras -> ONNX)"
import glob
import os
import sys

import numpy as np
import tensorflow as tf

for gpu in tf.config.list_physical_devices('GPU'):
    try:
        tf.config.experimental.set_memory_growth(gpu, True)
    except Exception:  # noqa: BLE001
        pass

import onnx
import tf2onnx

model = tf.keras.models.load_model(os.environ['KERAS_PATH'], compile=False)
with open(os.environ['CLASSES_PATH'], encoding='utf-8') as f:
    classes = [line.strip() for line in f if line.strip()]

in_shape = tuple(model.inputs[0].shape)
out_shape = tuple(model.outputs[0].shape)
print('TensorFlow %s / tf2onnx %s' % (tf.__version__, getattr(tf2onnx, '__version__', '?')))
print('Keras 입력 %s / 출력 %s / 클래스 %s' % (in_shape, out_shape, classes))
h, w, c = int(in_shape[1]), int(in_shape[2]), int(in_shape[3])
if c != 3:
    sys.exit('입력 채널이 3 이 아니다: %s' % (in_shape,))
if int(out_shape[-1]) != len(classes):
    sys.exit('모델 출력 %d 개와 클래스 파일 %d 개가 다르다' % (int(out_shape[-1]), len(classes)))

# 배치 1 로 고정한다. engine 입력이 정적이면 최적화 프로파일이 필요 없다.
spec = (tf.TensorSpec((1, h, w, c), tf.float32, name='input'),)
try:
    proto, _ = tf2onnx.convert.from_keras(model, input_signature=spec, opset=13)
except Exception as exc:  # noqa: BLE001
    print('from_keras 실패 -> from_function 으로 재시도: %s' % exc)

    @tf.function(input_signature=spec)
    def serve(x):
        return model(x, training=False)

    proto, _ = tf2onnx.convert.from_function(serve, input_signature=spec, opset=13)

ops = sorted({node.op_type for node in proto.graph.node})
print('ONNX 연산: %s' % ', '.join(ops))
# 모델 안에 학습용 증강 레이어(RandomFlip/Rotation/Zoom/Contrast)가 들어 있다.
# 추론 모드에서는 통과만 해야 한다. 랜덤 연산이 남았으면 TensorRT 가 못 읽거나 결과가 흔들린다.
random_ops = [op for op in ops if 'Random' in op]
if random_ops:
    sys.exit('ONNX 에 랜덤 연산이 남았다 (학습용 증강 레이어): %s' % random_ops)
onnx.checker.check_model(proto)
onnx.save(proto, os.environ['ONNX_PATH'])
print('저장: %s' % os.environ['ONNX_PATH'])

# 검증용 입력: 빈 이미지, 무작위 이미지, 클래스별 데이터셋 사진 2장씩
rng = np.random.default_rng(0)
names = ['zeros', 'random']
images = [np.zeros((h, w, 3), np.float32),
          rng.integers(0, 256, (h, w, 3)).astype(np.float32)]
for cls in classes:
    files = sorted(glob.glob(os.path.join(os.environ['DATASET_DIR'], cls, '*')))
    files = [p for p in files if p.lower().endswith(('.jpg', '.jpeg', '.png', '.bmp'))][:2]
    for path in files:
        img = tf.keras.utils.load_img(path, target_size=(h, w), interpolation='bilinear')
        images.append(tf.keras.utils.img_to_array(img).astype(np.float32))
        names.append('%s/%s' % (cls, os.path.basename(path)))
if len(images) == 2:
    print('데이터셋 사진을 못 찾았다 (%s). 빈/무작위 이미지로만 비교한다' % os.environ['DATASET_DIR'])

x = np.stack(images)
probs = model.predict(x, verbose=0)
for name, prob in zip(names, probs):
    print('  Keras  %-45s -> %s (%.1f%%)'
          % (name, classes[int(np.argmax(prob))], 100.0 * float(np.max(prob))))
np.savez(os.environ['REF_PATH'], x=x, probs=probs.astype(np.float32), names=np.array(names))
PY

# ---------------------------------------------------------------------------- 2
echo "== 2/3 ONNX -> TensorRT engine"
sleep 3     # 1단계 TensorFlow 프로세스가 잡았던 GPU 메모리가 돌아올 시간
python3 - <<'PY' || fail "2단계 (ONNX -> engine)"
import os
import sys

import tensorrt as trt

print('TensorRT %s' % trt.__version__)
logger = trt.Logger(trt.Logger.WARNING)
builder = trt.Builder(logger)
try:
    flags = 1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH)
except AttributeError:      # TensorRT 10 부터는 항상 explicit batch
    flags = 0
network = builder.create_network(flags)
parser = trt.OnnxParser(network, logger)
with open(os.environ['ONNX_PATH'], 'rb') as f:
    if not parser.parse(f.read()):
        for i in range(parser.num_errors):
            print(parser.get_error(i))
        sys.exit('ONNX 파싱 실패')

inp = network.get_input(0)
shape = tuple(inp.shape)
print('engine 입력 %s %s' % (inp.name, shape))

config = builder.create_builder_config()
# 512 MB. Orin Nano 는 CPU/GPU 가 메모리를 공유하므로 1 GB 는 빠듯하다
config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 1 << 29)
if any(d < 0 for d in shape):
    fixed = tuple(1 if d < 0 else d for d in shape)
    profile = builder.create_optimization_profile()
    profile.set_shape(inp.name, fixed, fixed, fixed)
    config.add_optimization_profile(profile)
if os.environ.get('FP32') == '1':
    print('정밀도 FP32')
else:
    config.set_flag(trt.BuilderFlag.FP16)
    print('정밀도 FP16')

serialized = builder.build_serialized_network(network, config)
if serialized is None:
    sys.exit('engine 빌드 실패 (위 TensorRT 로그 확인)')
with open(os.environ['ENGINE_PATH'], 'wb') as f:
    f.write(serialized)
print('저장: %s' % os.environ['ENGINE_PATH'])
PY

if [ "$CONDA_ENV" != "none" ]; then
    conda deactivate
fi

# ---------------------------------------------------------------------------- 3
echo "== 3/3 engine 검증 (시스템 python3, 노드와 같은 추론 코드)"
PYTHONPATH="$PKG_DIR:${PYTHONPATH:-}" /usr/bin/python3 - <<'PY' || fail "3단계 (검증)"
import os
import sys

import numpy as np

from ninjatt_vision.trt_classifier import TrtClassifier

ref = np.load(os.environ['REF_PATH'])
with open(os.environ['CLASSES_PATH'], encoding='utf-8') as f:
    classes = [line.strip() for line in f if line.strip()]

clf = TrtClassifier(os.environ['ENGINE_PATH'], num_classes=len(classes))
print('engine 입력 %s (%s) / 출력 %s'
      % (clf.input_shape, 'NCHW' if clf.nchw else 'NHWC', clf.output_shape))

worst = 0.0
mismatch = 0
for name, x, p in zip(ref['names'], ref['x'], ref['probs']):
    q = clf.infer(x)
    diff = float(np.max(np.abs(q - p)))
    worst = max(worst, diff)
    same = int(np.argmax(q)) == int(np.argmax(p))
    mismatch += 0 if same else 1
    print('  %-45s Keras %-15s TensorRT %-15s 최대차 %.4f %s'
          % (name, classes[int(np.argmax(p))], classes[int(np.argmax(q))], diff,
             '' if same else '<- 결과 다름'))

print('최대 확률 차이 %.4f / 결과 불일치 %d 건' % (worst, mismatch))
if worst > 0.05:
    sys.exit('Keras 와 TensorRT 결과 차이가 크다. FP32=1 로 다시 만들어 볼 것')
print('PASS')
PY

rm -rf "$WORK_DIR"
echo
echo "완료. 새 engine 을 share 에 설치하려면 한 번 빌드해야 한다:"
echo "  cd ~/wego_ws && colcon build --symlink-install --packages-select ninjatt_vision && source install/setup.bash"
echo "  ros2 run ninjatt_vision elevator_exit_detector"
