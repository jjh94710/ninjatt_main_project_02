#!/usr/bin/env python3
"""시설물 앞 적치물 이진 분류 학습 (정상 / 비정상).

    docker run ... yolo-sm120
    python3 /workspace/notebooks/train_facility_blockage.py

train_tensorflow_track_detection_docker.ipynb 와 같은 데이터셋(dl_images)과 같은 CNN 을
쓰되, 학습 목표만 바꾼 것이다. 노트북은 파일명 두 자리 코드(0~99)를 그대로 맞히는
회귀(MAE)였고 val_loss 17.6 에서 멈췄다 (EarlyStopping 이 2 에포크 가중치로 복원).
코드 숫자는 시각적 거리와 반대로 붙어 있어서 회귀로는 배울 수 없다.
  10(정상 계단) <-> 60(비정상 계단)  : 화면 차이는 박스 하나, 숫자 차이는 50
  10(계단)      <-> 20(엘리베이터)   : 화면은 완전히 다른데 숫자 차이는 10

그래서 여기서는 질문을 하나로 줄인다: "시설물 앞에 적치물이 있는가".
시설물 종류는 로봇이 waypoint 로 이미 알기 때문에 비전이 맞힐 필요가 없다.
  라벨 = 파일명 앞 두 자리가 50 이상이면 1(blocked), 아니면 0(clear)

노트북과 달라진 점
  * 출력 Dense(1, sigmoid) + binary_crossentropy
  * Rescaling(1/255) 을 모델 안에 넣는다 -> ROS 노드는 BGR 0~255 를 그대로 넣으면 된다
  * 검증 분할을 '코드 단위'로 한다. 같은 장면 연속 프레임이 train/val 에 섞이면
    점수가 거짓으로 높아진다 (노트북은 무작위 분할이었다)
  * 클래스 불균형(정상 727 / 비정상 1388)을 class_weight 로 보정
  * 학습에만 증강(좌우반전/밝기/대비)을 적용한다. 모델 그래프에는 넣지 않는다
    (랜덤 연산이 그래프에 남으면 TensorRT 변환이 깨진다)

출력물 (OUTPUT_DIR)
  facility_blockage.h5            변환용 모델 (tf_to_trt.sh 가 .h5 를 받는다)
  facility_blockage_classes.txt   clear / blocked (순서가 곧 출력 확률의 의미)
  facility_blockage_metadata.json 검증 정확도, 혼동행렬, 데이터 구성

다음 단계 (로봇에서)
  scp outputs/facility_blockage.h5 wego@<로봇>:/home/wego/
  ros2 run dl_ros2_application tf_to_trt /home/wego/facility_blockage.h5
  cp /home/wego/facility_blockage.{onnx,engine} ~/wego_ws/src/ninjatt_vision/models/
"""

from __future__ import annotations

import glob
import json
import os
import random
import re
from collections import Counter
from pathlib import Path

import cv2
import numpy as np
import tensorflow as tf
from tensorflow import keras

WORKSPACE_DIR = Path(os.environ.get('WORKSPACE_DIR', '/workspace')).resolve()
DATASET_DIR = Path(os.environ.get('DATASET_DIR', WORKSPACE_DIR / 'dataset')).resolve()
OUTPUT_DIR = Path(os.environ.get('OUTPUT_DIR', WORKSPACE_DIR / 'outputs')).resolve()
IMAGE_DIR = DATASET_DIR / 'dl_images'

MODEL_PATH = OUTPUT_DIR / 'facility_blockage.h5'
CLASSES_PATH = OUTPUT_DIR / 'facility_blockage_classes.txt'
METADATA_PATH = OUTPUT_DIR / 'facility_blockage_metadata.json'

# 순서가 곧 의미다. sigmoid 출력 p 는 두 번째 클래스(blocked)의 확률이다.
CLASS_NAMES = ['clear', 'blocked']
ABNORMAL_FROM = 50          # 파일명 두 자리 코드가 이 값 이상이면 비정상

IMG_SIZE = 300              # 노트북과 동일. 바꾸면 tf_to_trt.sh 의 입력 크기도 바꿔야 한다
BATCH_SIZE = 32
EPOCHS = 60
VAL_CODE_RATIO = 0.2        # 검증으로 뺄 '코드' 비율 (사진 비율이 아니다)
SEED = 42

random.seed(SEED)
np.random.seed(SEED)
tf.random.set_seed(SEED)

for gpu in tf.config.list_physical_devices('GPU'):
    try:
        tf.config.experimental.set_memory_growth(gpu, True)
    except RuntimeError:
        pass


def load_dataset():
    """dl_images -> (이미지 uint8 BGR, 라벨 0/1, 코드). 노트북과 같은 읽기 방식."""
    files = sorted(glob.glob(str(IMAGE_DIR / '*.jpg')))
    if not files:
        raise FileNotFoundError('JPG 파일이 없습니다: %s' % IMAGE_DIR)

    images, labels, codes = [], [], []
    skipped = 0
    for path in files:
        name = os.path.splitext(os.path.basename(path))[0]
        numbers = re.findall(r'-?\d+(?:\.\d+)?', name)
        if not numbers:
            skipped += 1
            continue
        code = int(float(numbers[0]))

        raw = cv2.imread(path, cv2.IMREAD_COLOR)        # BGR
        if raw is None or raw.shape[0] < IMG_SIZE or raw.shape[1] < IMG_SIZE:
            skipped += 1
            continue

        images.append(cv2.resize(raw, (IMG_SIZE, IMG_SIZE)))
        labels.append(1.0 if code >= ABNORMAL_FROM else 0.0)
        codes.append(code)

    if not images:
        raise RuntimeError('사용할 수 있는 이미지가 없습니다')

    print('이미지 %d 장 (건너뜀 %d)' % (len(images), skipped))
    return (np.ascontiguousarray(np.asarray(images, dtype=np.uint8)),
            np.asarray(labels, dtype=np.float32),
            np.asarray(codes, dtype=np.int32))


def split_by_code(labels, codes):
    """코드(두 자리) 단위로 train/val 을 나눈다.

    같은 코드의 사진들은 같은 장소를 연속으로 찍은 거의 같은 그림이다.
    무작위로 나누면 사실상 학습에 쓴 그림으로 검증하게 되어 점수가 거짓으로 높아진다.
    정상/비정상 각각에서 코드를 비율대로 빼서 두 클래스가 검증에 모두 들어가게 한다.
    """
    rng = random.Random(SEED)
    val_codes = set()
    for target in (0.0, 1.0):
        group = sorted({int(c) for c, lab in zip(codes, labels) if lab == target})
        if not group:
            continue
        take = max(1, int(round(len(group) * VAL_CODE_RATIO)))
        val_codes.update(rng.sample(group, take))

    val_mask = np.isin(codes, list(val_codes))
    print('검증 코드: %s' % sorted(val_codes))
    print('train %d 장 / val %d 장' % (int((~val_mask).sum()), int(val_mask.sum())))
    return ~val_mask, val_mask


def augment(image, label):
    """학습에만 적용. 모델 그래프에는 넣지 않는다 (TensorRT 변환 보호)."""
    image = tf.image.random_flip_left_right(image)
    image = tf.image.random_brightness(image, max_delta=25.0)
    image = tf.image.random_contrast(image, lower=0.85, upper=1.15)
    return tf.clip_by_value(image, 0.0, 255.0), label


def make_dataset(images, labels, training):
    ds = tf.data.Dataset.from_tensor_slices((images, labels))
    ds = ds.map(lambda x, y: (tf.cast(x, tf.float32), y),
                num_parallel_calls=tf.data.AUTOTUNE)
    if training:
        ds = ds.shuffle(min(len(images), 1000), seed=SEED, reshuffle_each_iteration=True)
        ds = ds.map(augment, num_parallel_calls=tf.data.AUTOTUNE)
    return ds.batch(BATCH_SIZE).prefetch(tf.data.AUTOTUNE)


def build_model():
    """노트북과 같은 CNN. 입력 정규화와 출력만 바꿨다."""
    inputs = keras.layers.Input(shape=(IMG_SIZE, IMG_SIZE, 3), name='image')
    # 정규화를 모델 안에 둔다 -> 추론(ROS 노드)은 BGR 0~255 를 그대로 넣으면 된다
    x = keras.layers.Rescaling(1.0 / 255.0, name='rescale')(inputs)

    x = keras.layers.Conv2D(16, 3, strides=2, padding='same', activation='swish')(x)
    x = keras.layers.BatchNormalization()(x)
    x = keras.layers.MaxPooling2D(pool_size=3, strides=2)(x)

    x = keras.layers.Conv2D(32, 3, strides=2, padding='same', activation='swish')(x)
    skip = keras.layers.BatchNormalization()(x)
    x = keras.layers.Conv2D(32, 3, strides=1, padding='same', activation='swish')(skip)
    x = keras.layers.BatchNormalization()(x)
    x = keras.layers.Add()([skip, x])

    x = keras.layers.Conv2D(64, 3, strides=2, padding='same', activation='swish')(x)
    skip = keras.layers.BatchNormalization()(x)
    x = keras.layers.Conv2D(64, 3, strides=1, padding='same', activation='swish')(skip)
    x = keras.layers.BatchNormalization()(x)
    x = keras.layers.Add()([skip, x])

    x = keras.layers.Conv2D(128, 3, strides=2, padding='same', activation='swish')(x)
    skip = keras.layers.BatchNormalization()(x)
    x = keras.layers.Conv2D(128, 3, strides=1, padding='same', activation='swish')(skip)
    x = keras.layers.BatchNormalization()(x)
    x = keras.layers.Add()([skip, x])

    x = keras.layers.Conv2D(256, 3, strides=2, padding='same', activation='swish')(x)
    x = keras.layers.BatchNormalization()(x)
    x = keras.layers.Conv2D(512, 3, strides=2, padding='same', activation='swish')(x)
    x = keras.layers.BatchNormalization()(x)

    x = keras.layers.Flatten()(x)
    x = keras.layers.Dense(128, activation='swish')(x)
    x = keras.layers.BatchNormalization()(x)
    x = keras.layers.Dropout(0.3)(x)
    x = keras.layers.Dense(64, activation='swish')(x)
    x = keras.layers.BatchNormalization()(x)
    # 이진 분류. ROS 노드는 이 값을 blocked 확률로 읽는다.
    outputs = keras.layers.Dense(1, activation='sigmoid', name='blockage_output')(x)

    return keras.models.Model(inputs, outputs, name='facility_blockage_classifier')


def main() -> None:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    images, labels, codes = load_dataset()
    counts = Counter(labels.tolist())
    print('정상(clear) %d 장 / 비정상(blocked) %d 장'
          % (counts.get(0.0, 0), counts.get(1.0, 0)))

    train_mask, val_mask = split_by_code(labels, codes)
    train_ds = make_dataset(images[train_mask], labels[train_mask], training=True)
    val_ds = make_dataset(images[val_mask], labels[val_mask], training=False)

    # 비정상이 두 배 많다. 그대로 두면 "전부 비정상" 이 손실상 유리해진다.
    n0 = max(1, int((labels[train_mask] == 0.0).sum()))
    n1 = max(1, int((labels[train_mask] == 1.0).sum()))
    total = n0 + n1
    class_weight = {0: total / (2.0 * n0), 1: total / (2.0 * n1)}
    print('class_weight: %s' % class_weight)

    model = build_model()
    model.summary()
    model.compile(optimizer=keras.optimizers.Adam(learning_rate=1e-3),
                  loss='binary_crossentropy',
                  metrics=['accuracy'])

    callbacks = [
        keras.callbacks.ModelCheckpoint(str(MODEL_PATH), monitor='val_loss', mode='min',
                                        save_best_only=True, verbose=1),
        keras.callbacks.EarlyStopping(monitor='val_loss', mode='min', patience=8,
                                      min_delta=1e-4, restore_best_weights=True, verbose=1),
        keras.callbacks.ReduceLROnPlateau(monitor='val_loss', mode='min', factor=0.5,
                                          patience=3, min_lr=1e-5, verbose=1),
    ]

    history = model.fit(train_ds, validation_data=val_ds, epochs=EPOCHS,
                        class_weight=class_weight, callbacks=callbacks, verbose=1)

    # ---------------------------------------------------------------- 검증
    probs = model.predict(make_dataset(images[val_mask], labels[val_mask], False),
                          verbose=0).reshape(-1)
    truth = labels[val_mask]
    pred = (probs >= 0.5).astype(np.float32)

    tp = int(((pred == 1) & (truth == 1)).sum())
    tn = int(((pred == 0) & (truth == 0)).sum())
    fp = int(((pred == 1) & (truth == 0)).sum())
    fn = int(((pred == 0) & (truth == 1)).sum())
    accuracy = (tp + tn) / max(1, len(truth))
    precision = tp / max(1, tp + fp)
    recall = tp / max(1, tp + fn)

    print('\n========== 검증 결과 (코드 단위 분할) ==========')
    print('정확도 %.3f  /  blocked 정밀도 %.3f  재현율 %.3f' % (accuracy, precision, recall))
    print('혼동행렬  실제clear: 예측clear %d, 예측blocked %d' % (tn, fp))
    print('          실제blocked: 예측clear %d, 예측blocked %d' % (fn, tp))
    print('놓친 적치물(FN) 이 중요하다. 순찰에서 위반을 못 보고 지나가는 경우다.')

    CLASSES_PATH.write_text('\n'.join(CLASS_NAMES) + '\n', encoding='utf-8')
    METADATA_PATH.write_text(json.dumps({
        'class_names': CLASS_NAMES,
        'abnormal_from_code': ABNORMAL_FROM,
        'image_size': IMG_SIZE,
        'input_order': 'BGR',
        'input_range': '0~255 (모델 안 Rescaling 1/255)',
        'epochs_completed': len(history.history['loss']),
        'train_images': int(train_mask.sum()),
        'val_images': int(val_mask.sum()),
        'val_accuracy': float(accuracy),
        'blocked_precision': float(precision),
        'blocked_recall': float(recall),
        'confusion': {'tn': tn, 'fp': fp, 'fn': fn, 'tp': tp},
    }, ensure_ascii=False, indent=2), encoding='utf-8')

    model.save(str(MODEL_PATH))
    print('\n모델   : %s' % MODEL_PATH)
    print('클래스 : %s' % CLASSES_PATH)
    print('메타   : %s' % METADATA_PATH)


if __name__ == '__main__':
    main()
