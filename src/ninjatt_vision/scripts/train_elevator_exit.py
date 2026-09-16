#!/usr/bin/env python3

import json
import os
from pathlib import Path

import tensorflow as tf

gpus = tf.config.list_physical_devices('GPU')

for gpu in gpus:
    try:
        tf.config.experimental.set_memory_growth(
            gpu,
            True
        )
        print(f'GPU memory growth enabled: {gpu}')

    except RuntimeError as exc:
        print(
            f'Could not set GPU memory growth: {exc}'
        )


PACKAGE_ROOT = Path(__file__).resolve().parents[1]

# ============================================================
# 수정 위치 1: 사진 데이터셋 경로
# ============================================================
DATASET_DIR = PACKAGE_ROOT / 'dataset'

# ============================================================
# 수정 위치 2: 학습 모델 저장 경로
# ============================================================
MODEL_DIR = PACKAGE_ROOT / 'models'
MODEL_PATH = MODEL_DIR / 'elevator_exit_classifier.keras'
CLASS_PATH = MODEL_DIR / 'elevator_exit_classes.txt'
METADATA_PATH = MODEL_DIR / 'elevator_exit_metadata.json'

# ============================================================
# 수정 위치 3: 클래스 순서
#
# 추론 노드와 반드시 동일해야 합니다.
# 폴더 이름도 아래와 정확히 일치해야 합니다.
# ============================================================
CLASS_NAMES = [
    'elevator',
    'emergency_exit',
    'other',
]

# ============================================================
# 수정 위치 4: 입력 크기와 학습 파라미터
# ============================================================
IMG_SIZE = 160
BATCH_SIZE = 4
EPOCHS = 20
VALIDATION_SPLIT = 0.20
SEED = 42


def main():
    if not DATASET_DIR.is_dir():
        raise FileNotFoundError(
            f'Dataset directory not found: {DATASET_DIR}'
        )

    for class_name in CLASS_NAMES:
        class_dir = DATASET_DIR / class_name

        if not class_dir.is_dir():
            raise FileNotFoundError(
                f'Class directory not found: {class_dir}'
            )

        image_count = len([
            path for path in class_dir.iterdir()
            if path.suffix.lower() in {
                '.jpg', '.jpeg', '.png', '.bmp'
            }
        ])

        print(f'{class_name}: {image_count} images')

        if image_count < 10:
            raise RuntimeError(
                f'{class_name} images are too few: {image_count}'
            )

    MODEL_DIR.mkdir(parents=True, exist_ok=True)

    train_ds = tf.keras.utils.image_dataset_from_directory(
        DATASET_DIR,
        labels='inferred',
        label_mode='int',
        class_names=CLASS_NAMES,
        validation_split=VALIDATION_SPLIT,
        subset='training',
        seed=SEED,
        image_size=(IMG_SIZE, IMG_SIZE),
        batch_size=BATCH_SIZE,
        shuffle=True,
    )

    val_ds = tf.keras.utils.image_dataset_from_directory(
        DATASET_DIR,
        labels='inferred',
        label_mode='int',
        class_names=CLASS_NAMES,
        validation_split=VALIDATION_SPLIT,
        subset='validation',
        seed=SEED,
        image_size=(IMG_SIZE, IMG_SIZE),
        batch_size=BATCH_SIZE,
        shuffle=True,
    )

    train_ds = train_ds.shuffle(
        200
    ).prefetch(
        1
    )

    val_ds = val_ds.prefetch(
        1
    )

    augmentation = tf.keras.Sequential(
        [
            tf.keras.layers.RandomFlip('horizontal'),
            tf.keras.layers.RandomRotation(0.08),
            tf.keras.layers.RandomZoom(
                height_factor=(-0.15, 0.10),
                width_factor=(-0.15, 0.10),
            ),
            tf.keras.layers.RandomContrast(0.15),
        ],
        name='augmentation',
    )

    base_model = tf.keras.applications.MobileNetV2(
        input_shape=(IMG_SIZE, IMG_SIZE, 3),
        include_top=False,
        weights='imagenet',
    )

    base_model.trainable = False

    inputs = tf.keras.Input(
        shape=(IMG_SIZE, IMG_SIZE, 3),
        name='image',
    )

    x = augmentation(inputs)

    x = tf.keras.applications.mobilenet_v2.preprocess_input(
        x
    )

    x = base_model(
        x,
        training=False,
    )

    x = tf.keras.layers.GlobalAveragePooling2D()(x)

    x = tf.keras.layers.Dropout(0.30)(x)

    outputs = tf.keras.layers.Dense(
        len(CLASS_NAMES),
        activation='softmax',
        name='classification',
    )(x)

    model = tf.keras.Model(
        inputs=inputs,
        outputs=outputs,
        name='elevator_exit_classifier',
    )

    model.compile(
        optimizer=tf.keras.optimizers.Adam(
            learning_rate=0.001
        ),
        loss=tf.keras.losses.SparseCategoricalCrossentropy(),
        metrics=['accuracy'],
    )

    model.summary()

    callbacks = [
        tf.keras.callbacks.ModelCheckpoint(
            filepath=str(MODEL_PATH),
            monitor='val_accuracy',
            mode='max',
            save_best_only=True,
            verbose=1,
        ),
        tf.keras.callbacks.EarlyStopping(
            monitor='val_loss',
            patience=5,
            restore_best_weights=True,
            verbose=1,
        ),
    ]

    model.fit(
        train_ds,
        validation_data=val_ds,
        epochs=EPOCHS,
        callbacks=callbacks,
    )

    best_model = tf.keras.models.load_model(
        MODEL_PATH,
        compile=False,
    )

    best_model.compile(
        optimizer=tf.keras.optimizers.Adam(
            learning_rate=0.001
        ),
        loss=tf.keras.losses.SparseCategoricalCrossentropy(),
        metrics=['accuracy'],
    )

    loss, accuracy = best_model.evaluate(
        val_ds,
        verbose=0,
    )

    CLASS_PATH.write_text(
        '\n'.join(CLASS_NAMES) + '\n',
        encoding='utf-8',
    )

    metadata = {
        'class_names': CLASS_NAMES,
        'image_size': IMG_SIZE,
        'validation_split': VALIDATION_SPLIT,
        'validation_loss': float(loss),
        'validation_accuracy': float(accuracy),
    }

    METADATA_PATH.write_text(
        json.dumps(
            metadata,
            ensure_ascii=False,
            indent=2,
        ),
        encoding='utf-8',
    )

    print('\n========== TRAINING COMPLETE ==========')
    print(f'Model: {MODEL_PATH}')
    print(f'Classes: {CLASS_PATH}')
    print(f'Metadata: {METADATA_PATH}')
    print(f'Validation loss: {loss:.4f}')
    print(f'Validation accuracy: {accuracy:.4f}')


if __name__ == '__main__':
    main()