#!/usr/bin/env python3

import argparse
from pathlib import Path

import numpy as np
import tensorflow as tf


PACKAGE_ROOT = Path(__file__).resolve().parents[1]

MODEL_PATH = (
    PACKAGE_ROOT
    / 'models'
    / 'elevator_exit_classifier.keras'
)

CLASS_PATH = (
    PACKAGE_ROOT
    / 'models'
    / 'elevator_exit_classes.txt'
)


def load_classes():
    return [
        line.strip()
        for line in CLASS_PATH.read_text(
            encoding='utf-8'
        ).splitlines()
        if line.strip()
    ]


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        'image_path',
        help='Test JPG/PNG image path',
    )

    args = parser.parse_args()

    image_path = Path(args.image_path)

    if not image_path.is_file():
        raise FileNotFoundError(
            f'Image not found: {image_path}'
        )

    if not MODEL_PATH.is_file():
        raise FileNotFoundError(
            f'Model not found: {MODEL_PATH}'
        )

    class_names = load_classes()

    model = tf.keras.models.load_model(
        MODEL_PATH,
        compile=False,
    )

    # 입력 크기는 모델에서 읽는다. 224 로 고정돼 있어 160 모델에서 shape 에러가 났다.
    img_size = int(model.inputs[0].shape[1])

    image = tf.keras.utils.load_img(
        image_path,
        target_size=(img_size, img_size),
        color_mode='rgb',
    )

    image_array = tf.keras.utils.img_to_array(
        image
    ).astype(
        np.float32
    )

    input_tensor = np.expand_dims(
        image_array,
        axis=0,
    )

    probabilities = model.predict(
        input_tensor,
        verbose=0,
    )[0]

    best_index = int(
        np.argmax(probabilities)
    )

    print('\n========== PREDICTION ==========')

    for class_name, probability in zip(
        class_names,
        probabilities,
    ):
        print(
            f'{class_name:20s}: '
            f'{float(probability) * 100:.2f}%'
        )

    print('--------------------------------')
    print(
        f'FINAL: {class_names[best_index]} '
        f'({float(probabilities[best_index]) * 100:.2f}%)'
    )


if __name__ == '__main__':
    main()