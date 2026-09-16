#!/usr/bin/env python3

from pathlib import Path

import cv2
import numpy as np
import tensorflow as tf

# TensorFlow가 Jetson GPU 메모리를 시작부터 크게 잡지 않고,
# 필요한 만큼만 점진적으로 사용하도록 설정
gpus = tf.config.list_physical_devices('GPU')

for gpu in gpus:
    try:
        tf.config.experimental.set_memory_growth(
            gpu,
            True
        )
    except RuntimeError as exc:
        print(
            f'GPU memory growth setting failed: {exc}'
        )

import rclpy
from rclpy.node import Node

from cv_bridge import CvBridge
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String


class ElevatorExitTfNode(Node):
    def __init__(self):
        super().__init__('elevator_exit_tf_node')

        package_root = (
            Path(__file__).resolve().parents[1]
        )

        default_model_path = str(
            package_root
            / 'models'
            / 'elevator_exit_classifier.keras'
        )

        default_class_path = str(
            package_root
            / 'models'
            / 'elevator_exit_classes.txt'
        )

        self.declare_parameter(
            'model_path',
            default_model_path,
        )

        self.declare_parameter(
            'class_path',
            default_class_path,
        )

        self.declare_parameter(
            'camera_topic',
            '/camera/color/image_raw/compressed',
        )

        self.declare_parameter(
            'image_size',
            160,
        )

        self.declare_parameter(
            'confidence_threshold',
            0.70,
        )

        self.declare_parameter(
            'inference_period',
            0.20,
        )

        self.model_path = Path(
            self.get_parameter(
                'model_path'
            ).value
        )

        self.class_path = Path(
            self.get_parameter(
                'class_path'
            ).value
        )

        self.camera_topic = str(
            self.get_parameter(
                'camera_topic'
            ).value
        )

        self.image_size = int(
            self.get_parameter(
                'image_size'
            ).value
        )

        self.confidence_threshold = float(
            self.get_parameter(
                'confidence_threshold'
            ).value
        )

        inference_period = float(
            self.get_parameter(
                'inference_period'
            ).value
        )

        if not self.model_path.is_file():
            raise FileNotFoundError(
                f'Model not found: {self.model_path}'
            )

        if not self.class_path.is_file():
            raise FileNotFoundError(
                f'Class file not found: {self.class_path}'
            )

        self.class_names = [
            line.strip()
            for line in self.class_path.read_text(
                encoding='utf-8'
            ).splitlines()
            if line.strip()
        ]

        self.model = tf.keras.models.load_model(
            self.model_path,
            compile=False,
        )

        self.bridge = CvBridge()
        self.latest_image = None
        self.processing = False

        self.result_publisher = self.create_publisher(
            String,
            '/ninjatt/vision/elevator_exit/result',
            10,
        )

        self.annotated_publisher = self.create_publisher(
            CompressedImage,
            '/ninjatt/vision/elevator_exit/image/compressed',
            10,
        )

        self.image_subscriber = self.create_subscription(
            CompressedImage,
            self.camera_topic,
            self.image_callback,
            10,
        )

        self.timer = self.create_timer(
            inference_period,
            self.inference_callback,
        )

        self.get_logger().info(
            f'Model loaded: {self.model_path}'
        )

        self.get_logger().info(
            f'Classes: {self.class_names}'
        )

        self.get_logger().info(
            f'Camera topic: {self.camera_topic}'
        )

    def image_callback(self, msg):
        try:
            self.latest_image = (
                self.bridge.compressed_imgmsg_to_cv2(
                    msg,
                    desired_encoding='bgr8',
                )
            )

        except Exception as exc:
            self.get_logger().error(
                f'Compressed image decode error: {exc}'
            )

    def inference_callback(self):
        if self.latest_image is None or self.processing:
            return

        self.processing = True

        try:
            original_image = self.latest_image.copy()

            rgb_image = cv2.cvtColor(
                original_image,
                cv2.COLOR_BGR2RGB,
            )

            resized_image = cv2.resize(
                rgb_image,
                (self.image_size, self.image_size),
                interpolation=cv2.INTER_AREA,
            )

            input_tensor = np.expand_dims(
                resized_image.astype(np.float32),
                axis=0,
            )

            probabilities = self.model.predict(
                input_tensor,
                verbose=0,
            )[0]

            best_index = int(
                np.argmax(probabilities)
            )

            confidence = float(
                probabilities[best_index]
            )

            predicted_class = self.class_names[
                best_index
            ]

            if confidence >= self.confidence_threshold:
                result_name = predicted_class
            else:
                result_name = 'unknown'

            result_msg = String()

            result_msg.data = (
                f'{result_name},'
                f'{confidence:.4f}'
            )

            self.result_publisher.publish(
                result_msg
            )

            annotated_image = self.draw_result(
                image=original_image,
                result_name=result_name,
                predicted_class=predicted_class,
                confidence=confidence,
            )

            compressed_msg = (
                self.bridge.cv2_to_compressed_imgmsg(
                    annotated_image,
                    dst_format='jpg',
                )
            )

            compressed_msg.header.stamp = (
                self.get_clock().now().to_msg()
            )

            compressed_msg.header.frame_id = (
                'camera_color_optical_frame'
            )

            self.annotated_publisher.publish(
                compressed_msg
            )

        except Exception as exc:
            self.get_logger().error(
                f'Inference error: {exc}'
            )

        finally:
            self.processing = False

    def draw_result(
        self,
        image,
        result_name,
        predicted_class,
        confidence,
    ):
        color_map = {
            'elevator': (255, 0, 0),
            'emergency_exit': (0, 255, 0),
            'other': (150, 150, 150),
            'unknown': (0, 165, 255),
        }

        color = color_map.get(
            result_name,
            (255, 255, 255),
        )

        label = (
            f'{result_name}: '
            f'{confidence * 100:.1f}%'
        )

        cv2.rectangle(
            image,
            (10, 10),
            (620, 78),
            color,
            thickness=-1,
        )

        cv2.putText(
            image,
            label,
            (20, 56),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.0,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )

        for index, probability in enumerate(
            self.last_probabilities
            if hasattr(self, 'last_probabilities')
            else []
        ):
            pass

        return image


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = ElevatorExitTfNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()