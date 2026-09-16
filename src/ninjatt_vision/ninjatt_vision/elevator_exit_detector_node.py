"""엘리베이터 / 비상구 분류 노드 (TensorRT).

YOLO 와 달리 bbox 가 없는 이미지 분류 모델이다. 화면 전체를 보고
elevator / emergency_exit / other 중 하나로 답한다. 그래서 위치 판정이 아니라
"시설물 waypoint(ELV_*, STAIR_*) 에 도착했을 때 앞에 있는 것이 맞는가" 를 확인하는 데 쓴다.

모델: share/ninjatt_vision/models/elevator_exit.engine
  scripts/export_elevator_exit_trt.sh 가 elevator_exit_classifier.keras 에서 만든다.
  engine 은 만든 Jetson/TensorRT 전용이라 git 에 넣지 않는다.

추론은 기본 OFF. 켜져 있는 동안만 카메라를 구독한다 (yolo_detector 와 같은 원칙.
주행 중 상시 추론하면 Orin Nano 에서 Nav2·YOLO 와 GPU/메모리를 다툰다).
    ros2 service call /ninjatt/vision/elevator_exit/enable std_srvs/srv/SetBool "{data: true}"

발행
  /ninjatt/vision/elevator_exit/result       std_msgs/String  "라벨,신뢰도"  추론한 프레임마다
  /ninjatt/vision/elevator_exit/stable       std_msgs/String  "라벨,비율"    최근 vote_window 프레임 다수결
  /ninjatt/vision/elevator_exit/debug_image  sensor_msgs/Image               구독자가 있을 때만
라벨은 신뢰도가 confidence_threshold 미만이면 unknown 이다.
"""

from __future__ import annotations

import os
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import SetBool

from ninjatt_vision.trt_classifier import TrtClassifier, label_of, majority_vote, preprocess

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    durability=QoSDurabilityPolicy.VOLATILE,
)

LABEL_COLORS_BGR = {
    'clear': (0, 200, 0),
    'blocked': (0, 0, 255),
    'elevator': (255, 160, 0),
    'emergency_exit': (0, 200, 0),
}


class ElevatorExitDetector(Node):

    def __init__(self) -> None:
        super().__init__('elevator_exit_detector')

        models_dir = os.path.join(get_package_share_directory('ninjatt_vision'), 'models')
        # 팀이 쓰는 모델 파일 이름이 dl_drive.* 다 (WEGO 차선 예제 코드에서 시작해
        # 이름만 그대로 남았고, 실제 내용은 시설물 적치물 이진 분류기다).
        # 2026-09-16 학습본: 입력 300x300 BGR 0~255, 출력 sigmoid 1개 = blocked 확률.
        self.declare_parameter('engine_path',
                               os.path.join(models_dir, 'dl_drive.engine'))
        self.declare_parameter('classes_path',
                               os.path.join(models_dir, 'facility_blockage_classes.txt'))
        # 학습 코드가 cv2.imread 로 읽었으면 BGR, load_img/image_dataset 이면 RGB 다.
        # facility_blockage 는 cv2.imread 라서 기본값이 BGR 이다.
        self.declare_parameter('model_input_bgr', True)
        self.declare_parameter('color_topic', '/camera/color/image_raw')
        self.declare_parameter('result_topic', '/ninjatt/vision/elevator_exit/result')
        self.declare_parameter('stable_topic', '/ninjatt/vision/elevator_exit/stable')
        self.declare_parameter('debug_image_topic', '/ninjatt/vision/elevator_exit/debug_image')
        self.declare_parameter('enable_service', '/ninjatt/vision/elevator_exit/enable')
        self.declare_parameter('confidence_threshold', 0.70)
        self.declare_parameter('vote_window', 5)
        self.declare_parameter('vote_min_ratio', 0.6)
        self.declare_parameter('max_rate_hz', 5.0)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('start_enabled', False)

        p = self.get_parameter
        self._color_topic = str(p('color_topic').value)
        self._threshold = float(p('confidence_threshold').value)
        self._vote_min_ratio = float(p('vote_min_ratio').value)
        self._min_period = 1.0 / max(1e-3, float(p('max_rate_hz').value))
        self._publish_debug = bool(p('publish_debug_image').value)
        self._input_bgr = bool(p('model_input_bgr').value)
        self._votes: deque = deque(maxlen=max(1, int(p('vote_window').value)))

        self._bridge = CvBridge()
        self._sub = None
        self._last_infer = 0.0
        self._classes: list[str] = []
        self._clf = None
        self._load(str(p('engine_path').value), str(p('classes_path').value))

        self._result_pub = self.create_publisher(String, str(p('result_topic').value), 10)
        self._stable_pub = self.create_publisher(String, str(p('stable_topic').value), 10)
        self._debug_pub = self.create_publisher(Image, str(p('debug_image_topic').value), 1)
        self.create_service(SetBool, str(p('enable_service').value), self._on_enable)

        if bool(p('start_enabled').value):
            self._set_enabled(True)

        self.get_logger().info('elevator_exit_detector 준비 완료 (model=%s, enabled=%s)'
                               % (self._clf is not None, self._sub is not None))

    # ------------------------------------------------------------------ 모델
    def _load(self, engine_path: str, classes_path: str) -> None:
        # 실패해도 노드는 살려둔다. enable 요청에 실패 사유를 돌려주는 편이
        # 프로세스가 죽어 서비스 자체가 사라지는 것보다 원인 찾기가 쉽다.
        try:
            with open(classes_path, encoding='utf-8') as f:
                classes = [line.strip() for line in f if line.strip()]
            clf = TrtClassifier(engine_path, num_classes=len(classes))
            if clf.num_classes != len(classes):
                raise RuntimeError('클래스 파일은 %d 개인데 engine 출력은 %d 개다'
                                   % (len(classes), clf.output_size))
            # 첫 추론이 느리므로 기동 시점에 한 번 돌려 둔다
            t0 = time.monotonic()
            clf.infer(np.zeros((clf.height, clf.width, 3), dtype=np.float32))
            warmup_ms = (time.monotonic() - t0) * 1000.0
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(
                '분류 모델 로드 실패 - 분류 비활성화: %s\n'
                '  engine : %s\n'
                '  engine 이 없으면 로봇에서 src/ninjatt_vision/scripts/export_elevator_exit_trt.sh '
                '를 실행한 뒤 colcon build --symlink-install --packages-select ninjatt_vision'
                % (exc, engine_path))
            return

        self._clf = clf
        self._classes = classes
        self.get_logger().info(
            '모델 로드: %s / 입력 %dx%d %s %s / 출력 %d / classes=%s / warmup %.0f ms'
            % (engine_path, clf.width, clf.height, 'NCHW' if clf.nchw else 'NHWC',
               'BGR' if self._input_bgr else 'RGB', clf.output_size, classes, warmup_ms))

    # ------------------------------------------------------------------ 켜기/끄기
    def _on_enable(self, req, res):
        if req.data and self._clf is None:
            res.success = False
            res.message = '분류 모델이 로드되지 않아 켤 수 없다 (기동 로그 확인)'
        else:
            self._set_enabled(bool(req.data))
            res.success = True
            res.message = 'elevator_exit enabled=%s' % bool(req.data)
        self.get_logger().info(res.message)
        return res

    def _set_enabled(self, enabled: bool) -> None:
        if enabled and self._clf is None:
            self.get_logger().warn('분류 모델이 없어 켜지 않는다')
            return
        if enabled and self._sub is None:
            # 켤 때마다 다수결을 비운다. 이전 지점의 결과가 섞이면 안 된다.
            self._votes.clear()
            self._sub = self.create_subscription(Image, self._color_topic, self._on_image,
                                                 SENSOR_QOS)
        elif not enabled and self._sub is not None:
            # 꺼져 있는 동안 640x480 프레임을 계속 받아 버리지 않도록 구독 자체를 없앤다
            self.destroy_subscription(self._sub)
            self._sub = None

    # ------------------------------------------------------------------ 추론
    def _on_image(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self._last_infer < self._min_period:
            return
        self._last_infer = now

        try:
            bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            probs = self._clf.infer(preprocess(bgr, self._clf.height, self._clf.width,
                                               model_expects_bgr=self._input_bgr))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error('분류 실패: %s' % exc, throttle_duration_sec=5.0)
            return

        label, _, conf = label_of(probs, self._classes, self._threshold)
        self._votes.append(label)
        self._result_pub.publish(String(data='%s,%.4f' % (label, conf)))

        stable = None
        if len(self._votes) == self._votes.maxlen:
            stable = majority_vote(list(self._votes), self._vote_min_ratio)
            if stable is not None:
                self._stable_pub.publish(String(data='%s,%.2f' % stable))

        if self._publish_debug and self._debug_pub.get_subscription_count() > 0:
            self._debug_pub.publish(self._draw(bgr, msg, probs, label, conf, stable))

    def _draw(self, bgr, msg: Image, probs, label, conf, stable) -> Image:
        img = bgr.copy()
        font = cv2.FONT_HERSHEY_SIMPLEX
        bar_h = 64 + 22 * len(self._classes)
        cv2.rectangle(img, (0, 0), (img.shape[1], bar_h), (0, 0, 0), thickness=-1)
        cv2.putText(img, '%s %.0f%%' % (label, conf * 100.0), (10, 28), font, 0.9,
                    LABEL_COLORS_BGR.get(label, (180, 180, 180)), 2, cv2.LINE_AA)
        for i, (name, prob) in enumerate(zip(self._classes, probs)):
            cv2.putText(img, '%s %.1f%%' % (name, float(prob) * 100.0), (10, 54 + 22 * i),
                        font, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        stable_txt = ('stable: %s (%.0f%%)' % (stable[0], stable[1] * 100.0)
                      if stable else 'stable: -')
        cv2.putText(img, stable_txt, (10, 54 + 22 * len(self._classes)), font, 0.55,
                    (0, 255, 255), 1, cv2.LINE_AA)
        out = self._bridge.cv2_to_imgmsg(img, encoding='bgr8')
        out.header = msg.header
        return out


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ElevatorExitDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
