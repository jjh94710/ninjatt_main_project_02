"""YOLO11n 검출 + Depth 융합 + TF 변환 노드.

파이프라인:
    color/depth 동기화 -> YOLO 추론 -> bbox 중앙 depth 중앙값
    -> 핀홀 역투영(카메라 optical frame) -> tf2 로 map frame 변환
    -> ninjatt_interfaces/DetectionArray 발행

설계 의도
  * 추론은 기본 OFF. Mission Manager 가 OBSERVE 상태에서만 켠다.
    (주행 중 상시 추론하면 Jetson Orin Nano 에서 Nav2 와 GPU/전력을 다툰다)
    -> ros2 service call /ninjatt/vision/enable std_srvs/srv/SetBool "{data: true}"
  * TF 변환까지 이 노드가 끝낸다. 판정 노드는 map 좌표만 보면 된다.
"""

from __future__ import annotations

import os
import threading

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener

import message_filters
import tf2_geometry_msgs  # noqa: F401  (PointStamped 변환 등록에 필요)

from ninjatt_interfaces.msg import Detection, DetectionArray

from ninjatt_vision.depth_projector import BBox, CameraIntrinsics, bbox_to_point, depth_to_meters

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=5,
    durability=QoSDurabilityPolicy.VOLATILE,
)


class YoloDetectorNode(Node):

    def __init__(self) -> None:
        super().__init__('yolo_detector')

        self.declare_parameter('model_path', '')
        self.declare_parameter('device', 'cuda:0')
        self.declare_parameter('imgsz', 640)
        self.declare_parameter('conf_threshold', 0.45)
        self.declare_parameter('iou_threshold', 0.5)

        self.declare_parameter('color_topic', '/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('depth_info_topic', '/camera/depth/camera_info')
        self.declare_parameter('detections_topic', '/ninjatt/detections')
        self.declare_parameter('debug_image_topic', '/ninjatt/detections/debug_image')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('depth_scale', 0.001)
        self.declare_parameter('center_ratio', 0.3)
        self.declare_parameter('min_depth_m', 0.25)
        self.declare_parameter('max_depth_m', 4.0)
        self.declare_parameter('min_valid_ratio', 0.3)
        self.declare_parameter('sync_slop_s', 0.06)
        self.declare_parameter('tf_timeout_s', 0.25)
        self.declare_parameter('max_rate_hz', 10.0)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('start_enabled', False)

        p = self.get_parameter
        self._model_path = str(p('model_path').value)
        self._device = str(p('device').value)
        self._imgsz = int(p('imgsz').value)
        self._conf = float(p('conf_threshold').value)
        self._iou = float(p('iou_threshold').value)
        self._map_frame = str(p('map_frame').value)
        self._depth_scale = float(p('depth_scale').value)
        self._center_ratio = float(p('center_ratio').value)
        self._min_depth = float(p('min_depth_m').value)
        self._max_depth = float(p('max_depth_m').value)
        self._min_valid_ratio = float(p('min_valid_ratio').value)
        self._tf_timeout = float(p('tf_timeout_s').value)
        self._min_period = 1.0 / max(1e-3, float(p('max_rate_hz').value))
        self._publish_debug = bool(p('publish_debug_image').value)

        self._enabled = bool(p('start_enabled').value)
        self._lock = threading.Lock()
        self._intr = None
        self._last_infer_time = 0.0
        self._bridge = CvBridge()

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._model = None
        self._names = {}
        self._load_model()

        self._pub = self.create_publisher(DetectionArray, str(p('detections_topic').value), 10)
        self._debug_pub = self.create_publisher(Image, str(p('debug_image_topic').value), 1)

        self.create_subscription(CameraInfo, str(p('depth_info_topic').value),
                                 self._on_camera_info, 10)

        color_sub = message_filters.Subscriber(self, Image, str(p('color_topic').value),
                                               qos_profile=SENSOR_QOS)
        depth_sub = message_filters.Subscriber(self, Image, str(p('depth_topic').value),
                                               qos_profile=SENSOR_QOS)
        self._sync = message_filters.ApproximateTimeSynchronizer(
            [color_sub, depth_sub], queue_size=5, slop=float(p('sync_slop_s').value))
        self._sync.registerCallback(self._on_frame)

        self.create_service(SetBool, '/ninjatt/vision/enable', self._on_enable)

        self.get_logger().info(
            'yolo_detector 준비 완료 (enabled=%s, device=%s)' % (self._enabled, self._device))

    # ------------------------------------------------------------------ 모델
    def _predict_kwargs(self) -> dict:
        """warmup 과 실제 추론이 완전히 같은 인자로 호출되게 한 곳에서 만든다.

        인자가 달라도 predictor 는 재생성되지 않지만(args 만 갱신된다),
        warmup 결과와 실제 검출 결과가 같은 설정에서 나온다는 보장이 있어야
        기동 시점에 문제를 잡을 수 있다.
        """
        return {
            'imgsz': self._imgsz,
            'conf': self._conf,
            'iou': self._iou,
            'device': self._device,
            'verbose': False,
        }

    def _load_model(self) -> None:
        if not self._model_path:
            self.get_logger().error('model_path 파라미터가 비어 있다. 검출을 수행할 수 없다.')
            return
        if not os.path.exists(self._model_path):
            self.get_logger().error('모델 파일 없음: %s' % self._model_path)
            return
        try:
            from ultralytics import YOLO
        except ImportError:
            self.get_logger().error(
                'ultralytics 미설치. Jetson 에서 pip3 install ultralytics 후 재실행할 것.')
            return

        # .pt / .engine(TensorRT) 둘 다 동일하게 로드된다.
        self._model = YOLO(self._model_path)

        # ── 여기서 self._model.names 를 읽으면 안 된다 ──────────────────────────
        # ultralytics 8.3.x 의 Model.names 는 predictor 가 아직 없을 때
        # 임시 predictor 를 만들어 엔진을 deserialize 한 뒤, 그것을 self.predictor 에
        # 캐시하지 않고 버린다 (engine/model.py):
        #     if not self.predictor:
        #         predictor = self._smart_load("predictor")(...)
        #         predictor.setup_model(model=self.model, verbose=False)
        #         return predictor.model.names          # <- 캐시 안 함
        # 그래서 첫 predict() 가 predictor 가 없다고 판단해 엔진을 두 번째로
        # deserialize 하고, TensorRT/CUDA 컨텍스트가 동시에 2개가 된다.
        # 엔진 자체는 8MB 지만 컨텍스트가 무겁고 NvMap 할당은 스왑을 못 쓰므로,
        # RViz 까지 떠 있는 Orin Nano 8GB 에서는 두 번째가 ENOMEM 으로 실패했다
        # (NvMapMemAllocInternalTagged: error 12 -> deserialize 가 None 반환 ->
        #  'NoneType' object has no attribute 'create_execution_context').
        #
        # 대신 predict() 를 먼저 한 번 돌려 predictor 를 만들어 캐시시키고,
        # 클래스 이름도 그 predictor 의 백엔드에서 읽는다. 컨텍스트는 평생 1개다.
        # (predict() 는 self.predictor 가 있으면 args 만 갱신하고 재사용한다)
        try:
            warmup = np.zeros((480, 640, 3), dtype=np.uint8)
            self._model.predict(warmup, **self._predict_kwargs())
        except Exception as exc:  # noqa: BLE001
            self._model = None
            self.get_logger().error(
                '모델 warmup 실패 - 검출 비활성화: %s\n'
                'GPU 메모리 부족이면 RViz 등 메모리를 크게 쓰는 노드를 내리고 재시도할 것.' % exc)
            return

        backend = getattr(self._model.predictor, 'model', None)
        names = getattr(backend, 'names', None) or {}
        self._names = {int(k): str(v) for k, v in names.items()}
        if not self._names:
            self.get_logger().warn(
                '모델에서 클래스 이름을 읽지 못했다. class_name 이 숫자로 발행된다.')
        self.get_logger().info(
            '모델 로드(컨텍스트 1개) : %s / classes=%s' % (self._model_path, self._names))

    # ------------------------------------------------------------------ 콜백
    def _on_enable(self, req, res):
        with self._lock:
            self._enabled = bool(req.data)
        res.success = True
        res.message = 'vision enabled=%s' % self._enabled
        self.get_logger().info(res.message)
        return res

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if self._intr is not None:
            return
        intr = CameraIntrinsics.from_k(msg.k, msg.width, msg.height)
        if intr.is_valid():
            self._intr = intr
            self.get_logger().info(
                'intrinsics: fx=%.1f fy=%.1f cx=%.1f cy=%.1f (%dx%d)'
                % (intr.fx, intr.fy, intr.cx, intr.cy, intr.width, intr.height))
        else:
            self.get_logger().warn('CameraInfo.k 가 비정상이다. depth 투영 불가.')

    def _on_frame(self, color_msg: Image, depth_msg: Image) -> None:
        with self._lock:
            if not self._enabled or self._model is None:
                return

        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._last_infer_time < self._min_period:
            return
        self._last_infer_time = now

        if self._intr is None:
            self.get_logger().warn('CameraInfo 미수신 - depth 투영 생략',
                                   throttle_duration_sec=5.0)
            return

        try:
            color = self._bridge.imgmsg_to_cv2(color_msg, desired_encoding='bgr8')
            depth_raw = self._bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
            depth_m = depth_to_meters(depth_raw, depth_msg.encoding, self._depth_scale)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error('이미지 변환 실패: %s' % exc)
            return

        # color 와 depth 해상도가 다르면 bbox 픽셀 좌표가 어긋난다.
        # 원칙은 드라이버의 depth_registration(정렬)을 켜는 것이고,
        # 그래도 다르면 아래 스케일로 보정한다.
        cs_x = depth_m.shape[1] / float(color.shape[1])
        cs_y = depth_m.shape[0] / float(color.shape[0])

        # _load_model 의 warmup 에서 만들어진 predictor 를 그대로 재사용한다.
        # (엔진 재-deserialize 없음 = CUDA 컨텍스트 추가 없음)
        results = self._model.predict(color, **self._predict_kwargs())
        if not results:
            return

        out = DetectionArray()
        out.header = depth_msg.header
        out.map_frame = self._map_frame

        boxes = results[0].boxes
        for i in range(len(boxes)):
            x1, y1, x2, y2 = (float(v) for v in boxes.xyxy[i].tolist())
            cls_id = int(boxes.cls[i].item())

            det = Detection()
            det.header = depth_msg.header
            det.class_id = cls_id
            det.class_name = self._names.get(cls_id, str(cls_id))
            det.confidence = float(boxes.conf[i].item())
            det.bbox_x = max(0, int(x1))
            det.bbox_y = max(0, int(y1))
            det.bbox_w = max(1, int(x2 - x1))
            det.bbox_h = max(1, int(y2 - y1))

            dbox = BBox(x=int(x1 * cs_x), y=int(y1 * cs_y),
                        w=max(1, int((x2 - x1) * cs_x)),
                        h=max(1, int((y2 - y1) * cs_y)))

            pt_cam, depth_val, valid_ratio = bbox_to_point(
                depth_m, dbox, self._intr,
                center_ratio=self._center_ratio,
                min_depth_m=self._min_depth,
                max_depth_m=self._max_depth,
                min_valid_ratio=self._min_valid_ratio)

            det.depth_m = float(depth_val) if depth_val is not None else 0.0
            det.valid_depth_ratio = float(valid_ratio)

            if pt_cam is not None:
                det.position_camera = Point(x=pt_cam[0], y=pt_cam[1], z=pt_cam[2])
                pt_map = self._to_map(pt_cam, depth_msg)
                if pt_map is not None:
                    det.position_map = pt_map
                    det.has_position = True

            out.detections.append(det)

        self._pub.publish(out)

        if self._publish_debug and self._debug_pub.get_subscription_count() > 0:
            self._publish_debug_image(color, out, color_msg.header)

    # ---------------------------------------------------------------- TF
    def _to_map(self, pt_cam, depth_msg: Image):
        """optical frame 3D 점 -> map frame. 실패 시 None.

        이 함수는 동기화 콜백 안에서, 검출 하나마다 호출된다.
        여기서 블로킹하면 그 시간만큼 파이프라인 전체가 멈추고 들어오는 프레임이
        통째로 버려진다. 실제로 AMCL 이 밀려 map TF 가 10초 이상 늦어졌을 때
        검출당 0.5초씩 잡아먹어 발행 레이트가 1.7 Hz 까지 떨어진 적이 있다.

        그래서 기다리지 않는다. can_transform 으로 즉시 가부만 확인하고,
        안 되면 그 프레임은 map 좌표 없이 내보낸다 (has_position=False).
        판정 쪽은 이미 좌표 없는 검출을 UNCERTAIN 으로 처리하게 돼 있다.
        """
        src = depth_msg.header.frame_id
        no_wait = Duration(seconds=0.0)

        # 1순위 취득 시각, 2순위 최신 TF.
        # (점검 중에는 로봇이 정지 상태이므로 최신 TF 로 대체해도 오차가 없다)
        for stamp in (depth_msg.header.stamp, Time().to_msg()):
            try:
                if not self._tf_buffer.can_transform(
                        self._map_frame, src, Time.from_msg(stamp), no_wait):
                    continue
                ps = PointStamped()
                ps.header.frame_id = src
                ps.header.stamp = stamp
                ps.point.x, ps.point.y, ps.point.z = pt_cam
                # 위에서 이미 가능하다고 확인했으므로 이 호출은 즉시 반환한다.
                return self._tf_buffer.transform(
                    ps, self._map_frame, timeout=Duration(seconds=self._tf_timeout)).point
            except Exception:  # noqa: BLE001
                continue

        self.get_logger().warn(
            'TF 변환 건너뜀 (%s -> %s): 사용 가능한 TF 가 없다. '
            'AMCL 이 밀리는 중일 수 있다.' % (src, self._map_frame),
            throttle_duration_sec=3.0)
        return None

    # ------------------------------------------------------------- 디버그
    def _publish_debug_image(self, color, out: DetectionArray, header) -> None:
        import cv2
        img = color.copy()
        for det in out.detections:
            bgr = (0, 200, 0) if det.has_position else (0, 140, 255)
            cv2.rectangle(img, (det.bbox_x, det.bbox_y),
                          (det.bbox_x + det.bbox_w, det.bbox_y + det.bbox_h), bgr, 2)
            if det.has_position:
                label = '%s %.2f %.2fm map(%.2f,%.2f)' % (
                    det.class_name, det.confidence, det.depth_m,
                    det.position_map.x, det.position_map.y)
            elif det.depth_m > 0.0:
                # depth 는 읽혔는데 map 좌표가 없다 = TF 실패.
                # 대개 Nav2/AMCL 이 안 떠서 map 프레임 자체가 없는 경우다.
                label = '%s %.2f %.2fm NO-TF' % (
                    det.class_name, det.confidence, det.depth_m)
            else:
                label = '%s %.2f NO-DEPTH' % (det.class_name, det.confidence)
            cv2.putText(img, label, (det.bbox_x, max(14, det.bbox_y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, bgr, 1, cv2.LINE_AA)
        msg = self._bridge.cv2_to_imgmsg(img, encoding='bgr8')
        msg.header = header
        self._debug_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = YoloDetectorNode()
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
