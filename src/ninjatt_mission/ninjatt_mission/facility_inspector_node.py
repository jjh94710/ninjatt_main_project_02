"""시설물 점검 노드 - 비상계단/엘리베이터 앞 적치물 확인.

왜 별도 노드인가
  소화기는 "제자리에 있는가"를 좌표로 판정한다 (inspector).
  시설물은 좌표를 잴 대상이 없다. 확인할 것은 "문 앞이 막혀 있는가" 하나다.
  비상구·비상엘리베이터 앞 적치는 그 자체가 위반이므로 이것만으로 점검이 성립한다.

왜 시설물 종류를 분류하지 않는가
  로봇은 이미 어느 시설물 앞인지 안다. ELV_01 / STAIR_02 waypoint 에 서 있을 때만
  이 점검을 부르기 때문이다. 그래서 비전에는 "적치물이 있는가"만 묻는다
  (ninjatt_vision 의 elevator_exit 분류기, 정상/비정상 2 클래스).

판정
  관측 N 초 동안 분류 결과(/ninjatt/vision/elevator_exit/result)를 모아 다수결한다.
    비정상 비율 >= min_ratio  -> BLOCKED   (음성 경고 + 사진 저장 + 기록)
    정상   비율 >= min_ratio  -> OK
    그 사이 / 프레임 부족     -> UNCERTAIN (순찰 끝에 재방문)
  결과는 ExtinguisherStatus 로 돌려준다. 미션 상태머신과 리포트가 소화기 결과와
  똑같이 다루므로 리포트/음성/재점검 경로를 새로 만들 필요가 없다.

액션 이름만 다르고 타입은 inspect_point 와 같다.
    ros2 action send_goal /inspect_facility ninjatt_interfaces/action/InspectPoint \
        "{point_id: 'ELV_01', observe_duration_s: 4.0, save_image_on_abnormal: true}"
"""

from __future__ import annotations

import os
import threading
import time
from datetime import datetime

import rclpy
from cv_bridge import CvBridge
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import SetBool

from ninjatt_interfaces.action import InspectPoint
from ninjatt_interfaces.msg import ExtinguisherStatus

from ninjatt_mission.point_registry import load_registry

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    durability=QoSDurabilityPolicy.VOLATILE,
)

STATUS_NAMES = {
    ExtinguisherStatus.STATUS_OK: 'OK',
    ExtinguisherStatus.STATUS_BLOCKED: 'BLOCKED',
    ExtinguisherStatus.STATUS_UNCERTAIN: 'UNCERTAIN',
    ExtinguisherStatus.STATUS_SKIPPED: 'SKIPPED',
}


def parse_result(data: str):
    """분류기 결과 문자열 "라벨,신뢰도" -> (라벨, 신뢰도). 형식이 깨졌으면 None."""
    parts = data.split(',')
    if len(parts) != 2:
        return None
    label = parts[0].strip()
    if not label:
        return None
    try:
        return label, float(parts[1])
    except ValueError:
        return None


def judge_blockage(labels, blocked_label: str, unknown_label: str,
                   min_frames: int, min_ratio: float):
    """관측 결과로 상태를 정한다.

    labels: [(라벨, 신뢰도), ...]
    returns: (status, note, confidence, blocked_frames, usable_frames)

    unknown(신뢰도 미달) 프레임은 분모에서 뺀다. 애매한 화면을 정상 쪽으로 세면
    적치물을 놓친다. 대신 쓸 수 있는 프레임이 모자라면 판정하지 않고 UNCERTAIN 으로
    남겨 순찰 끝에 다시 온다.
    """
    total = len(labels)
    usable = [(lab, conf) for lab, conf in labels if lab != unknown_label]
    if total < min_frames or len(usable) < min_frames:
        return (ExtinguisherStatus.STATUS_UNCERTAIN,
                '관측 프레임 부족 (전체 %d, 판정가능 %d, 필요 %d)'
                % (total, len(usable), min_frames),
                0.0, 0, len(usable))

    blocked = [(lab, conf) for lab, conf in usable if lab == blocked_label]
    ratio = len(blocked) / float(len(usable))

    if ratio >= min_ratio:
        conf = sum(c for _, c in blocked) / len(blocked)
        return (ExtinguisherStatus.STATUS_BLOCKED,
                '시설물 앞 적치물 감지 (비정상 %d/%d 프레임, %.0f%%)'
                % (len(blocked), len(usable), 100.0 * ratio),
                conf, len(blocked), len(usable))

    clear = [(lab, conf) for lab, conf in usable if lab != blocked_label]
    if (1.0 - ratio) >= min_ratio:
        conf = sum(c for _, c in clear) / len(clear)
        return (ExtinguisherStatus.STATUS_OK,
                '통행로 정상 (정상 %d/%d 프레임, %.0f%%)'
                % (len(clear), len(usable), 100.0 * (1.0 - ratio)),
                conf, len(blocked), len(usable))

    return (ExtinguisherStatus.STATUS_UNCERTAIN,
            '판정이 갈림 (비정상 %d/%d 프레임, %.0f%%)'
            % (len(blocked), len(usable), 100.0 * ratio),
            0.0, len(blocked), len(usable))


class FacilityInspector(Node):

    def __init__(self) -> None:
        super().__init__('facility_inspector')
        cb = ReentrantCallbackGroup()

        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('inspection_points_file', '')
        self.declare_parameter('trajectories_file', '')
        self.declare_parameter('facility_points_file', '')
        self.declare_parameter('result_topic', '/ninjatt/vision/elevator_exit/result')
        self.declare_parameter('classifier_enable_service',
                               '/ninjatt/vision/elevator_exit/enable')
        self.declare_parameter('color_topic', '/camera/color/image_raw')
        self.declare_parameter('image_dir', os.path.expanduser('~/ninjatt_reports/images'))
        self.declare_parameter('default_observe_duration_s', 4.0)
        self.declare_parameter('warmup_s', 0.5)      # 분류기를 켠 직후 첫 프레임 지연 흡수
        self.declare_parameter('min_frames', 6)
        self.declare_parameter('min_ratio', 0.6)
        self.declare_parameter('blocked_label', 'blocked')
        self.declare_parameter('unknown_label', 'unknown')

        g = self.get_parameter
        self._image_dir = str(g('image_dir').value)
        self._default_duration = float(g('default_observe_duration_s').value)
        self._warmup = float(g('warmup_s').value)
        self._min_frames = int(g('min_frames').value)
        self._min_ratio = float(g('min_ratio').value)
        self._blocked_label = str(g('blocked_label').value)
        self._unknown_label = str(g('unknown_label').value)
        os.makedirs(self._image_dir, exist_ok=True)

        self._registry = load_registry(str(g('waypoints_file').value),
                                       str(g('inspection_points_file').value),
                                       str(g('trajectories_file').value),
                                       str(g('facility_points_file').value))

        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._collecting = False
        self._labels: list = []
        self._latest_image = None

        self.create_subscription(String, str(g('result_topic').value),
                                 self._on_result, 10, callback_group=cb)
        self.create_subscription(Image, str(g('color_topic').value),
                                 self._on_image, SENSOR_QOS, callback_group=cb)

        self._status_pub = self.create_publisher(ExtinguisherStatus,
                                                 '/ninjatt/inspection_result', 10)
        self._say_pub = self.create_publisher(String, '/ninjatt/audio/play', 10)
        self._enable_cli = self.create_client(SetBool,
                                              str(g('classifier_enable_service').value),
                                              callback_group=cb)

        self._server = ActionServer(
            self, InspectPoint, 'inspect_facility',
            execute_callback=self._execute,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
            cancel_callback=lambda _g: CancelResponse.ACCEPT,
            callback_group=cb)

        self.get_logger().info('facility_inspector 준비 완료 (시설물 %d 곳)'
                               % len(self._registry.facilities))

    # --------------------------------------------------------------- 수집
    def _on_result(self, msg: String) -> None:
        with self._lock:
            if not self._collecting:
                return
            parsed = parse_result(msg.data)
            if parsed is not None:
                self._labels.append(parsed)

    def _on_image(self, msg: Image) -> None:
        with self._lock:
            if self._collecting:
                self._latest_image = msg

    def _set_classifier(self, enabled: bool) -> bool:
        if not self._enable_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().error(
                '분류기 enable 서비스 응답 없음. elevator_exit_detector 가 떠 있는지 확인할 것')
            return False
        req = SetBool.Request()
        req.data = enabled
        fut = self._enable_cli.call_async(req)
        start = time.time()
        while not fut.done() and time.time() - start < 3.0:
            time.sleep(0.02)
        if not fut.done():
            return False
        res = fut.result()
        if enabled and res is not None and not res.success:
            # 모델(engine)이 로드되지 않았을 때 분류기가 거절한다
            self.get_logger().error('분류기를 켜지 못했다: %s' % res.message)
            return False
        return True

    def _save_image(self, point_id: str) -> str:
        import cv2
        with self._lock:
            img_msg = self._latest_image
        if img_msg is None:
            return ''
        try:
            img = self._bridge.imgmsg_to_cv2(img_msg, desired_encoding='bgr8')
            stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            path = os.path.join(self._image_dir, '%s_%s.jpg' % (point_id, stamp))
            cv2.imwrite(path, img)
            return path
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error('사진 저장 실패: %s' % exc)
            return ''

    @staticmethod
    def _status(point_id: str, name: str, status: int, note: str) -> ExtinguisherStatus:
        st = ExtinguisherStatus()
        st.point_id = point_id
        st.point_name = name
        st.status = status
        st.status_name = STATUS_NAMES.get(status, 'UNKNOWN')
        st.note = note
        return st

    # --------------------------------------------------------------- 실행
    def _execute(self, goal_handle):
        req = goal_handle.request
        facility = self._registry.facilities.get(req.point_id)

        result = InspectPoint.Result()
        if facility is None or not facility.enabled:
            msg = ('등록되지 않은 시설물 점검지점: %s' % req.point_id if facility is None
                   else '비활성 시설물 점검지점: %s' % req.point_id)
            result.success = False
            result.message = msg
            result.result = self._status(req.point_id, '',
                                         ExtinguisherStatus.STATUS_SKIPPED, msg)
            self.get_logger().warn(msg)
            goal_handle.abort()
            return result

        duration = req.observe_duration_s if req.observe_duration_s > 0.0 \
            else (facility.observe_duration_s or self._default_duration)

        with self._lock:
            self._labels = []
            self._latest_image = None

        if not self._set_classifier(True):
            msg = '분류기를 켜지 못해 점검하지 못했다 (engine 미로드 가능성)'
            result.success = False
            result.message = msg
            result.result = self._status(facility.point_id, facility.name,
                                         ExtinguisherStatus.STATUS_UNCERTAIN, msg)
            self._status_pub.publish(result.result)
            goal_handle.abort()
            return result

        time.sleep(self._warmup)
        with self._lock:
            self._collecting = True

        start = time.time()
        canceled = False
        feedback = InspectPoint.Feedback()
        while time.time() - start < duration:
            if goal_handle.is_cancel_requested:
                canceled = True
                break
            with self._lock:
                feedback.frames_observed = len(self._labels)
                feedback.detections = sum(1 for lab, _ in self._labels
                                          if lab == self._blocked_label)
            feedback.elapsed_s = float(time.time() - start)
            goal_handle.publish_feedback(feedback)
            time.sleep(0.1)

        with self._lock:
            self._collecting = False
            labels = list(self._labels)
        self._set_classifier(False)

        if canceled:
            result.success = False
            result.message = '시설물 점검 취소됨'
            result.result = self._status(facility.point_id, facility.name,
                                         ExtinguisherStatus.STATUS_SKIPPED, result.message)
            goal_handle.canceled()
            return result

        status, note, conf, blocked_frames, _usable = judge_blockage(
            labels, self._blocked_label, self._unknown_label,
            self._min_frames, self._min_ratio)

        st = self._status(facility.point_id, facility.name, status,
                          '[%s] %s' % (facility.kind, note))
        st.header.stamp = self.get_clock().now().to_msg()
        st.confidence = float(conf)
        st.detect_count = int(blocked_frames)
        st.frame_count = int(len(labels))

        if status == ExtinguisherStatus.STATUS_BLOCKED and req.save_image_on_abnormal:
            st.image_path = self._save_image(facility.point_id)

        self._status_pub.publish(st)
        self._say_pub.publish(String(data={
            ExtinguisherStatus.STATUS_OK: 'facility_ok',
            ExtinguisherStatus.STATUS_BLOCKED: 'facility_blocked',
        }.get(status, 'facility_uncertain')))

        log = '[%s] %s %s' % (facility.point_id, st.status_name, st.note)
        if status == ExtinguisherStatus.STATUS_BLOCKED:
            self.get_logger().warn(log)
        else:
            self.get_logger().info(log)

        result.success = True
        result.message = st.note
        result.result = st
        goal_handle.succeed()
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FacilityInspector()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
