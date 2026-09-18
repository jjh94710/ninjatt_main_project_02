"""점검 실행 노드 (InspectPoint Action Server).

역할: 로봇이 점검 자세에 정렬된 상태에서 호출되면
      1) vision 추론 ON      2) observe_duration 동안 검출 수집
      3) vision 추론 OFF     4) inspection_judge 로 판정
      5) 이상이면 근거 사진 저장 + ExtinguisherStatus 발행

점검이 끝나면 vision 을 다시 끈다. 시연에서 rqt_image_view 로 검출 화면을 계속 보여 주려면
켜 둔 채로 두는 편이 낫다. 그때는 keep_vision_on 을 켠다 (기본 false, 실행 중 바꿀 수 있다).
  ros2 param set /inspector keep_vision_on true

Mission Manager 와 분리한 이유:
  판정만 따로 시험할 수 있다. (T-009 / T-010 시험 시 로봇을 세워두고 이 액션만 반복 호출)
    ros2 action send_goal /inspect_point ninjatt_interfaces/action/InspectPoint \
        "{point_id: 'FE-01', observe_duration_s: 3.0, save_image_on_abnormal: true}"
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
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import SetBool

from ninjatt_interfaces.action import InspectPoint
from ninjatt_interfaces.msg import DetectionArray, ExtinguisherStatus

from ninjatt_mission.inspection_judge import (
    STATUS_UNCERTAIN, JudgeParams, Sample, apply_localization_gate,
    judge_point, judge_relative,
)
from ninjatt_mission.point_registry import load_registry

SENSOR_QOS = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                        history=QoSHistoryPolicy.KEEP_LAST, depth=2,
                        durability=QoSDurabilityPolicy.VOLATILE)


class InspectorNode(Node):

    def __init__(self) -> None:
        super().__init__('inspector')
        cb = ReentrantCallbackGroup()

        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('inspection_points_file', '')
        self.declare_parameter('trajectories_file', '')
        self.declare_parameter('detections_topic', '/ninjatt/detections')
        self.declare_parameter('color_topic', '/camera/color/image_raw')
        self.declare_parameter('image_dir', os.path.expanduser('~/ninjatt_reports/images'))
        self.declare_parameter('vision_enable_service', '/ninjatt/vision/enable')
        self.declare_parameter('default_observe_duration_s', 3.0)
        self.declare_parameter('warmup_s', 0.5)

        # 판정 임계값
        self.declare_parameter('tolerance_m', 0.30)
        self.declare_parameter('max_search_radius_m', 3.0)
        self.declare_parameter('blockage_radius_m', 0.60)
        self.declare_parameter('min_detect_ratio', 0.5)
        self.declare_parameter('min_frames', 6)
        self.declare_parameter('min_confidence', 0.45)

        # 클래스 이름은 데이터셋/모델에 맞춰 설정에서 바꾼다.
        # 다른 팀원이 학습한 모델(fire_extinguisher_case 등)을 쓰게 될 수도 있어
        # 코드가 아니라 config 에서 갈아끼울 수 있어야 한다.
        self.declare_parameter('class_extinguisher', 'fire_extinguisher')
        self.declare_parameter('class_stand', 'extinguisher_stand')
        self.declare_parameter('class_sign', 'extinguisher_sign')
        self.declare_parameter('class_obstacle', 'obstacle_box')

        # 점검이 끝나도 vision 을 끄지 않는다. 시연에서 검출 화면을 계속 보여 줄 때 쓴다.
        # 켜 둔 채로 두면 주행 내내 추론이 돌아 젯슨 부하가 늘므로 기본은 false.
        self.declare_parameter('keep_vision_on', False)

        # localization 게이트 (긴 직선 복도에서 AMCL 이 축 방향으로 미끄러지는 것 방어)
        self.declare_parameter('localization_gate', True)
        self.declare_parameter('amcl_pose_topic', '/amcl_pose')
        self.declare_parameter('max_cov_xy', 0.05)      # m^2
        self.declare_parameter('max_cov_yaw', 0.06)     # rad^2

        g = self.get_parameter
        self._image_dir = str(g('image_dir').value)
        self._default_duration = float(g('default_observe_duration_s').value)
        self._warmup = float(g('warmup_s').value)
        os.makedirs(self._image_dir, exist_ok=True)

        self._params = JudgeParams(
            default_tolerance_m=float(g('tolerance_m').value),
            max_search_radius_m=float(g('max_search_radius_m').value),
            blockage_radius_m=float(g('blockage_radius_m').value),
            min_detect_ratio=float(g('min_detect_ratio').value),
            min_frames=int(g('min_frames').value),
            min_confidence=float(g('min_confidence').value),
            class_extinguisher=str(g('class_extinguisher').value),
            class_stand=str(g('class_stand').value),
            class_sign=str(g('class_sign').value),
            class_obstacle=str(g('class_obstacle').value))

        self._loc_gate = bool(g('localization_gate').value)
        self._max_cov_xy = float(g('max_cov_xy').value)
        self._max_cov_yaw = float(g('max_cov_yaw').value)

        self._registry = load_registry(str(g('waypoints_file').value),
                                       str(g('inspection_points_file').value),
                                       str(g('trajectories_file').value))
        for err in self._registry.validate():
            self.get_logger().warn('[config] %s' % err)

        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._collecting = False
        self._samples: list[Sample] = []
        self._frame_count = 0
        self._latest_image = None
        self._cov_xy = None            # 관측 중 관측된 최대 위치 공분산
        self._cov_yaw = None
        self._amcl_seen = False

        self.create_subscription(DetectionArray, str(g('detections_topic').value),
                                 self._on_detections, 10, callback_group=cb)
        self.create_subscription(Image, str(g('color_topic').value),
                                 self._on_image, SENSOR_QOS, callback_group=cb)
        self.create_subscription(PoseWithCovarianceStamped,
                                 str(g('amcl_pose_topic').value),
                                 self._on_amcl, 10, callback_group=cb)

        self._status_pub = self.create_publisher(ExtinguisherStatus,
                                                 '/ninjatt/inspection_result', 10)
        self._say_pub = self.create_publisher(String, '/ninjatt/audio/play', 10)
        self._vision_cli = self.create_client(SetBool, str(g('vision_enable_service').value),
                                              callback_group=cb)

        self._server = ActionServer(
            self, InspectPoint, 'inspect_point',
            execute_callback=self._execute,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
            cancel_callback=lambda _g: CancelResponse.ACCEPT,
            callback_group=cb)

        self.get_logger().info('inspector 준비 완료 (점검지점 %d 개)'
                               % len(self._registry.points))

    # --------------------------------------------------------------- 수집
    def _on_detections(self, msg: DetectionArray) -> None:
        with self._lock:
            if not self._collecting:
                return
            idx = self._frame_count
            self._frame_count += 1
            for d in msg.detections:
                self._samples.append(Sample(
                    class_name=d.class_name, confidence=float(d.confidence),
                    has_position=bool(d.has_position),
                    x=float(d.position_map.x), y=float(d.position_map.y),
                    z=float(d.position_map.z), frame_index=idx,
                    cx=float(d.position_camera.x), cy=float(d.position_camera.y),
                    cz=float(d.position_camera.z)))

    def _on_image(self, msg: Image) -> None:
        with self._lock:
            if self._collecting:
                self._latest_image = msg

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        """관측 구간 동안의 '최대' 공분산을 기억한다.

        평균이 아니라 최대를 쓰는 이유: 관측 3초 중 단 한 번이라도 위치추정이
        흔들렸다면 그 사이에 수집된 좌표를 신뢰할 수 없다.
        """
        cov_xy = max(float(msg.pose.covariance[0]), float(msg.pose.covariance[7]))
        cov_yaw = float(msg.pose.covariance[35])
        with self._lock:
            self._amcl_seen = True
            if not self._collecting:
                return
            self._cov_xy = cov_xy if self._cov_xy is None else max(self._cov_xy, cov_xy)
            self._cov_yaw = cov_yaw if self._cov_yaw is None else max(self._cov_yaw, cov_yaw)

    def _set_vision(self, enabled: bool) -> bool:
        if not self._vision_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('vision enable 서비스 응답 없음')
            return False
        req = SetBool.Request()
        req.data = enabled
        fut = self._vision_cli.call_async(req)
        start = time.time()
        while not fut.done() and time.time() - start < 3.0:
            time.sleep(0.02)
        return fut.done()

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

    # --------------------------------------------------------------- 실행
    def _execute(self, goal_handle):
        req = goal_handle.request
        point = self._registry.points.get(req.point_id)

        result = InspectPoint.Result()
        if point is None:
            result.success = False
            result.message = '등록되지 않은 점검지점: %s' % req.point_id
            result.result.point_id = req.point_id
            result.result.status = ExtinguisherStatus.STATUS_SKIPPED
            result.result.status_name = 'SKIPPED'
            goal_handle.abort()
            return result

        if not point.has_reference():
            result.success = False
            result.message = ('기준값 미티칭: %s (teach_point 로 먼저 측정할 것)'
                              % req.point_id)
            result.result.point_id = point.point_id
            result.result.point_name = point.name
            result.result.status = ExtinguisherStatus.STATUS_SKIPPED
            result.result.status_name = 'SKIPPED'
            result.result.note = result.message
            self.get_logger().warn(result.message)
            goal_handle.abort()
            return result

        duration = req.observe_duration_s if req.observe_duration_s > 0.0 \
            else (point.observe_duration_s or self._default_duration)

        with self._lock:
            self._samples = []
            self._frame_count = 0
            self._latest_image = None
            self._cov_xy = None
            self._cov_yaw = None

        self._set_vision(True)
        time.sleep(self._warmup)          # 첫 프레임 추론 지연 흡수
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
                feedback.frames_observed = self._frame_count
                feedback.detections = len(self._samples)
            feedback.elapsed_s = float(time.time() - start)
            goal_handle.publish_feedback(feedback)
            time.sleep(0.1)

        with self._lock:
            self._collecting = False
            samples = list(self._samples)
            frames = self._frame_count
            cov_xy = self._cov_xy
            cov_yaw = self._cov_yaw
            amcl_seen = self._amcl_seen
        # 실행 중에 ros2 param set 으로 바꿀 수 있도록 호출 시점에 읽는다
        if not bool(self.get_parameter('keep_vision_on').value):
            self._set_vision(False)

        if canceled:
            goal_handle.canceled()
            result.success = False
            result.message = '점검 취소됨'
            result.result.point_id = point.point_id
            result.result.status = ExtinguisherStatus.STATUS_SKIPPED
            result.result.status_name = 'SKIPPED'
            return result

        params = JudgeParams(**{**self._params.__dict__,
                                'class_extinguisher': point.class_name})
        # 1순위: 표지판 기준 상대측정.
        #   표지판은 벽에 고정되어 움직이지 않으므로, 같은 프레임의 카메라 좌표에서
        #   소화기와의 수평 거리를 재면 로봇이 어디에 있든 값이 변하지 않는다.
        #   AMCL 오차가 판정에 아예 들어오지 않아 localization 게이트도 필요 없다.
        judged = None
        used_relative = False
        rel = None
        if point.expected_sign_offset_m is not None:
            rel = judge_relative(samples, point.expected_sign_offset_m, frames,
                                 tolerance_m=point.tolerance_rel_m, params=params)
            if rel.status != STATUS_UNCERTAIN:
                judged = rel
                used_relative = True

        # 2순위: 절대 map 좌표. 표지판이 안 보이거나 상대측정이 판단 못 한 경우.
        if judged is None:
            if point.expected is not None:
                judged = judge_point(samples, point.expected, frames,
                                     tolerance_m=point.tolerance_m, params=params)
            else:
                # 절대 기준 좌표가 없어 2순위로 넘어갈 수 없다. 상대측정의 UNCERTAIN 을 쓴다.
                judged = rel
                used_relative = True

        gated = False
        if not used_relative:
            # 절대좌표 판정만 AMCL 오차를 떠안는다.
            # 흔들린 구간에서 잰 값은 상태를 뒤집는 대신 UNCERTAIN 으로 보류하고,
            # 순찰 끝에 재방문시킨다.
            if self._loc_gate and not amcl_seen:
                self.get_logger().warn(
                    'amcl_pose 미수신 - localization 게이트가 동작하지 않는다. '
                    'amcl_pose_topic 파라미터를 확인할 것.', throttle_duration_sec=60.0)
            before = judged.status
            judged = apply_localization_gate(judged, cov_xy, cov_yaw,
                                             max_cov_xy=self._max_cov_xy,
                                             max_cov_yaw=self._max_cov_yaw,
                                             enabled=self._loc_gate)
            gated = judged.status != before

        status = ExtinguisherStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.header.frame_id = 'map'
        status.point_id = point.point_id
        status.point_name = point.name
        status.status = int(judged.status)
        status.status_name = judged.status_name
        status.offset_m = float(judged.offset_m)
        status.tolerance_m = float(point.tolerance_m)
        status.confidence = float(judged.confidence)
        status.detect_count = int(judged.detect_count)
        status.frame_count = int(judged.frame_count)
        if point.expected is not None:
            status.expected_position.x = point.expected[0]
            status.expected_position.y = point.expected[1]
            status.expected_position.z = point.expected[2]
        if judged.measured is not None:
            status.measured_position.x = judged.measured[0]
            status.measured_position.y = judged.measured[1]
            status.measured_position.z = judged.measured[2]
        status.note = judged.note
        status.loc_cov_xy = float(cov_xy) if cov_xy is not None else 0.0
        status.loc_cov_yaw = float(cov_yaw) if cov_yaw is not None else 0.0
        status.loc_gated = bool(gated)

        if req.save_image_on_abnormal and (judged.is_abnormal or judged.needs_recheck):
            status.image_path = self._save_image(point.point_id)

        self._status_pub.publish(status)
        self._say_pub.publish(String(data='inspect_%s' % judged.status_name.lower()))
        self.get_logger().info('[%s] %s - %s' % (point.point_id, judged.status_name,
                                                 judged.note))

        result.result = status
        result.success = True
        result.message = judged.note
        goal_handle.succeed()
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = InspectorNode()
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
