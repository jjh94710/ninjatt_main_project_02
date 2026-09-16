"""티칭 노드 - 기준 좌표를 '측정'해서 등록한다.

제약사항 4 "측정 값 사용, 추측 숫자 금지" 를 만족시키기 위한 도구.
정상 상태의 소화기 앞에 로봇을 세워두고 호출하면,
관측된 map 좌표의 중앙값과 산포를 계산해 yaml 조각으로 저장한다.

사용:
  ros2 service call /ninjatt/teach_point ninjatt_interfaces/srv/TeachPoint \
      "{point_id: 'FE-01', observe_duration_s: 5.0, append_to_file: true}"

stddev_m 이 0.05 m 를 넘으면 관측 자세가 나쁜 것이다.
로봇을 더 정면으로/가깝게 세우고 다시 티칭할 것.

티칭이 끝나면 vision 추론을 다시 끈다. 검출 화면(rqt_image_view)을 보면서 자세를 잡으려면
켜 둔 채로 두는 편이 편하므로, 그때는 keep_vision_on 을 켠다.
  ros2 param set /point_teacher keep_vision_on true
"""

from __future__ import annotations

import os
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import SetBool

from ninjatt_interfaces.msg import DetectionArray
from ninjatt_interfaces.srv import TeachPoint

from ninjatt_mission.inspection_judge import (
    JudgeParams, Sample, teach_position, teach_relative,
)

TEMPLATE = """  - id: "%s"
    name: "TODO 위치 이름"
    waypoint: "TODO_WAYPOINT"

    # 표지판 기준 수평 거리 [m]. 판정의 1순위.
    # 벽에 고정된 표지판을 기준으로 재므로 AMCL 오차가 들어오지 않는다.
    expected_sign_offset_m: %s
    tolerance_rel_m: 0.30

    # 절대 map 좌표. 표지판이 안 보일 때의 2순위 판정용.
    expected_object:
      x: %.4f
      y: %.4f
      z: %.4f
    tolerance_m: 0.30

    class_name: "fire_extinguisher"
    observe_duration_s: 3.0
    check_blockage: true
    # 절대좌표 산포 stddev = %.4f m / 샘플 %d 개 / %s
    # 상대측정 산포 stddev = %s
"""


class PointTeacher(Node):

    def __init__(self) -> None:
        super().__init__('point_teacher')
        cb = ReentrantCallbackGroup()

        self.declare_parameter('detections_topic', '/ninjatt/detections')
        self.declare_parameter('vision_enable_service', '/ninjatt/vision/enable')
        self.declare_parameter('output_path',
                               os.path.expanduser('~/ninjatt_taught_points.yaml'))
        self.declare_parameter('default_duration_s', 5.0)
        self.declare_parameter('min_confidence', 0.45)
        # 티칭이 끝나도 vision 을 끄지 않는다. rqt_image_view 로 검출 화면을 보면서
        # 자세를 잡을 때 쓴다. 켜 둔 채로 두면 젯슨 메모리/발열 부담이 있으므로 기본은 false.
        self.declare_parameter('keep_vision_on', False)

        g = self.get_parameter
        self._output = str(g('output_path').value)
        self._default_duration = float(g('default_duration_s').value)
        self._min_conf = float(g('min_confidence').value)

        self._detections_topic = str(g('detections_topic').value)

        self._lock = threading.Lock()
        self._collecting = False
        self._samples: list[Sample] = []
        self._frames = 0
        self._vision_ok = True

        self.create_subscription(DetectionArray, self._detections_topic,
                                 self._on_detections, 10, callback_group=cb)
        self._vision_cli = self.create_client(SetBool, str(g('vision_enable_service').value),
                                              callback_group=cb)
        self.create_service(TeachPoint, '/ninjatt/teach_point', self._on_teach,
                            callback_group=cb)
        self.get_logger().info('point_teacher 준비 완료 -> %s' % self._output)

    def _on_detections(self, msg: DetectionArray) -> None:
        with self._lock:
            if not self._collecting:
                return
            idx = self._frames
            self._frames += 1
            for d in msg.detections:
                self._samples.append(Sample(
                    class_name=d.class_name, confidence=float(d.confidence),
                    has_position=bool(d.has_position),
                    x=float(d.position_map.x), y=float(d.position_map.y),
                    z=float(d.position_map.z), frame_index=idx,
                    cx=float(d.position_camera.x), cy=float(d.position_camera.y),
                    cz=float(d.position_camera.z)))

    def _set_vision(self, enabled: bool) -> bool:
        """yolo_detector 추론 on/off. 실패하면 False (진단 메시지에서 쓴다)."""
        if not self._vision_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('vision enable 서비스 응답 없음')
            return False
        req = SetBool.Request()
        req.data = enabled
        fut = self._vision_cli.call_async(req)
        start = time.time()
        while not fut.done() and time.time() - start < 3.0:
            time.sleep(0.02)
        if not fut.done():
            self.get_logger().error('vision enable 응답 시간 초과')
            return False
        return True

    def _failure_hint(self, frames: int, samples: list[Sample], class_name: str) -> str:
        """티칭 실패 원인을 관측 통계로 갈라서 알려준다.

        '샘플 0' 한 줄로는 카메라가 안 도는 것과 소화기가 안 잡히는 것을
        구분할 수 없다. frames 는 관측 창 동안 받은 DetectionArray 개수이므로,
        이 값이 0 이면 문제는 검출 이전 단계(카메라 -> yolo_detector)에 있고
        조명/거리/모델을 아무리 손봐도 달라지지 않는다.
        """
        if not self._vision_ok:
            return ('vision enable 서비스 호출 실패. yolo_detector 가 떠 있는지 확인할 것: '
                    'ros2 node list | grep yolo_detector')

        if frames == 0:
            return ('%s 수신 0 프레임. yolo_detector 가 아무것도 발행하지 않았다 '
                    '= 검출 이전 단계 문제다. 카메라 발행 여부(ros2 topic hz), '
                    'color/depth 토픽 이름, CameraInfo 수신을 yolo_detector 로그에서 확인할 것.'
                    % self._detections_topic)

        if not samples:
            return ('%d 프레임 수신했으나 검출 0 건. 조명/거리/모델 확인 필요.' % frames)

        counts: dict = {}
        for s in samples:
            counts[s.class_name] = counts.get(s.class_name, 0) + 1
        breakdown = ', '.join('%s:%d' % (k, counts[k]) for k in sorted(counts))

        target = [s for s in samples if s.class_name == class_name]
        conf_ok = [s for s in target if s.confidence >= self._min_conf]
        if not target:
            why = '%s 가 한 번도 안 잡혔다.' % class_name
        elif not conf_ok:
            why = ('%s 최고 confidence %.2f < 임계 %.2f. 더 가까이/정면에서 재시도할 것.'
                   % (class_name, max(s.confidence for s in target), self._min_conf))
        elif not any(s.cz > 0.0 for s in conf_ok):
            why = ('%s depth 가 전부 무효. min_depth_m/max_depth_m 범위와 '
                   'depth 정렬(registration)을 확인할 것.' % class_name)
        else:
            # depth 는 읽혔는데 상대측정도 절대좌표도 못 냈다 =
            # 표지판이 같은 프레임에 없었고 map TF 도 실패했다.
            why = ('표지판이 같은 프레임에 안 잡혔고 map TF 도 실패했다. '
                   '표지판이 함께 보이는 자세로 서거나 Nav2 를 띄울 것.')

        return ('프레임 %d / 검출 %d 건을 받았으나 기준값을 못 냈다. '
                '클래스별=[%s] | %s' % (frames, len(samples), breakdown, why))

    def _on_teach(self, req: TeachPoint.Request, res: TeachPoint.Response):
        duration = req.observe_duration_s if req.observe_duration_s > 0.0 \
            else self._default_duration
        class_name = req.class_name or 'fire_extinguisher'

        with self._lock:
            self._samples = []
            self._frames = 0
            self._collecting = True

        self._vision_ok = self._set_vision(True)
        time.sleep(duration)

        with self._lock:
            self._collecting = False
            samples = list(self._samples)
            frames = self._frames
        # 실행 중에 ros2 param set 으로 바꿀 수 있도록 호출 시점에 읽는다
        if not bool(self.get_parameter('keep_vision_on').value):
            self._set_vision(False)

        pos, stddev, count = teach_position(samples, class_name, self._min_conf)

        # 표지판 기준 상대 오프셋도 함께 잰다. 판정의 1순위가 이 값이다.
        prm = JudgeParams(class_extinguisher=class_name,
                          min_confidence=self._min_conf)
        rel, rel_std, rel_count = teach_relative(samples, prm)

        res.output_path = self._output
        res.sample_count = count
        res.stddev_m = float(stddev)

        # 절대좌표는 TF(map 프레임)가 있어야 나온다. Nav2 를 안 띄웠거나
        # AMCL 이 아직 수렴하지 않았으면 None 이다.
        # 그렇더라도 상대측정 값이 나왔으면 티칭은 성공으로 본다.
        # 상대측정은 TF 없이 되는 것이 존재 이유이고, 그것만으로 1순위 판정이 돌아간다.
        if pos is None and rel is None:
            res.success = False
            res.message = self._failure_hint(frames, samples, class_name)
            self.get_logger().warn(res.message)
            return res

        if pos is None:
            self.get_logger().warn(
                '절대좌표를 못 구했다 (map 프레임 없음 - Nav2 미기동?). '
                '표지판 기준 상대측정만 기록한다.')
            pos = (0.0, 0.0, 0.0)
            stddev = 0.0
            count = 0

        res.success = True
        res.position_map.x, res.position_map.y, res.position_map.z = pos
        quality = 'GOOD' if stddev <= 0.05 else 'RETEACH 권장 (산포 큼)'

        if rel is None:
            rel_txt = 'null'
            rel_note = '표지판 미검출 - 상대측정 불가. 절대좌표로만 판정한다.'
        else:
            rel_txt = '%.4f' % rel
            rel_note = ('%.4f m (짝지어진 프레임 %d, stddev %.4f m)'
                        % (rel, rel_count, rel_std))
            if rel_std > 0.05:
                rel_note += '  <- 산포가 크다. 자세를 고쳐 재티칭 권장'

        res.message = ('%s  절대 x=%.3f y=%.3f z=%.3f stddev=%.3f m samples=%d'
                       '  |  표지판 기준 수평 %s'
                       % (quality, pos[0], pos[1], pos[2], stddev, count, rel_note))
        self.get_logger().info(res.message)

        if req.append_to_file:
            new_file = not os.path.exists(self._output)
            with open(self._output, 'a', encoding='utf-8') as f:
                if new_file:
                    f.write('inspection_points:\n')
                f.write(TEMPLATE % (req.point_id, rel_txt,
                                    pos[0], pos[1], pos[2],
                                    stddev, count, quality, rel_note))
            self.get_logger().info('저장: %s (확인 후 config 로 옮길 것)' % self._output)

        return res


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PointTeacher()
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
