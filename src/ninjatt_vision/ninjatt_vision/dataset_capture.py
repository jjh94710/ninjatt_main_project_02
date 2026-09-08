"""YOLO 데이터셋 촬영 도구 (대화형).

    ros2 run ninjatt_vision dataset_capture

로봇 카메라로 직접 촬영한다. 휴대폰으로 사람 눈높이에서 찍은 사진으로 학습하면
val mAP 는 높게 나오고 실기에서는 무너진다. 카메라 높이/거리/조명이 다르기 때문이다.

촬영과 동시에 로봇 pose 를 manifest.csv 에 남긴다.
-> 나중에 train/val 을 '지점 단위'로 나눌 수 있다 (split_dataset 참고).
   같은 지점의 연속 프레임이 train 과 val 에 섞이면 val 점수가 거짓으로 높아진다.

명령
    <태그> [장수]      해당 태그로 촬영 (기본 30장)
    auto <태그>        연속 촬영 시작 (로봇을 끌고 다니며)
    stop               연속 촬영 중지
    list               태그별 촬영 수
    q                  종료

태그 규칙: <지점>_<상태>   예: FE01_normal / FE01_displaced / FE01_missing / FE01_blocked
"""

from __future__ import annotations

import csv
import math
import os
import threading
import time
from datetime import datetime

import rclpy
from cv_bridge import CvBridge
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener

SENSOR_QOS = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                        history=QoSHistoryPolicy.KEEP_LAST, depth=2,
                        durability=QoSDurabilityPolicy.VOLATILE)

MANIFEST_HEADER = ['file', 'tag', 'point', 'state', 'stamp', 'robot_x', 'robot_y', 'robot_yaw']


class DatasetCapture(Node):

    def __init__(self) -> None:
        super().__init__('dataset_capture')
        self.declare_parameter('color_topic', '/camera/color/image_raw')
        self.declare_parameter('output_dir', os.path.expanduser('~/ninjatt_dataset/raw'))
        self.declare_parameter('capture_hz', 4.0)      # 너무 빠르면 거의 같은 그림만 쌓인다
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')

        g = self.get_parameter
        self._out = str(g('output_dir').value)
        self._period = 1.0 / max(0.5, float(g('capture_hz').value))
        self._map_frame = str(g('map_frame').value)
        self._base_frame = str(g('base_frame').value)
        os.makedirs(self._out, exist_ok=True)

        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._latest = None
        self._auto_tag = ''
        self._counts: dict[str, int] = {}

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self.create_subscription(Image, str(g('color_topic').value),
                                 self._on_image, SENSOR_QOS)
        self._manifest = os.path.join(self._out, 'manifest.csv')
        if not os.path.exists(self._manifest):
            with open(self._manifest, 'w', encoding='utf-8', newline='') as f:
                csv.writer(f).writerow(MANIFEST_HEADER)
        self._load_counts()

    def _on_image(self, msg: Image) -> None:
        with self._lock:
            self._latest = msg

    def _load_counts(self) -> None:
        try:
            with open(self._manifest, encoding='utf-8') as f:
                for row in csv.DictReader(f):
                    tag = row['tag']
                    self._counts[tag] = self._counts.get(tag, 0) + 1
        except Exception:  # noqa: BLE001
            pass

    def _pose(self):
        try:
            tf = self._tf_buffer.lookup_transform(self._map_frame, self._base_frame,
                                                  Time(), timeout=Duration(seconds=0.2))
        except Exception:  # noqa: BLE001
            return None
        t = tf.transform.translation
        r = tf.transform.rotation
        yaw = math.atan2(2.0 * (r.w * r.z + r.x * r.y),
                         1.0 - 2.0 * (r.y * r.y + r.z * r.z))
        return t.x, t.y, yaw

    # ------------------------------------------------------------------ 저장
    def _save_one(self, tag: str) -> bool:
        import cv2
        with self._lock:
            msg = self._latest
        if msg is None:
            return False

        try:
            img = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001
            print('  변환 실패: %s' % exc)
            return False

        tag_dir = os.path.join(self._out, tag)
        os.makedirs(tag_dir, exist_ok=True)
        n = self._counts.get(tag, 0)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')[:-3]
        fname = '%s_%04d_%s.jpg' % (tag, n, stamp)
        path = os.path.join(tag_dir, fname)
        cv2.imwrite(path, img, [cv2.IMWRITE_JPEG_QUALITY, 95])

        pose = self._pose()
        point, _, state = tag.partition('_')
        with open(self._manifest, 'a', encoding='utf-8', newline='') as f:
            csv.writer(f).writerow([
                os.path.join(tag, fname), tag, point, state or 'unknown', stamp,
                '%.3f' % pose[0] if pose else '',
                '%.3f' % pose[1] if pose else '',
                '%.3f' % pose[2] if pose else ''])

        self._counts[tag] = n + 1
        return True

    def burst(self, tag: str, count: int) -> None:
        saved = 0
        for _ in range(count):
            if self._save_one(tag):
                saved += 1
                print('\r  %s  %d/%d' % (tag, saved, count), end='', flush=True)
            time.sleep(self._period)
        print('\r  %s  %d 장 저장 (누적 %d)          ' % (tag, saved, self._counts.get(tag, 0)))

    def auto_start(self, tag: str) -> None:
        self._auto_tag = tag
        threading.Thread(target=self._auto_loop, daemon=True).start()
        print('  연속 촬영 시작: %s  (stop 으로 중지)' % tag)

    def _auto_loop(self) -> None:
        tag = self._auto_tag
        while self._auto_tag == tag and rclpy.ok():
            self._save_one(tag)
            time.sleep(self._period)

    def auto_stop(self) -> None:
        if not self._auto_tag:
            print('  연속 촬영 중이 아니다')
            return
        tag = self._auto_tag
        self._auto_tag = ''
        time.sleep(self._period * 2)
        print('  연속 촬영 중지: %s (누적 %d)' % (tag, self._counts.get(tag, 0)))

    def show(self) -> None:
        if not self._counts:
            print('  아직 없음')
            return
        total = 0
        for tag in sorted(self._counts):
            print('  %-24s %5d' % (tag, self._counts[tag]))
            total += self._counts[tag]
        print('  ---- 총 %d 장 / %d 태그' % (total, len(self._counts)))
        states = {}
        for tag, n in self._counts.items():
            state = tag.partition('_')[2] or 'unknown'
            states[state] = states.get(state, 0) + n
        print('  상태별: %s' % ', '.join('%s=%d' % kv for kv in sorted(states.items())))


HELP = """
명령:
  <태그> [장수]     촬영 (기본 30장).  예: FE01_normal 40
  auto <태그>       연속 촬영 시작 (로봇을 천천히 끌고 다니며)
  stop              연속 촬영 중지
  list              태그별 촬영 수
  h                 도움말
  q                 종료

태그 규칙: <지점>_<상태>
  상태: normal(정상) / displaced(이탈) / missing(제거) / blocked(가림)
  배경(빨간 물체 등 오검출 유발 대상)은 negative_<설명> 으로 찍는다
"""


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DatasetCapture()
    # rclpy.spin() 을 직접 스레드에 넣으면 종료 시 destroy_node() 와 겹쳐
    # "terminate called without an active exception" 으로 죽는다.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    time.sleep(1.0)

    print(HELP)
    print('저장 위치: %s' % node._out)
    try:
        while rclpy.ok():
            with node._lock:
                ready = node._latest is not None
            prompt = '[촬영 준비됨] > ' if ready else '[이미지 없음 - 카메라 확인] > '
            try:
                line = input(prompt).strip()
            except (EOFError, KeyboardInterrupt):
                break
            if not line:
                continue

            parts = line.split()
            cmd = parts[0]

            if cmd in ('q', 'quit', 'exit'):
                break
            if cmd in ('h', 'help', '?'):
                print(HELP)
            elif cmd == 'list':
                node.show()
            elif cmd == 'stop':
                node.auto_stop()
            elif cmd == 'auto':
                if len(parts) > 1:
                    node.auto_start(parts[1])
                else:
                    print('  사용법: auto <태그>')
            else:
                count = int(parts[1]) if len(parts) > 1 and parts[1].isdigit() else 30
                node.burst(cmd, count)
    finally:
        node.auto_stop() if node._auto_tag else None
        node.show()
        print('\n다음 단계: 라벨링 후')
        print('  ros2 run ninjatt_vision split_dataset')

        executor.shutdown()
        spin_thread.join(timeout=2.0)
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
